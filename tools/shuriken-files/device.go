package main

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"time"

	"github.com/google/gousb"
)

const (
	commandTimeout = 2 * time.Second
	// The device answers BUSY while the logger or MTP holds the SD card.
	busyRetryFor   = 5 * time.Second
	busyRetryDelay = 50 * time.Millisecond
	// The device drops a transfer the host has not read for 5 s.
	dataTimeout = 5 * time.Second
	readChunk   = 16384
)

var errTimeout = errors.New("timed out waiting for the device")

// Device is an open WiFi Shuriken capture interface.
type Device struct {
	usb  *gousb.Context
	dev  *gousb.Device
	cfg  *gousb.Config
	intf *gousb.Interface
	in   *gousb.InEndpoint
	out  *gousb.OutEndpoint
	seq  uint16
	rx   []byte
	buf  []byte
	Info Info
}

func findInterface(desc *gousb.DeviceDesc) (cfgNum, ifNum, alt int, ok bool) {
	for _, cfg := range desc.Configs {
		for _, intf := range cfg.Interfaces {
			for _, as := range intf.AltSettings {
				if as.Class == ifaceClass && as.SubClass == ifaceSubClass &&
					as.Protocol == ifaceProtocol {
					return cfg.Number, intf.Number, as.Alternate, true
				}
			}
		}
	}
	return 0, 0, 0, false
}

// OpenDevice finds the capture interface (on the device with the given serial
// number, if not empty), claims it and sends HELLO.
func OpenDevice(serial string) (*Device, error) {
	ctx := gousb.NewContext()
	devs, err := ctx.OpenDevices(func(desc *gousb.DeviceDesc) bool {
		_, _, _, ok := findInterface(desc)
		return ok
	})
	var dev *gousb.Device
	for _, dv := range devs {
		if dev == nil && serial != "" {
			if s, serr := dv.SerialNumber(); serr != nil || s != serial {
				dv.Close()
				continue
			}
		}
		if dev == nil {
			dev = dv
		} else {
			dv.Close()
		}
	}
	if dev == nil {
		ctx.Close()
		if err != nil {
			return nil, fmt.Errorf("opening USB devices: %w", err)
		}
		if serial != "" {
			return nil, fmt.Errorf("no WiFi Shuriken with serial %q found", serial)
		}
		return nil, errors.New("no WiFi Shuriken capture interface found")
	}

	d := &Device{usb: ctx, dev: dev, buf: make([]byte, readChunk)}
	if err := d.claim(); err != nil {
		d.Close()
		return nil, err
	}
	if err := d.hello(); err != nil {
		d.Close()
		return nil, err
	}
	return d, nil
}

func (d *Device) claim() error {
	cfgNum, ifNum, alt, _ := findInterface(d.dev.Desc)
	// No kernel driver binds the vendor interface. gousb's auto-detach would
	// detach every interface (the serial ports too), so it stays off.
	cfg, err := d.dev.Config(cfgNum)
	if err != nil {
		return err
	}
	d.cfg = cfg
	intf, err := cfg.Interface(ifNum, alt)
	if err != nil {
		return fmt.Errorf("claiming capture interface: %w", err)
	}
	d.intf = intf
	for _, ep := range intf.Setting.Endpoints {
		if ep.TransferType != gousb.TransferTypeBulk {
			continue
		}
		if ep.Direction == gousb.EndpointDirectionIn && d.in == nil {
			if d.in, err = intf.InEndpoint(ep.Number); err != nil {
				return err
			}
		} else if ep.Direction == gousb.EndpointDirectionOut && d.out == nil {
			if d.out, err = intf.OutEndpoint(ep.Number); err != nil {
				return err
			}
		}
	}
	if d.in == nil || d.out == nil {
		return errors.New("capture interface is missing its bulk endpoints")
	}
	return nil
}

func (d *Device) Close() {
	if d.intf != nil {
		d.intf.Close()
	}
	if d.cfg != nil {
		d.cfg.Close()
	}
	if d.dev != nil {
		d.dev.Close()
	}
	if d.usb != nil {
		d.usb.Close()
	}
}

func (d *Device) send(typ uint8, body []byte) (uint16, error) {
	d.seq++
	ctx, cancel := context.WithTimeout(context.Background(), time.Second)
	defer cancel()
	_, err := d.out.WriteContext(ctx, encodeRecord(typ, d.seq, body))
	if err != nil {
		return 0, fmt.Errorf("USB write: %w", err)
	}
	return d.seq, nil
}

// next returns the next record, or errTimeout if none arrives in time.
func (d *Device) next(timeout time.Duration) (recordHeader, []byte, error) {
	deadline := time.Now().Add(timeout)
	for {
		if hdr, body, used, ok := splitRecord(d.rx); ok {
			d.rx = d.rx[used:]
			return hdr, body, nil
		} else if used > 0 {
			d.rx = d.rx[used:]
		}
		wait := time.Until(deadline)
		if wait <= 0 {
			return recordHeader{}, nil, errTimeout
		}
		if wait > 100*time.Millisecond {
			wait = 100 * time.Millisecond
		}
		ctx, cancel := context.WithTimeout(context.Background(), wait)
		n, err := d.in.ReadContext(ctx, d.buf)
		cancel()
		if n > 0 {
			// Copy out: body slices handed to callers must not alias d.buf.
			d.rx = append(d.rx, d.buf[:n]...)
		}
		if err != nil && ctx.Err() == nil && !errors.Is(err, gousb.ErrorTimeout) &&
			!errors.Is(err, gousb.TransferCancelled) {
			return recordHeader{}, nil, fmt.Errorf("USB read: %w", err)
		}
	}
}

// command sends one command and waits for its reply payload. Records that are
// not the reply (status, packets, stale file data) are skipped.
func (d *Device) command(typ uint8, body []byte) (uint16, []byte, error) {
	seq, err := d.send(typ, body)
	if err != nil {
		return 0, nil, err
	}
	deadline := time.Now().Add(commandTimeout)
	for {
		hdr, rbody, err := d.next(time.Until(deadline))
		if err != nil {
			return 0, nil, fmt.Errorf("command 0x%02x: %w", typ, err)
		}
		if hdr.Type != recReply || hdr.Seq != seq || len(rbody) < replyHeaderLen ||
			rbody[0] != typ {
			continue
		}
		if status := int8(rbody[1]); status != replyOK {
			return seq, nil, &ReplyError{Command: typ, Status: status}
		}
		return seq, rbody[replyHeaderLen:], nil
	}
}

// commandRetry is command with BUSY answers retried for a while.
func (d *Device) commandRetry(typ uint8, body []byte) (uint16, []byte, error) {
	deadline := time.Now().Add(busyRetryFor)
	for {
		seq, payload, err := d.command(typ, body)
		if !isStatus(err, replyBusy) || time.Now().After(deadline) {
			return seq, payload, err
		}
		time.Sleep(busyRetryDelay)
	}
}

func (d *Device) hello() error {
	// HELLO resets the device's output, so the reply may follow stale bytes;
	// next() resynchronizes past them.
	_, payload, err := d.command(cmdHello, nil)
	if err != nil {
		return err
	}
	if d.Info, err = parseInfo(payload); err != nil {
		return err
	}
	if d.Info.Capabilities&capFiles == 0 {
		return fmt.Errorf("firmware %s (protocol %s) does not support file transfer",
			d.Info.Firmware, d.Info.Revision)
	}
	return nil
}

func checkPath(p string) error {
	if len(p) > maxPathBytes {
		return fmt.Errorf("%s: path longer than %d bytes", p, maxPathBytes)
	}
	return nil
}

// ListDir returns every entry in a directory.
func (d *Device) ListDir(dir string) ([]Entry, error) {
	if err := checkPath(dir); err != nil {
		return nil, err
	}
	var all []Entry
	cookie := uint32(0)
	for {
		_, payload, err := d.commandRetry(cmdListDir, encodeListDir(cookie, dir))
		if err != nil {
			return nil, fmt.Errorf("%s: %w", dir, err)
		}
		entries, next, end, err := parseDirPage(payload)
		if err != nil {
			return nil, fmt.Errorf("%s: %w", dir, err)
		}
		all = append(all, entries...)
		if end {
			return all, nil
		}
		if next == cookie {
			return nil, fmt.Errorf("%s: directory listing made no progress", dir)
		}
		cookie = next
	}
}

// ReadFile copies a file from offset to its end into w. progress, if set, is
// called after each chunk with the bytes copied so far.
func (d *Device) ReadFile(ctx context.Context, file string, offset uint64, w io.Writer,
	progress func(done, total uint64)) (ReadInfo, error) {
	if err := checkPath(file); err != nil {
		return ReadInfo{}, err
	}
	seq, payload, err := d.commandRetry(cmdReadFile, encodeReadFile(offset, 0, file))
	if err != nil {
		return ReadInfo{}, fmt.Errorf("%s: %w", file, err)
	}
	info, err := parseReadReply(payload)
	if err != nil {
		return ReadInfo{}, fmt.Errorf("%s: %w", file, err)
	}

	expect := offset
	for {
		if ctx.Err() != nil {
			d.cancelFile()
			return info, ctx.Err()
		}
		hdr, body, err := d.next(dataTimeout)
		if err != nil {
			d.cancelFile()
			return info, fmt.Errorf("%s: %w", file, err)
		}
		if hdr.Type != recFileData || hdr.Seq != seq {
			continue
		}
		if len(body) < fileDataHdrLen {
			d.cancelFile()
			return info, fmt.Errorf("%s: short file data record", file)
		}
		chunkOffset := binary.LittleEndian.Uint64(body[0:])
		flags := body[8]
		data := body[fileDataHdrLen:]
		if chunkOffset != expect {
			d.cancelFile()
			return info, fmt.Errorf("%s: data at offset %d, expected %d", file, chunkOffset, expect)
		}
		if _, err := w.Write(data); err != nil {
			d.cancelFile()
			return info, err
		}
		expect += uint64(len(data))
		if progress != nil {
			progress(expect-offset, info.Length)
		}
		if flags&fileError != 0 {
			return info, fmt.Errorf("%s: SD card read failed at offset %d", file, expect)
		}
		if flags&fileLast != 0 {
			if expect-offset != info.Length {
				return info, fmt.Errorf("%s: transfer ended after %d of %d bytes",
					file, expect-offset, info.Length)
			}
			return info, nil
		}
	}
}

func (d *Device) cancelFile() {
	_, _, _ = d.command(cmdCancelFile, nil)
}

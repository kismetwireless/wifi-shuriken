package main

// Wire format mirrored from include/usb_capture_protocol.h; that header is the
// source of truth. Everything is little-endian.

import (
	"encoding/binary"
	"errors"
	"fmt"
	"time"
)

const (
	magic        = 0x4853
	protoVersion = 1

	ifaceClass    = 0xff
	ifaceSubClass = 0x53
	ifaceProtocol = 0x01

	cmdHello      = 0x01
	cmdListDir    = 0x0a
	cmdReadFile   = 0x0b
	cmdCancelFile = 0x0c
	recReply      = 0x80
	recFileData   = 0x83

	capFiles = 1 << 3

	dirEnd = 1 << 0

	entryDir    = 1 << 0
	entryHidden = 1 << 1

	fileLast  = 1 << 0
	fileError = 1 << 1

	maxPathBytes = 200

	recordHeaderLen = 8
	replyHeaderLen  = 4
	infoLen         = 24 // Without the protocol revision appended in 2026.10.1.
	infoRevLen      = 4
	dirListHdrLen   = 8
	dirEntryLen     = 14
	readReplyLen    = 24
	fileDataHdrLen  = 12
)

const (
	replyOK             = 0
	replyUnknownCommand = -1
	replyInvalid        = -2
	replyUnsupported    = -3
	replyNotActive      = -4
	replyBusy           = -5
	replyNotFound       = -6
	replyIOError        = -7
	replyNoStorage      = -8
)

// ReplyError is a command the device answered with a non-OK status.
type ReplyError struct {
	Command uint8
	Status  int8
}

func (e *ReplyError) Error() string {
	names := map[int8]string{
		replyUnknownCommand: "unknown command",
		replyInvalid:        "invalid request",
		replyUnsupported:    "unsupported",
		replyNotActive:      "not active",
		replyBusy:           "busy",
		replyNotFound:       "not found",
		replyIOError:        "SD card I/O error",
		replyNoStorage:      "no SD card",
	}
	if name, ok := names[e.Status]; ok {
		return name
	}
	return fmt.Sprintf("status %d", e.Status)
}

func isStatus(err error, status int8) bool {
	var re *ReplyError
	return errors.As(err, &re) && re.Status == status
}

type recordHeader struct {
	Type   uint8
	Length uint16
	Seq    uint16
}

func encodeRecord(typ uint8, seq uint16, body []byte) []byte {
	rec := make([]byte, recordHeaderLen+len(body))
	binary.LittleEndian.PutUint16(rec[0:], magic)
	rec[2] = typ
	rec[3] = protoVersion
	binary.LittleEndian.PutUint16(rec[4:], uint16(len(rec)))
	binary.LittleEndian.PutUint16(rec[6:], seq)
	copy(rec[recordHeaderLen:], body)
	return rec
}

// splitRecord takes one record off the front of buf. It returns the bytes
// consumed (skipping garbage before a record start) and ok=false when buf does
// not yet hold a whole record.
func splitRecord(buf []byte) (hdr recordHeader, body []byte, consumed int, ok bool) {
	for len(buf)-consumed >= recordHeaderLen {
		b := buf[consumed:]
		length := binary.LittleEndian.Uint16(b[4:])
		if binary.LittleEndian.Uint16(b[0:]) != magic || length < recordHeaderLen {
			// Lost framing, e.g. stale bytes from an earlier host.
			consumed++
			continue
		}
		if len(b) < int(length) {
			return hdr, nil, consumed, false
		}
		hdr = recordHeader{Type: b[2], Length: length, Seq: binary.LittleEndian.Uint16(b[6:])}
		return hdr, b[recordHeaderLen:length], consumed + int(length), true
	}
	return hdr, nil, consumed, false
}

// Info is the HELLO reply.
type Info struct {
	SlotCount    uint8
	Capabilities uint32
	Firmware     string
	Revision     string
}

func parseInfo(p []byte) (Info, error) {
	if len(p) < infoLen {
		return Info{}, fmt.Errorf("short HELLO reply (%d bytes)", len(p))
	}
	fw := p[8:24]
	for i, c := range fw {
		if c == 0 {
			fw = fw[:i]
			break
		}
	}
	info := Info{
		SlotCount:    p[1],
		Capabilities: binary.LittleEndian.Uint32(p[4:]),
		Firmware:     string(fw),
		Revision:     "before 2026.10.1",
	}
	if len(p) >= infoLen+infoRevLen {
		info.Revision = fmt.Sprintf("%d.%d.%d", binary.LittleEndian.Uint16(p[24:]), p[26], p[27])
	}
	return info, nil
}

// Entry is one directory entry on the device.
type Entry struct {
	Name    string
	Size    uint64
	ModTime time.Time
	Dir     bool
	Hidden  bool
}

func parseDirPage(p []byte) (entries []Entry, next uint32, end bool, err error) {
	if len(p) < dirListHdrLen {
		return nil, 0, false, fmt.Errorf("short LIST_DIR reply (%d bytes)", len(p))
	}
	next = binary.LittleEndian.Uint32(p[0:])
	count := int(binary.LittleEndian.Uint16(p[4:]))
	end = p[6]&dirEnd != 0
	p = p[dirListHdrLen:]
	for i := 0; i < count; i++ {
		if len(p) < dirEntryLen {
			return nil, 0, false, fmt.Errorf("LIST_DIR reply truncated at entry %d", i)
		}
		nameLen := int(p[13])
		if len(p) < dirEntryLen+nameLen {
			return nil, 0, false, fmt.Errorf("LIST_DIR reply truncated in entry %d name", i)
		}
		flags := p[12]
		entries = append(entries, Entry{
			Name:    string(p[dirEntryLen : dirEntryLen+nameLen]),
			Size:    binary.LittleEndian.Uint64(p[0:]),
			ModTime: fatTime(binary.LittleEndian.Uint16(p[8:]), binary.LittleEndian.Uint16(p[10:])),
			Dir:     flags&entryDir != 0,
			Hidden:  flags&entryHidden != 0,
		})
		p = p[dirEntryLen+nameLen:]
	}
	return entries, next, end, nil
}

// ReadInfo is the READ_FILE reply.
type ReadInfo struct {
	FileSize uint64
	Length   uint64
	ModTime  time.Time
}

func parseReadReply(p []byte) (ReadInfo, error) {
	if len(p) < readReplyLen {
		return ReadInfo{}, fmt.Errorf("short READ_FILE reply (%d bytes)", len(p))
	}
	return ReadInfo{
		FileSize: binary.LittleEndian.Uint64(p[0:]),
		Length:   binary.LittleEndian.Uint64(p[8:]),
		ModTime:  fatTime(binary.LittleEndian.Uint16(p[16:]), binary.LittleEndian.Uint16(p[18:])),
	}, nil
}

func encodeListDir(cookie uint32, path string) []byte {
	b := make([]byte, 8, 8+len(path))
	binary.LittleEndian.PutUint32(b[0:], cookie)
	return append(b, path...)
}

func encodeReadFile(offset, length uint64, path string) []byte {
	b := make([]byte, 16, 16+len(path))
	binary.LittleEndian.PutUint64(b[0:], offset)
	binary.LittleEndian.PutUint64(b[8:], length)
	return append(b, path...)
}

// fatTime decodes FAT date/time fields; the controller writes them in UTC.
func fatTime(date, tm uint16) time.Time {
	if date == 0 {
		return time.Time{}
	}
	return time.Date(1980+int(date>>9), time.Month((date>>5)&0x0f), int(date&0x1f),
		int(tm>>11), int((tm>>5)&0x3f), int(tm&0x1f)*2, 0, time.UTC)
}

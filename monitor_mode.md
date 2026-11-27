# Monitor mode switching

How a USB host moves the WiFi Shuriken from its normal WiGLE scanning mode into
promiscuous (monitor) capture and back, what each part of the system does
along the way, and how a host finds out which channels and widths each radio
supports.

The wire formats live in two headers, which are the source of truth:

- `include/usb_capture_protocol.h` — host ↔ controller (USB vendor interface)
- `include/spi_protocol_shared.h` — controller ↔ scanner (SPI)

`tools/shuriken_capture.py` is the reference host implementation.

## Parts involved

```
 host ──USB vendor bulk──▶ controller core0 ──hand-off──▶ controller core1 ──SPI──▶ scanners (×6)
      ◀── packet/status ──   (USB, CSV, GPS)  ◀─ status ─   (scanner bus)    ◀────
```

- **Host** — opens the capture interface (vendor class, subclass `0x53`,
  protocol `0x01`) and sends command records.
- **Controller core0** — owns USB, the capture session, CSV logging and GPS.
  It decides *what* the radios should do.
- **Controller core1** — owns the scanner SPI bus. It decides *how*: it runs
  either the scan scheduler or the monitor batch engine, never both.
- **Scanners** — ESP32-C5 radios that either scan for networks or capture in
  promiscuous mode, on command.

## Modes

```
                 START (radio)                    STOP / HELLO / keepalive loss / unplug
   ┌──────────┐ ───────────────▶ ┌──────────────┐ ───────────────────────────────────▶ ┌──────────┐
   │ Scanning │                  │ Radio capture│                                       │ Scanning │
   └──────────┘ ◀─────────────── └──────────────┘                                       └──────────┘
        │  ▲          (same exits)       ▲  │ SET_CHANNEL / SET_HOP / SET_FILTER
        │  │                             └──┘ (live retune, session stays up)
        │  │
        ▼  │ STOP / HELLO / keepalive loss / unplug
   ┌───────────────────┐
   │ Synthetic capture │   START with USB_CAPTURE_START_SYNTHETIC (controller-generated
   └───────────────────┘   beacons, scanners keep scanning; for testing the USB path)
```

| Mode | Scanners | CSV logging | USB packet source |
|---|---|---|---|
| Scanning (default) | Active scans per channel schedule | Running | none |
| Radio capture | Promiscuous capture | Paused | core1, from scanner batches |
| Synthetic capture | Scanning | Running | core0 beacon generator |

The device boots into scanning and returns to it whenever a radio session ends.

## Host side: session commands

All records are little-endian and start with `UsbCaptureRecordHeader`
(magic `"SH"`, type, protocol version, length, sequence). Every command gets a
reply record echoing its sequence number and a status byte.

| Command | Effect |
|---|---|
| `HELLO` (0x01) | Starts a fresh host session: stops any session a previous host left running, drops queued output, and **restores every slot's default channel, hop and filter settings**. Replies with `UsbCaptureInfo` (slot count, max packet size, capabilities, firmware version, and the dated protocol revision `proto_rev_year.month.number`, starting at 2026.10.1; firmware without it sends a reply 4 bytes shorter). |
| `SET_CHANNEL` (0x05) | Fixed channel for the slots in `slot_mask`; clears hopping on them. |
| `SET_HOP` (0x06) | Hop list (≤ 64 entries) and dwell (≥ 10 ms) for the slots in `slot_mask`. With `USB_CAPTURE_HOP_STAGGER`, each slot starts at a different point in the list. |
| `SET_FILTER` (0x07) | Frame types (mgmt/ctrl/data), per-type snaplen (0 = whole frame) and the data mode (see [Frame filter](#frame-filter)). The 8-byte form without `data_mode` selects the default mode. The `FCS_FAIL` bit is ignored for radio capture; scanners only deliver frames received intact. |
| `START` (0x02) | Without `USB_CAPTURE_START_SYNTHETIC`: radio capture on the slots in `slot_mask`. With it: synthetic capture. |
| `KEEPALIVE` (0x04) | Must arrive (or any other command) at least every 5 s while a session runs. |
| `GET_STATUS` (0x08) | Replies, then queues a status record immediately. |
| `GET_RADIO_INFO` (0x09) | Replies with each radio's supported channels, channel widths and regulatory data (see [Radio capabilities](#radio-capabilities)). Works in any mode, with or without a session. |
| `STOP` (0x03) | Ends the session; the device returns to scanning. |
| `LIST_DIR` (0x0A), `READ_FILE` (0x0B), `CANCEL_FILE` (0x0C) | SD card file access, independent of MTP and of any session (see [SD card files](#sd-card-files)). |

Defaults after `HELLO`: slots on channels 1, 6, 11, 36, 44, 149; management and
data frames (control frames filtered); no snaplen; data mode `PASS_HANDSHAKE`;
no hopping.

### What ends a radio session

Any of these returns the device to scanning, with the same teardown:

- `STOP`
- `HELLO` from any host
- no command for `USB_CAPTURE_KEEPALIVE_TIMEOUT_MS` (5 s)
- the host deconfigures or the cable is unplugged

### Reply statuses that matter for switching

| Status | When |
|---|---|
| `OK` (0) | Accepted. For `START`, capture begins asynchronously (see below). |
| `INVALID` (−2) | Bad slot mask, channel, hop list or lengths. |
| `BUSY` (−5) | A synthetic `START` arrived while core1 is still tearing down the last radio session. Retry after a few tens of milliseconds; it has taken ~60 ms in testing. For file commands: the CSV logger or an MTP transfer holds the SD card; retry. |
| `NOT_FOUND` (−6), `IO_ERROR` (−7), `NO_STORAGE` (−8) | File commands only: no such path, SD read/seek failure, or no SD card mounted. |

`START` replies as soon as the request is recorded. Slots come up over the next
tens to hundreds of milliseconds; watch the status records to see each slot
reach monitor mode.

### Status records

Sent every second during a session and on `GET_STATUS`. Per slot:

| Field | Meaning |
|---|---|
| `flags` | `ENABLED` (in the session mask), `PRESENT` (scanner identified), `MONITOR` (capturing), `HOPPING` |
| `band`, `channel` | Channel in use now (follows hopping). Before a slot is capturing, the channel it has been asked for. |
| `packets` | Packets queued to USB from this slot this session |
| `radio_drops` | Frames the scanner dropped because its capture ring was full |
| `transport_errors` | SPI reply timeouts, abandoned batches and CRC failures |

The header carries session totals: records/bytes sent and USB ring drops. All
counters are per session (reported against a baseline taken at `START`).

### Live changes

`SET_CHANNEL`, `SET_HOP` and `SET_FILTER` during a radio session take effect
without stopping it. Only slots whose settings changed are restarted; the
others keep capturing undisturbed. A retuned slot delivers its first frame on
the new channel within ~0.05–0.2 s. A data mode change alone applies on the
controller without restarting the scanner, except switching into or out of
`TRUNCATE_ALL`, which changes the scanner's data snaplen.

### Frame filter

The controller decodes every captured frame on its way to USB (on core1, in
the batch delivery loop) and classifies it as management, control, null data,
unencrypted data, encrypted (protected) data, or EAPOL. EAPOL means
unencrypted data with an LLC/SNAP header for ethertype 0x888E, which carries
the WPA 4-way handshake. Frames of a type missing from the type mask are
dropped; the scanner also filters by type at the radio, so this is a backstop.
Data frames are then trimmed according to `data_mode`:

| `data_mode` | Unencrypted data | Encrypted data | EAPOL |
|---|---|---|---|
| `PASS_ALL` (0) | whole | whole | whole |
| `TRUNCATE_ALL` (1) | header | header | header |
| `PASS_OPEN` (2) | whole | header | whole |
| `PASS_HANDSHAKE` (3, default) | header | header | whole |

"Header" is the 802.11 MAC header: 24 bytes, plus 6 for a fourth address,
2 for QoS control and 4 for HT control. A trimmed frame keeps its original
length in `orig_len` and sets `USB_CAPTURE_PKT_TRUNCATED`, so the pcap records
it as truncated rather than as a short frame. Trimming also drops any FCS.
Null data frames are header-only already, and management frames are never
trimmed. A frame too short to hold its own header is passed unchanged.

Classifying EAPOL needs the LLC header, so every mode except `TRUNCATE_ALL`
pulls whole data frames (up to the host's data snaplen) over SPI. In
`TRUNCATE_ALL` the controller caps the scanner's data snaplen at 36 bytes,
the longest data header, which saves SPI bandwidth.

The controller prints a summary on the console every 10 s while capturing:

```
Filter 10s: 5729 frames 1627->1601 KiB; mgmt 5018 ctrl 0 null 426 open 251 prot 34 eapol 0 other 0; drop 0 trunc 285; filter 13674 us 2386 ns/f, deliver 181920 us 31754 ns/f
```

`filter` is core1's time classifying and filtering; `deliver` is all of its
time handing batches to the USB ring, filtering included.

#### Filter cost

Measured on the RP2350 at 150 MHz. The `xiao_rp2350_dot11_bench` env is a
standalone firmware that times `dot11Filter()` plus the copy into a buffer
over a fixed frame mix. Times are ns per frame:

| Frame | Classify | Copy | Filter+copy, `PASS_ALL` | Filter+copy, header kept |
|---|---|---|---|---|
| beacon 300 B | 229 | 2060 | 2654 | — |
| ack 10 B (dropped) | 240 | 346 | 681 | — |
| open data 600 B | 581 | 3626 | 4626 | 1553 |
| protected data 1500 B | 353 | 8613 | 9354 | 1293 |
| EAPOL 155 B | 588 | 1186 | 2200 | 1566 |

Classifying costs 0.2–0.6 µs per frame. Trimming a data frame saves more copy
time than classifying costs. On a mixed set of frames (597 B average), the
cost per frame is 4.4 µs for `PASS_ALL` and 1.7 µs for `PASS_HANDSHAKE`.

Live, with six radios on busy channels, the filter took 1.3–2.5 µs per frame
and the whole hand-off to USB took 15–32 µs per frame, nearly all of it the
USB ring write. At the ~900 KiB/s SPI ceiling the filter uses well under 1% of
core1. No ring drops or sequence gaps occurred in any mode.

## Controller: core0 → core1 hand-off

core0 never touches the scanner bus. It publishes a **monitor request**
(`ControllerMonitorRequest` in `include/controller_scanner_runtime.h`):

- `active` — capture on or off
- `slot_mask`
- per slot: band, channel, type mask, snaplens, and hop list / dwell / stagger
  offset when hopping

Each publish bumps a generation counter. core1 checks the counter between slot
services; when it changes, core1 copies the request and **applies** it, then
marks that generation applied. `controllerScannerMonitorApplied()` lets core0
tell when core1 has caught up (this is what gates `BUSY`). core1 publishes
per-slot status back the same way.

### Applying a request (core1)

For each slot:

1. Finish any batch exchange in flight on that slot.
2. **Slot wanted and settings unchanged** → leave it running.
3. **Slot wanted, new or changed** →
   - identify it (`CMD_ID`, monitor capability) if not already known,
   - `CMD_MONITOR_START` with its band/channel/filter,
   - if hopping, `CMD_MONITOR_HOP` with the hop list.
4. **Slot not wanted but capturing** → `CMD_MONITOR_STOP`.

While any request is active, core1 runs the monitor batch engine instead of the
scan scheduler and turns every received frame into a USB packet record.

When the request goes inactive, core1 stops every slot, marks every slot for
re-identification, and resumes the scan scheduler.

### CSV logging

CSV logging is paused by construction: core1 produces no scan results while
monitoring, so core0 has nothing to log. Nothing is buffered or replayed; when
scanning resumes, new results are logged as usual (still subject to the normal
dedupe). The console reports both transitions:

```
Monitor capture: 6 of 6 requested slots capturing (6 restarted); CSV logging paused; filter S0 ctrl filter, data handshake
Monitor capture stopped; scanning and CSV logging resumed
```

### Single producer for USB packets

The USB packet ring has one producer at a time: core1 during a radio session,
core0's generator during a synthetic session. A synthetic `START` is refused
with `BUSY` until core1 has applied the stop of the previous radio session, so
the two never overlap.

## Controller → scanner: SPI commands

All commands are 64-byte frames; the reply arrives tagged with the command byte
in the last byte of a later frame.

| Command | Scanner behaviour |
|---|---|
| `CMD_MONITOR_START` (0x20) | Aborts any scan in progress and drops unread results, then enters promiscuous mode on the given band/channel with the given filter and snaplens. Resets the capture ring and stops any hopping. Idempotent: the controller retries it freely. |
| `CMD_MONITOR_HOP` (0x25) | Installs a hop list in chunks of up to 24 entries; it takes effect when the chunk holding the last entry arrives. `total_count` 0 turns hopping off. Does not reset the capture ring. |
| `CMD_MONITOR_STOP` (0x21) | Leaves promiscuous mode and restores band mode `AUTO` so scanning can use both bands. |
| `CMD_PKT_READ` (0x23) | Captured-frame transport; see `spi_protocol_shared.h`. |
| `CMD_RADIO_INFO` (0x26) | Returns the radio capabilities the scanner measured at boot (`RadioInfoReply`). Read-only; does not touch the radio. |
| `CMD_MONITOR_STATS` (0x22), `CMD_PKT_DIAG` (0x24) | Diagnostics (used by the monitor probe build). |

Scanners never leave monitor mode on their own and keep their state across a
controller reboot. The controller therefore sends `CMD_MONITOR_STOP` whenever it
identifies a slot for normal scanning, and before starting a scanner firmware
update. An update always takes precedence over capture.

## Hopping and stagger

Hopping runs on the scanners: each retunes itself every dwell, without touching
its capture ring, and labels every frame with the band and channel it was
actually received on (so frames that land mid-hop are correct).

To keep staggered slots on different channels at the same time, all slots hop
on **shared boundaries**. When a radio session starts, core1 fixes an epoch;
each slot switches at `epoch + n × dwell`. When core1 sends a hop list it
computes, from the epoch:

- `start_index` — the entry this slot should be on now (its stagger offset plus
  the dwells elapsed), and
- `first_hop_delay_ms` — the time left until the next shared boundary.

Slots configured later, or retuned live, join the same schedule. Measured with
seven channels at 200 ms dwell: hops in list order on every slot, revisit
period within ~0.5% of nominal, and two slots on the same channel in ~3% of
samples (largely timestamp jitter: pcap timestamps are when the controller
queued the frame, not air time).

## Radio capabilities

`GET_RADIO_INFO` tells a host which channels and widths each radio can use
before it picks channels or a hop list.

### Where the data comes from

Each scanner measures its own radio once at boot, before its SPI link comes up
(`scannerRadioProbeCapabilities()`), so the probe never competes with scanning
or capture:

- **Channels:** every 2.4 GHz channel (1–14) and every 5 GHz channel in
  ESP-IDF's list (36–64, 100–144, 149–177) is tried with
  `esp_wifi_set_channel`; the accepted ones are recorded.
- **Widths:** 20/40/80/160 MHz are tried with `esp_wifi_set_bandwidth` on each
  band, once with the protocols as configured and once with 802.11n-only
  protocols. 802.11ax limits the C5 to 20 MHz, so the two differ.
- **Regulatory:** the ESP-IDF country record (`esp_wifi_get_country`): country
  code, policy, 2.4 GHz channel range, 5 GHz channel mask and TX power limit.

Band mode, channel, protocols and bandwidth are restored afterwards. core1 reads
the result with `CMD_RADIO_INFO` whenever it identifies a slot and caches it;
`GET_RADIO_INFO` answers from that cache.

### Reply layout

`UsbCaptureRadioInfoHeader` (slot count), then per slot a `UsbCaptureRadioSlot`
followed by its `UsbCaptureChannelInfo` entries:

| `UsbCaptureRadioSlot` field | Meaning |
|---|---|
| `flags` | `RADIO_PRESENT` (scanner answered), `RADIO_INFO` (its firmware reports capabilities) |
| `country` | ESP-IDF country code, e.g. `01` (world-safe default) |
| `widths_{24,5}_now` | Widths settable with protocols as configured |
| `widths_{24,5}_capable` | Widths settable with 802.11n-only protocols |
| `protocols_{24,5}` | `WIFI_PROTOCOL_*` bits configured per band |
| `country_schan`, `country_nchan` | 2.4 GHz channels the country record permits |
| `country_policy`, `max_tx_power` | Country policy (auto/manual) and TX limit in dBm |
| `country_5g_mask` | 5 GHz channels the record permits (bit *i* = *i*-th channel of 36, 40, … 177); 0 means the driver's built-in defaults, which it does not expose |

Each `UsbCaptureChannelInfo` is one channel the radio accepted:

| Field | Meaning |
|---|---|
| `band`, `channel` | The channel |
| `widths` | `CHAN_20`, `CHAN_40_ABOVE` (HT40+), `CHAN_40_BELOW` (HT40-), `CHAN_80` |
| `flags` | `CHAN_REG_ALLOWED` (country record permits it), `CHAN_REG_UNKNOWN` (record does not say); neither means tunable but outside the record |

Per-channel widths assume the capable widths and require every channel the
wider channel would span to be accepted too (`include/radio_channels.h`):
HT40 on 2.4 GHz needs channel ±4 within 1–13 (never channel 14); on 5 GHz it
uses the fixed pairs 36/40, 44/48, … 149/153, …; 80 MHz needs the whole block.

### What the C5 radios report

On this hardware every radio reports the same thing:

| | 2.4 GHz | 5 GHz |
|---|---|---|
| Tunable | 1–14 | 36–64, 100–144, 149–177 |
| Country `01` permits | 1–11 | 36–64 |
| Widths now / capable | 20 / 20, 40 | 20 / 20, 40 |

80 and 160 MHz are not supported. The tunable list is wider than the country
record because `esp_wifi_set_channel` does not enforce the country; that
matters for transmitting, not for passive capture. Capture currently always
tunes 20 MHz.

## SD card files

The capture interface can also list and read the SD card, so a host doesn't
need an MTP client (macOS has none). This is reported as the `FILES`
capability (bit 3) from protocol revision 2026.11.1. Paths are absolute, end
the command body without a NUL, and are at most 200 bytes; an empty path is
`/`.

- `LIST_DIR` takes a cookie and a directory path and replies with one page
  (up to `USB_CAPTURE_DIR_PAGE_BYTES`, 1 KiB) of entries: size, FAT
  modification date/time (UTC), directory/hidden flags and name. Start with
  cookie 0 and send back each reply's `next_cookie` until a reply has
  `DIR_END`. The cookie is the directory position, so the device keeps no
  listing state between pages.
- `READ_FILE` takes an offset, a length (0 = to the end) and a file path. The
  reply has the file size, the byte count that will follow and the
  modification time. The device then streams `FILE_DATA` (0x83) records whose
  `seq` is the command's: each has the file offset of its bytes (up to
  `USB_CAPTURE_FILE_CHUNK_BYTES`, 4 KiB), and the last has `FILE_LAST` (with
  `FILE_ERROR` if an SD read failed). There is always at least one record.
- `CANCEL_FILE`, a new `READ_FILE`, or `HELLO` ends a transfer early, without
  a `FILE_LAST` record; so does a host that stops reading for 5 s. A record
  already being sent is finished, so the host should drop `FILE_DATA` whose
  `seq` it isn't expecting.

The CSV log being written is flushed before it is listed or read, so the host
sees its current size. SD access only tries the storage lock: while the logger
or an MTP transfer holds it, file commands answer `BUSY` and a transfer waits.
`FILE_DATA` is sent after replies and before packet records, so reading a file
during a capture session can cost packet ring drops.

The host tool is `tools/shuriken-files` (Go, uses libusb through gousb):

```
cd tools/shuriken-files && go build
./shuriken-files ls -l -h
./shuriken-files get -o logs 'shuriken_*.csv'
./shuriken-files get -r -o backup /
./shuriken-files cat '/shuriken_*.csv' | head
```

Patterns take `*`, `?` and `[...]` in any path component and ignore case; quote
them so the shell leaves them alone. Like any client of this interface, the
tool sends `HELLO`, which stops a capture session another program left
running.

## Unaffected while monitoring

- **GPS NMEA passthrough** (second CDC port) — tested across a capture: 15
  sentences/s throughout, no missed fixes, no checksum errors.
- **Console** (first CDC port) and **MTP** SD access.

## Example host session

```
HELLO                                   -> OK, info (rev 2026.10.1, 6 slots, caps: synthetic, monitor, hop)
SET_FILTER  slots=0x3f  mgmt+data, no snaplen, data PASS_HANDSHAKE
SET_HOP     slots=0x3f  stagger, dwell 200 ms, [1 6 11 36 40 48 161]
START       slots=0x3f                  -> OK
  ... packet records, status record every 1 s, KEEPALIVE every 1 s ...
SET_CHANNEL slots=0x01  ch 48           -> OK   (slot 0 stops hopping; others untouched)
STOP                                    -> OK   (scanning and CSV logging resume)
```

With the reference tool:

```
tools/shuriken_capture.py --radio-info
tools/shuriken_capture.py -w out.pcap --split --hop 1,6,11,36,40,48,161 --dwell 200
tools/shuriken_capture.py -w - | tshark -i - -l
tools/shuriken_capture.py -w out.pcap --ctrl pass --data open
```

`--ctrl pass|filter` (default `filter`) passes or drops control frames, and
`--data pass|truncate|open|handshake` (default `handshake`) selects the data
mode.

A `.pcapng` output (or `--pcapng`) declares one capture interface per radio,
named `shuriken01` … `shuriken06`, so each packet records which radio heard it
(`frame.interface_name` in Wireshark/tshark):

```
tools/shuriken_capture.py -w out.pcapng
```

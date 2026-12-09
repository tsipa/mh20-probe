# CC1310 probe link

This document specifies the battery probe board built around a TI CC1310 and the radio
link to the station. The station is the ESP32 + CC1101 receiver, powered by the machine. The
code-level contract is in two shared headers:

- [firmware/station/LinkProtocol.h](../firmware/station/LinkProtocol.h): PHY constants, frame
  types, encoders, decoder and timing.
- [firmware/station/ProbeImageFormat.h](../firmware/station/ProbeImageFormat.h): flash layout,
  image header, boot selection and update bundle.

The interface between the portable probe logic and its platform (events, actions, contact
edges) is in [firmware/probe_cc1310/common/probe_core.h](../firmware/probe_cc1310/common/probe_core.h).
If this text and the headers disagree, the headers win and this text must be fixed.

## Behaviour summary

| Situation | Probe | Station |
|---|---|---|
| Sleep | Wakes every 60 s and listens for 12 ms. Contact input is disarmed. | No link. Repeats WAKE (paused in station maintenance, until its restart, and after `probe sleep`, until `probe wake` or `probe hold`). |
| Activation | Hears WAKE for its id (or broadcast) and answers HELLO at once. Repeats HELLO every 100 ms until a station reply arrives. If the contact is already closed, TRIGGERED goes first. | Repeats WAKE until a valid probe frame arrives. |
| Active, contact open | HEARTBEAT with the contact state at 10 Hz. Every 5th one opens a 3 ms reply window. | Answers each reply window (ACK, SLEEP, OTA_OFFER or DIRECTIVE). READY is high, except under `probe hold`, `probe sleep`, during an update, after a late trip (see [Timing budget](#timing-budget)) or while the probe does not run the station's parameters (PROBE_SETUP). |
| Contact closes | Sends TRIGGERED at once, 5 back to back (about 19 ms), then 10 Hz heartbeats with CONTACT set. | Trips on the first TRIGGERED (or on any frame with CONTACT set, or a new trig_count). |
| Contact opens | After 2 ms of stable open, sends RELEASED 3 times, then 10 Hz heartbeats. | Clears the trip (after a late trip READY and the loop stay off until 2 minutes after the release). |
| Off | SLEEP command, or no station reply for 30 s (3 s right after a wake or boot; after a boot with the boot HELLO phase on, its end, 130 s by default), puts it back to sleep; on its own only after one check-in. Every sleep entry restores the compiled parameters. | `probe sleep` drops READY at once and sends SLEEP in the next reply window. Machine power off simply stops the station. |
| Check-in | Before it sleeps on its own (link timeout, first-link timeout or, after a boot with the boot HELLO phase on, the end of that phase, end of a stay-awake) it sends its normal frame with a reply window and its status ("anything for me?") and obeys the answer: ACK stays, SLEEP sleeps, a directive or OTA_OFFER is done. No answer: sleep as before. After every boot or wake the HELLO is the check-in. | Answers it like any reply window; pending directives first. |
| Remote parameters | Runs the station's parameter set from RAM (never flash) after one CONFIG frame; any reset or sleep entry returns to the compiled defaults. A set that breaks the link is dropped within 30 s. | Keeps the operator's desired set in NVS (`probe config ...`) and sends it in one frame when the probe reports another set. READY is low until the probe reports it. |
| Directives | `probe reset` (reboots when the contact is open), `probe awake <s>` (no sleep, no standby, up to 30 minutes), `probe sim` (rig images), `probe dcdc on\|off` (DC/DC converter, remote images; the probe boots on the LDO and switches only on the station's command). Each result goes back in the probe's next status. | One-shot commands, resent at most 6 times, dropped after 2 minutes (a DC/DC on waits up to 10 minutes for the probe to report ready). |
| Service mode | Contact held closed for 60 s (a long trip for the machine). From the next ACK on it blinks fast (100 ms on, 100 ms off) for 2 minutes, then flashes as usual again; everything else is unchanged. | Turns its Wi-Fi service mode on and sets LINK_R_SERVICE in its ACKs. READY, outputs and waking as usual. Wi-Fi off again after 10 minutes without a web request. |

The probe LED flashes once per second while the probe is active, about five times per second
while the contact is closed, and blinks evenly for 2 minutes when the station enters service
mode; see [Probe LED](#probe-led).

## Physical layer

Both radios must match exactly.

| Parameter | Value |
|---|---|
| Frequency | 433.920 MHz (CC1101 FREQ = 0x10B071 with a 26 MHz crystal, 433.9198 MHz) |
| Modulation | 2-GFSK, BT 0.5, 50 kbps, deviation 25 kHz |
| CC1101 RX bandwidth | 135 kHz (MDMCFG4 = 0xAA, MDMCFG3 = 0xF8, DEVIATN = 0x40) |
| CC1310 RX bandwidth | 119 kHz (rxBw = 0x25; SmartRF's 98 kHz left no room for offsets, see below) |
| Station offset | FSCTRL0 = +7: the station's synthesizer runs 11.1 kHz above 433.9198 MHz, the middle of the probe's receive window (measured: the probe decodes the station from about -6 to beyond +29 kHz of station offset, the station hears the probe at 0..-2 kHz) |
| Preamble | 4 bytes 0xAA. The CC1101 sends 4 (MDMCFG1 NUM_PREAMBLE = 2) |
| Sync | 32 bits 0xD391D391 (CC1101 SYNC1/SYNC0 = D3/91, SYNC_MODE = 3, 30/32 bits) |
| Length | Variable. The first byte after sync is L, the count of bytes that follow it. L ≤ 60 |
| Whitening, FEC, hardware CRC, address check | Off on both radios |
| CRC | CRC-16/CCITT-FALSE in software over the length byte, header and body. Sent high byte first |
| TX power | Probe +10 dBm (the E70-433MT14S draws an estimated 20 mA in TX at 10 dBm from the CC1310's LDO; Ebyte: 32 mA TX at 14 dBm, 9 mA RX). Station about +10 dBm (CC1101 PATABLE 0xC0) |

Air time is (4 + 4 + 1 + L) × 160 µs. Examples: HEARTBEAT (L = 13) takes 3.52 ms, RELEASED (L = 15)
3.84 ms, WAKE
(L = 9) 2.88 ms, OTA_DATA with 48 data bytes (L = 59) 10.88 ms.

CC1310 settings come from SmartRF Studio: the proprietary 50 kbps 2-GFSK PHY, retuned to
433.92 MHz (CMD_PROP_RADIO_DIV_SETUP loDivider 0x0A, centerFreq 0x01B1; CMD_FS 433 MHz,
fractFreq 0xEB85). Use variable length, no CRC, no whitening, a 32-bit sync word and 4
preamble bytes. Both radios derive the carrier from `LINK_FREQ_HZ`, so an override moves both.

> VERIFY: regenerate `smartrf_settings.c` in SmartRF Studio 7 for the exact device and
> band. Override lists and the 433 MHz PA table differ from the 868 MHz defaults.

**Frequency offset (bench, 2026-12).** With SmartRF's 98 kHz receive filter the probe decoded
only about one station reply in ten, although every reply's sync word was found and the
station heard the probe without errors: the probe's receiver dropped a zero (read as a one)
in the long zero runs of the first bytes after the sync word (length 0x0A, type 0x82), and
the link lived on the few replies that passed until a run of 30 s without one sent the probe
to sniff, where the WAKEs failed the same way (minutes of one-way deafness). Moving the
station's carrier showed the cause and the window: -4.8 kHz and the probe found no sync word
at all, +4.8 kHz and every reply passed. The probe now receives with 119 kHz, which decodes
the station from about -6 kHz to beyond +29 kHz of station offset, and the station runs
11.1 kHz high (FSCTRL0 = +7), in the middle of that window; its own receiver compensates the
-11 kHz of the probe's frames easily (+-34 kHz). The window lies off centre: the probe's
receiver sits above its own transmitter (the station hears the probe at 0..-2 kHz). Measured
with one probe and one station; check the window again with other units (station
`STATION_FREQOFF` build option, probe `rx_frm`/`rx_sync` stats lines).

## Frames

The format is set in `LinkProtocol.h`:

```
f[0]      L
f[1]      type
f[2..5]   probe id, u32 little-endian (the target probe in station frames; WAKE may use 0xFFFFFFFF)
f[6]      sequence number of the sender
f[7..]    body (a minimum size per type; OTA_DATA carries 1..48 data bytes, DIRECTIVE its op's
          arguments, HELLO and HEARTBEAT may append the 8-byte status tail)
f[L-1..L] CRC-16, high byte first
```

Probe → station frames:

| Type | Body fields |
|---|---|
| HELLO 0x01 | flags, trig_count, battery mV (u16), fw_version (u32), reset_reason, rssi of the WAKE, protocol version; protocol 4: + status tail (always) |
| HEARTBEAT 0x02 | flags, trig_count, battery mV (u16), rssi of the last station frame; protocol 4: + status tail (only with ACKWIN, the contact open and a check-in or a pending report) |
| TRIGGERED 0x03 | flags, trig_count, age_us (u16, contact edge → start of this frame, saturating; 0xFFFF also when the edge time is unknown: a contact found closed when the input was armed), burst (frame index since the edge, saturating) |
| RELEASED 0x04 | flags, trig_count, closed_ms (u16, saturating), repeat (0..2), age_us (u16, as in TRIGGERED; protocol 3, absent in older probes) |
| OTA_REQ 0x05 | flags, slot, offset (u24), fw_version of the image being received |
| OTA_RESULT 0x06 | flags, status, fw_version |

Station → probe frames:

| Type | Body fields |
|---|---|
| WAKE 0x81 | wflags (bit 0: broadcast) |
| ACK 0x82 | rssi of the probe frame, seq of the acknowledged frame, rflags (protocol 2; only present when not 0, see below) |
| SLEEP 0x83 | reason |
| OTA_OFFER 0x84 | slot, fw_version, image_size, body_crc32 |
| OTA_DATA 0x85 | offset (u24), data |
| OTA_ABORT 0x86 | reason |
| DIRECTIVE 0x87 | dir_id (1..255; 0 = ignore), op, the op's arguments (protocol 4, only in a reply window, see below) |

Probe flags are listed in `LinkProtocol.h` (CONTACT 0x01, TRIAL 0x02, SLOT_B 0x04, LOWBAT 0x08,
ACKWIN 0x10, LINKED 0x20, OTA 0x40, RFLAGS 0x80). RFLAGS means "this probe accepts longer
bodies (the ACK with reply flags)"; protocol 2 probes set it in every frame. `trig_count`
increments once per contact closure and wraps at 256.

ACK reply flags (third ACK body byte): LINK_R_SERVICE 0x01, "the station's Wi-Fi service mode
is on" (the probe blinks fast); LINK_R_QUERY 0x02 (protocol 4), "send your status tail" (a
station that restarted and does not know the probe's parameters; older probes ignore it);
LINK_R_RXQ 0x04 (protocol 5), "send your RX quality block" (only to a probe whose tail carries
LINK_P_RXQ). The station sends the 3-byte ACK only while a flag is set and only in reply to a
frame that carries RFLAGS; every other ACK keeps the 2-byte body and its air time (3.04 ms; 3.20
ms with the flags byte). A 2-byte ACK means "no flags".

**Status tail** (protocol 4, `link_tail_t`): 8 bytes appended to the minimum body of a HELLO
(body offset 11, always) or of a HEARTBEAT (offset 5) that has ACKWIN, the contact open and a
check-in or a pending report. Never on TRIGGERED, RELEASED, OTA frames, CONTACT heartbeats or
heartbeats without a reply window.

| Byte | Field | Meaning |
|---|---|---|
| t0 | layout | `LINK_CFG_LAYOUT` the image accepts (1); 0 = no remote parameters |
| t1-t2 | cfg_id (u16 LE) | ID of the station set in force; 0 = the compiled defaults run |
| t3 | cfg_state | bits 0-1 source (0 defaults, 1 probation, 2 confirmed), bits 2-4 last revert reason (0 none, 1 link lost, 2 link timeout, 3 sleep, 4 defaults) |
| t4 | pflags | CHECKIN 0x01 (last frame before a sniff the probe starts itself), BOOT 0x02 (no station reply since reset), AWAKE 0x04 (a stay-awake runs), SIM 0x08 (the image has the contact simulator), RXQ 0x10 (protocol 5: the image sends the RX quality block on request; in every tail), DCDC 0x20 (protocol 6: the image has the remote DC/DC controller, takes the DCDC directive and ends every frame with the tail with the DC/DC block; in every tail) |
| t5 | dir_id | last directive handled since boot (0 = none) |
| t6 | dir_res | op << 4 \| result (1 applied, 2 accepted, 3 busy, 4 range, 5 format, 6 unsupported, 7 refused: protocol 6, DCDC only, for the rest of the probe's boot) |
| t7 | dir_det | range: the field index (0 for AWAKE / SIM, the argument byte for DCDC); unsupported: 0 unknown op, 1 other parameter layout, 2 not in this image; DCDC busy: the wait reason, refused: the refusal reason (the DC/DC block's numbers) |

The revert reason is written at every switch from a station set back to the defaults, cleared
when a set is applied, kept across sniff and lost at a reset. HELLO grows from 4.48 ms to
5.76 ms (L 19 -> 27), a heartbeat with the tail takes 4.80 ms (L 21).

**RX quality block** (protocol 5, `link_rxq_t`): 23 bytes directly after the status tail of a
HELLO (body offset 19) or HEARTBEAT (offset 13), never without the tail and never with the contact
closed. The probe sends it once per ACK with LINK_R_RXQ, in the next HELLO or tailed heartbeat (the
station asks again until it has one), and, once a station has asked since boot, in every check-in
and in the first HELLO after its own sniff. Its totals are cumulative and wrap, so a
lost or repeated block changes nothing: the station takes differences. A HELLO with the block is L
50 (9.44 ms), a heartbeat L 44 (8.48 ms; 4.80 ms with the tail alone); the CC1101 FIFO holds the 53
bytes, and the station's sync hold (10.26 ms) covers it.

| Byte | Field | Meaning |
|---|---|---|
| q0 | layout | 1. A receiver decodes the first 23 bytes of any layout >= 1 (fields are only appended); 0 or a short block is not decoded |
| q1 | rseq | report period number: +1 when a block is delivered (a station reply followed a frame that carried it); the same rseq again means our reply was lost |
| q2-3 | win | reply windows that ended since boot (HELLO, heartbeat with ACKWIN, OTA_REQ; not sniff RX, not a window a contact edge aborted) |
| q4-5 | ok | ... with a valid station reply |
| q6-7 | bad | ... without one, but with an entry rejected (length, software CRC) or a packet the radio core rejected |
| q8-9 | silent | ... with no sync word at all (the rest, win - ok - bad - silent, heard a sync word but nothing for us: a WAKE, another probe) |
| q10-12 | rssi_min, rssi_avg, rssi_max | dBm of the valid replies in the period; -128 if none |
| q13 | bad_rssi | highest RSSI of the rejected entries in the period: strong means "heard but corrupted" (an offset or interference), not the level |
| q14-15 | gap | longest time without a valid reply in the period, an ongoing gap included, 10 ms units, saturating at 0xFFFF |
| q16-17 | gap_boot | the same since boot (the probe saturates a running gap at 2000 s) |
| q18 | losses | probe-initiated sniff entries (unanswered check-ins) since boot |
| q19 | checkins | check-ins started since boot |
| q20 | links | unlinked -> linked transitions since boot |
| q21 | snf | sniff windows of the last sniff period up to the WAKE (saturating, 0 after boot) |
| q22 | snf_bad | ... of them with a rejected entry (a WAKE heard but corrupted) |

**DC/DC block** (protocol 6, `link_dcdc_t`, `LINK_DCDC_BLOCK_LEN` 8): the last 8 bytes of every frame
with the status tail of an image whose tail carries LINK_P_DCDC (`BOARD_DCDC_REMOTE`, see the probe
README "Station-commanded"), after the RX quality block when that rides along; never without the tail,
so never on TRIGGERED, RELEASED, OTA or CONTACT frames. It is found from the end: its last byte is its
length, 8 .. 22, always shorter than the RX quality block, so a protocol 5 station, whose test for that
block is `body >= tail end + 23` and `q0 >= 1`, never takes it for one, and decodes an RX quality block in
front of it at its fixed offset as before (the extra bytes are ignored). A receiver decodes the block
only with LINK_P_DCDC in the tail and a length byte in range; later versions append fields before the
length byte and raise it. The block reports the state; a change of it is reported at the next reply
window (a tailed heartbeat), at once for the state class (refused, armed, pending, on), the close, the
refusal, the attempt and the flags, at most every 10 s for a WAIT / READY flip or another wait reason.
WAIT / mode (a closure, its release, sniff) is transient and no report of its own: the station gates on the
contact itself, and the longer tailed heartbeat would follow each release, where the next closure is most
likely (in fixed-latency mode no closure sweep covers it).

| Byte | Field | Meaning |
|---|---|---|
| d0 | state, dry, wait | bits 0-2 state (1 REFUSED: LDO until a power-on or a reflash, 2 WAIT: an on now would be BUSY, 3 READY: an on now would be accepted, 4 PENDING: an on was accepted, the switch is due at the next quiet reply step, 5 ON), bit 3 a dry-run image (virtually on), bits 4-7 the wait reason in state WAIT (1 uptime, 2 trial, 3 vdds, 4 mode, 5 reboot, 6 ota, 7 gap, 8 awake: within 10 s of the end of a stay-awake hold in power modes 1 and 2, a power transition), else 0 |
| d1 | close, refusal | bits 0-3 close reason of this boot's last attempt (0 none yet, 1 lease, 2 link, 3 sniff, 4 vdds, 5 rf, 6 ota, 7 flash, 8 reboot, 9 trial, 10 readback, 11 unexpected, 12 lost, 13 stuck, 14 station), bits 4-7 the refusal in state REFUSED (1 reset source, 2 journal lost, 3 open attempt at boot, 4 DC/DC bits set at start, then a failure record or a failure in this boot: 5 vdds, 6 rf, 7 readback, 8 unexpected (also after a lost close), 9 stuck), else 0 |
| d2 | attempt | dir_id of the DCDC directive of the running (or pending) attempt, else of this boot's last one; 0 = none |
| d3 | flags, src | bits 0-3 flags: 0x1 OPEN_AT_BOOT (the gate found an attempt left open: the previous boot ended while on), 0x2 REC (refused by a failure record of an earlier boot), 0x4 KEEP (the running attempt stays on through sniff), 0x8 LEASE (the running attempt has a lease); bits 4-7 the reset source of a refusal |
| d4-5 | on_s | seconds on of the running attempt, else of this boot's last one (u16 LE, saturating) |
| d6 | left | seconds until the probe's earliest switch-on time, saturating at 255 (0 = reached) |
| d7 | length | 8 in protocol 6 |

Air times with the block (8 bytes, 1.28 ms more): HELLO with the tail L 35, 7.04 ms (5.76 ms without);
with the RX quality block as well L 58, 10.72 ms (9.44 ms), within the station's sync hold (it covers
`LINK_MAX_LEN`) and the CC1101 FIFO (61 of 64 bytes); a tailed heartbeat L 29, 6.08 ms (4.80 ms), with the
RX quality block L 52, 9.76 ms (8.48 ms). Trip-path frames do not change.

**Single-bit locator** (`link_crc_fix`, `link_crc_locate`; diagnostics at print time only, on
the probe's "rx bad:" dump lines and the station's BADFRAME lines as `fix=<byte>.<bit>`, `fix=none`
or `fix=ok`; byte 0 is the length byte, bit 0 the LSB). For equal lengths CRC(d ^ e) = CRC(d) ^
CRC_0(e), so the syndrome (the CRC computed over the frame XOR the CRC received) of one flipped data
bit k bits before the CRC field is x^(k+16) mod G. G = 0x11021 has order 32767, far more than the 488
bits of the longest frame, so every position has its own syndrome and none equals a single bit (a
flipped bit of the CRC field itself, found directly). The search walks 0x1021 shifted per bit (at most
464 steps, no data needed); a flipped length byte changes the frame's extent, so it is tried
separately: every one-bit change of the length byte that gives a legal length within the bytes
received, checked against the CRC at that length (a flip that cut the frame short cannot be checked).
G has the factor x + 1, so every odd number of flipped bits is detected: two flipped bits never look
like one. Three or more give a random syndrome that matches some position with a probability of
about (8L + 16) / 65536 (0.15 % for an ACK): the result is a hint, not proof; the same position in
several dumps is the signature (version 14's fault was always the same bit of byte 1 of the ACK).

**DIRECTIVE** (protocol 4): one station frame for every two-way command, sent only in a reply
window, never to a frame with CONTACT, OTA or TRIAL, and only to a probe that has sent a
status tail.

| op | Arguments | Body | Air time |
|---|---|---|---|
| CONFIG 1 | the 20-byte parameter block (see [Remote parameters and directives](#remote-parameters-and-directives)) | 22 | 6.24 ms |
| DEFAULTS 2 | none: back to the compiled set | 2 | 3.04 ms |
| RESET 3 | none: reboot once the contact is open and the RELEASED / OTA_RESULT repeats are out | 2 | 3.04 ms |
| AWAKE 4 | u8, units of 10 s: 0 = end now, 1..180 (30 minutes) | 3 | 3.20 ms |
| SIM 5 | u8: scenario 0..253, 0xFE resume, 0xFF stop (contact released) | 3 | 3.20 ms |
| DCDC 6 | protocol 6: a0 mode (0 off, 1 on; 2 = recharge on the DC/DC, reserved: RANGE), a1-a2 lease s u16 LE (0 = until a revert, at most 2000), a3 flags (0x01 keep_in_sniff; other bits RANGE). Off needs 1 byte, on 4; the station always sends 4 | 6 | 3.68 ms |

Longer arguments are accepted and the extra bytes ignored; shorter ones give FORMAT. dir_id 0 is
ignored, but the frame still counts as a station reply. Every one-shot frame up to protocol 5 is at
most 3.20 ms, the length of the 3-byte ACK; CONFIG is longer, and the station sends it only with READY
low. DCDC (3.68 ms) is sent with READY high: its 0.48 ms more still end the station's transmission
before the probe's second TRIGGERED starts (25 us + 260 us lead + 3.52 ms + 260 us = 4.07 ms after an
edge at the start of the reply), so at most the first TRIGGERED is lost, as with the 3-byte ACK, and the
trip stays within the ACK bound (the co-simulation sweeps closures across it: at most 7735 us, bound
7745 us).

### Protocol versions

The protocol is 6 (`LINK_PROTO_VERSION`; 2 added the tolerant decoding and the ACK reply flags,
3 the `age_us` field of RELEASED, the 5-frame TRIGGERED burst and `age_us` 0xFFFF for a contact
found closed at arming, 4 the status tail on HELLO / HEARTBEAT, the DIRECTIVE frame,
LINK_R_QUERY and the check-in before sniff, 5 the RX quality block on request: LINK_R_RXQ,
LINK_P_RXQ, 6 the station-commanded DC/DC: the DCDC directive, the DC/DC block, LINK_P_DCDC and the
result REFUSED); HELLO carries the probe's value. A station must keep
talking to, and updating, probe images older than itself, and a probe image must keep working
with a newer station:

- Fields are only appended to a body, and new flags only take unused bits. `link_decode()`
  accepts a body at or above the minimum length of its type and ignores the extra bytes;
  receivers ignore flag bits they do not know.
- A protocol 1 probe decoded every body at its exact length and never sets RFLAGS, so a new
  station sends it only 2-byte ACKs, also when no HELLO was heard since the station started
  (a probe that stayed linked across a station restart). OTA frames are unchanged, so it can
  be updated as before. It just does not blink in service mode.
- A protocol 2 probe with an older station gets 2-byte ACKs, read as "no flags".
- A protocol 3 RELEASED is 2 bytes longer; older stations ignore the extra field. A new station
  reads a 5-byte RELEASED (protocol 1 and 2) as "age unknown".
- An unpaired station pairs with any protocol from `LINK_PROTO_MIN_VERSION` (1) on, newer
  ones included.
- Protocol 4: an older probe drops a frame type it does not know, and a dropped reply leaves its
  link unrefreshed, so the station sends DIRECTIVE (and the QUERY bit) only to a probe that has
  sent a status tail:

  | Probe \ station | Station protocol 4 | Station protocol 2/3 |
  |---|---|---|
  | 1 | No RFLAGS: known as old at its first frame. 2-byte ACKs only, never a DIRECTIVE. Parameters "not supported", READY as before. | As before. |
  | 2/3 | HELLO without a tail: known as old, never a DIRECTIVE. After a station restart without its HELLO: at most 6 ACKs with QUERY (an unknown bit, ignored), READY held about 3 s once, then known as old. | As before. |
  | 4 | Everything below. | HELLO (19 bytes) and tailed heartbeats decode by the tolerant rule. No DIRECTIVE or QUERY ever comes, so the probe runs its compiled defaults; its check-in is answered by ACK (stay), SLEEP or nothing (sleep), the same semantics as before, one more frame per sleep entry. |
  | 4, another parameter layout | CONFIG is never sent; its defaults count as in sync. DEFAULTS, RESET, AWAKE, SIM still work. | As above. |

  OTA frames are unchanged, so a protocol 4 station updates every older image and a downgrade
  works; after a downgrade the HELLO without a tail switches the station to "not supported".
  Protocol 1 stations (exact-length decoding) are already unsupported since the protocol 3
  RELEASED.
- Protocol 5: the station asks for the RX quality block (LINK_R_RXQ) only a probe whose tail
  carries LINK_P_RXQ, and the probe sends the block only after such an ACK:

  | Probe \ station | Station protocol 5 | Station protocol 4 |
  |---|---|---|
  | 5 | Asked every `Config::rxqPeriodUs` (10 s), at once after a relink or a probe restart (in fixed-latency mode only by `probe rxq`); the block once in the next HELLO or tailed heartbeat. | Never asked: frames as in version 15 except the pflag bit and the protocol byte. |
  | 4 or older | Never asked (no LINK_P_RXQ in the tail, or no tail). | As before. |
  | 5, moved from a station 5 to a station 4 | - | Its check-ins and the first HELLO after its own sniff still carry the block; the tolerant decoding ignores the extra bytes. |

  `Config::rxqPeriodUs = 0` makes a protocol 5 station behave like a protocol 4 one.
- Protocol 6: the station sends DCDC only to a probe whose tail carries LINK_P_DCDC, and only an image
  built with `BOARD_DCDC_REMOTE=1` sets it; every other version 18 image says protocol 6 in its HELLO
  and changes nothing else on the air:

  | Probe \ station | Station protocol 6 | Station protocol 5 |
  |---|---|---|
  | 6, remote controller | Everything below ("Station-commanded DC/DC"). | Ignores LINK_P_DCDC and the block (shorter than an RX quality block; after it when both ride along), never sends DCDC: the probe stays on the LDO, READY and RX quality as before. |
  | 6, no controller (the default build) | No LINK_P_DCDC: DC/DC "not supported (no remote DC/DC controller)", never a DCDC frame; a manual on is refused at the station. | As before. |
  | 5 or older | No LINK_P_DCDC (or no tail): "not supported", never a DCDC frame. | As before. |

  `Config::dcdc = false` makes a protocol 6 station behave like a protocol 5 one. Should a DCDC frame
  reach an image without the controller, it answers UNSUPPORTED (BUILD from version 18, unknown op
  before); the station never sends one to it.
- **Parameter layouts.** A change of the parameter set, its order or a unit gets a new layout
  number (never reused). A changed default needs none (an all-ones field means "the probe's own
  default"), nor does a changed range (the probe validates against its own table and answers
  RANGE with the field). The station sends CONFIG only to a probe whose tail reports the
  station's layout.

The image header has no board field: an image built for another board (pin map) would also
be accepted by the bootloader and the station. Bundles must be built for the board they go
to.

## Probe

### Hardware interface

The probe board (P3, a round board of 49 mm diameter, [hardware/probe_cc1310](../hardware/probe_cc1310/))
uses a CC1310 module rather than a bare chip, so the RF matching and the 24 MHz crystal come ready-made. The module is the Ebyte **E70-433MT14S**: CC1310F128RSM (4 × 4 mm package,
DIO0–DIO9, 128 KiB flash), 10 × 10 mm, 20 castellated pads, a 24 MHz crystal, **no 32.768 kHz
crystal** and no RF connector (the antenna connects to a pad). The CR2477 cell sits on the board
in a side-loading holder (BT1). Ebyte's factory UART firmware is erased the
first time the module is programmed over cJTAG (read it out first, see the
[firmware README](../firmware/probe_cc1310/README.md#reading-the-factory-firmware-before-the-first-erase)).

What to order and what to solder by hand (details in the
[board README](../hardware/probe_cc1310/README.md)):

- **Order from JLCPCB:** the PCB with **Economic PCBA** of the twelve parts on the front: BT1 (CR2477
  holder), J1 (SMD MCX jack), J3 and J4 (Hirose DF13 2-pin: probe switch and probe LED), C1-C3, R1,
  R2, Q1, D1, D2. The files are in `hardware/probe_cc1310/fab`.
- **Solder by hand:** U1, the E70-433MT14S module (JLCPCB offers it only in Standard PCBA, which
  costs about $35 more per order).
- **Buy separately:** the E70 module, two Hirose DF13 2-pin cables, a CR2477 cell, and a 433 MHz
  antenna with an MCX plug.

Pin assignment, in `firmware/probe_cc1310/board/board.h`:

| Function | CC1310 pin | E70 pad (Ebyte name) |
|---|---|---|
| CONTACT (input, active low) | DIO0 | 20 (M0) |
| LED (output, high = on) | DIO1 | 19 (M1) |
| Debug UART TX (bring-up event log `BOARD_BRINGUP=1`, the default for now, or `BOARD_DEBUG_UART=1`; no debug RX) | DIO3 | 12 (TXD) |
| cJTAG TMSC / TCKC | TMS / TCK | 5 / 4 |
| nRESET | RESET_N | 3 |
| RF | ANT | 6, to the board's antenna connector |
| VCC / GND | – | 1 / 2, 7, 16 |
| Not connected | DIO2, DIO4, DIO5, DIO6, DIO7, DIO9; X32K_Q2 / X32K_Q1 | 13 (RXD), 11 (AUX), 18 (M2), 14 (LNA_EN), 15 (PA_EN), 17; 9 / 10 |

DIO8 is on no pad. The unused DIOs (DIO2 and DIO4–DIO9) are parked by the bootloader and again
by the application: input buffer off, pull-down, not driven, no edge detection or wake-up.
DIO3, the debug UART TX pin, is not touched by the bootloader (an application built with the
debug UART drives it); until the application starts it keeps its reset state (input buffer off,
no pull, not driven), and an application without the debug UART then parks it like the others.
The unused DIOs are never driven, because the manual does not say
what the module connects to them inside (DIO6/DIO7 are its LNA/PA control outputs, "can be
left floating").

| Signal | Notes |
|---|---|
| CONTACT | To the probe's switch (J3, pin 1; pin 2 GND) through ESD protection and 1 kΩ, with 1 nF at the DIO. The internal pull-up is enabled only while the probe is active; in sleep the pin is pulled down and its interrupt is off, so a closed contact draws nothing. |
| LED | To the probe LED (J4, pin 1 anode; pin 2 GND) through 330 Ω; driven high to light. |
| Programming | Pads J2 on the back of the board: VDD, RST, TCK, TMS, TXD, GND (2 × 3, 2.54 mm). The pad arrangement is in the [board README](../hardware/probe_cc1310/README.md); wiring and tools in the [firmware README](../firmware/probe_cc1310/README.md#programming-cjtag). |
| Battery | CR2477 (3 V, about 1000 mAh) in BT1 on the board; it slides out sideways. The CC1310 battery monitor (BATMON) measures VDDS, so no divider is needed. The reported voltage is the one under TX load (see ACTIVE). |

Build options that describe the module (defaults in `board/board.h`; details and how to find
the right values in the [firmware README](../firmware/probe_cc1310/README.md#the-e70-433mt14s-board)):

| Option | Default | Meaning |
|---|---|---|
| `BOARD_LF_RCOSC` | 1 | LF clock from the internal RC oscillator RCOSC_LF (CCFG SCLK_LF), calibrated against the 24 MHz crystal by TI's power driver at every radio start: about ±500 ppm. 0 = a 32.768 kHz crystal on X32K_Q1/Q2 (pads 10/9; not fitted on P2/P3, the pads are left unconnected). The RTC (the core's time base, every sleep) runs from it; the RX windows, the TX→RX chaining and air times run on the radio timer (24 MHz crystal) and stay exact. |
| `BOARD_DCDC` | 0 | 0 = the CC1310's global LDO only. 1 = its DC/DC converter, which needs an inductor the Ebyte manual does not mention; enabled without it, the chip resets in a loop. The LDO costs about 1.5 times the radio current (see [Power estimate](#power-estimate-to-be-measured)). |
| `BOARD_RF_FRONTEND_MODE`, `BOARD_RF_BIAS_MODE` | 0, 1 | RF front end in `CMD_PROP_RADIO_DIV_SETUP`: differential with external bias, TI's reference design. The E70's real setting is not documented (VERIFY on the bench). |

`BOARD_LF_RCOSC` and `BOARD_DCDC` are CCFG settings, written only with the bootloader (factory
HEX); the Makefile decodes the CCFG of every factory HEX it builds (`make`, `make factory`,
`make check`; not `make bootloader` alone) and fails if a setting did not reach it. The
front-end options are application settings and can change with a bundle.

The probe id is the 32 low bits of the factory IEEE MAC address in FCFG1, so no
per-board setup is needed.

### Modes

Implemented in `firmware/probe_cc1310/common/probe_core.c`. Timings are defaults from
`LinkProtocol.h` (`probe_default_config`).

A **station reply** is a valid ACK, SLEEP, OTA_OFFER, OTA_DATA, OTA_ABORT or DIRECTIVE addressed
to the probe in one of its reply windows. The station sends these only in answer to a probe frame
it received, so a reply proves that the station hears the probe. Only station replies link
the probe, refresh the link and confirm a trial image. WAKE is sent blind (the station
repeats it while it hears nothing), so an active probe ignores it, even inside a reply
window: a probe the station cannot hear must not stay awake, and a new image whose
transmitter does not work must not confirm itself.

**SNIFF.** The probe sleeps with the radio off. The RTC runs from the calibrated RC
oscillator (RCOSC_LF, about ±500 ppm; the sniff period's accuracy does not matter, because
the station sends WAKE back to back while it wants the probe) and the contact input is disarmed (pulled down, no interrupt), so a contact that closes now is
not seen yet. Every 60 s it listens for 12 ms. A WAKE addressed to its id, or to the
broadcast id, switches it to ACTIVE: it answers HELLO immediately, with ACKWIN set. Any
other frame, or no frame, means sleep again.

**Arming the contact input.** The input is armed (pull-up and edge interrupt) at boot and
whenever the probe leaves SNIFF. A contact that already reads closed once the pull-up has
settled counts as a contact edge at the arm time (`edge_seen` in `probe_core.h`), because a
closed contact gives no edge after arming. It is a new closure: TRIGGERED goes out first,
and the station never sees a HELLO without CONTACT from a probe whose contact is closed. When
the contact closed is unknown (it may have closed during sniff, or before a reset during a
touch), so the platform flags that edge (`edge_at_arm`) and the closure's TRIGGERED and
RELEASED frames carry `age_us` 0xFFFF: the station cannot take it for a timely trip and
latches its late-trip error (see [Station](#station)).

**HELLO until linked.** After boot or WAKE, and until the first station reply arrives, every
heartbeat slot (100 ms) carries a HELLO with ACKWIN instead of a HEARTBEAT. A HELLO that
collides with the station's WAKE cycle (the station cannot receive while it sends) is thus
repeated 100 ms later. An unpaired station pairs, and a paired one learns the version and
reset reason, within the first-link timeout instead of one sniff period later.

**Boot.** After a reset (battery inserted, OTA, watchdog) the probe goes straight to ACTIVE
with the 3 s first-link timeout and sends HELLO at once. A station that is already on
therefore links at once. After an OTA reboot, this is also how the station sees the new
version. If the contact is closed at reset, or when a WAKE activates the probe, TRIGGERED
goes first (see above) and HELLO takes the first CONTACT heartbeat slot, 100 ms later.

**Boot HELLO phase.** After a reset only (not after a WAKE), while no station has replied, the
first-link timeout does not end in a check-in and sniff: from it until `boot_hello_us` after the
boot (the platform's `BOARD_BOOT_HELLO_S`, 130 s by default, 0 = off) the probe sends one HELLO
with ACKWIN about every 1 s (+- 100 ms, a jitter seeded with the probe id, so its HELLOs do not
keep meeting the WAKE cycle of a station that comes up later, or another probe's HELLOs), each
with its normal 3 ms reply window, the BOOT flag in the tail and the 1 Hz flash; the contact
stays armed between them. The first 3 s (a HELLO every 100 ms) are unchanged, and the slot at the
first-link timeout is a plain HELLO; the slot at the end of the phase is the check-in, and
unanswered the probe sniffs as before. A station switched on during the phase links within
about a second (READY within 3.8 s in the co-simulation, worst of 24 power-up phases). The phase
ends for good at the first station reply of any kind (the next HEARTBEAT follows within 100 ms of
it, well inside the station's 350 ms READY timeout; SLEEP sniffs) or at its end, latched before
the 2^31 us reach of a clock difference, so a link loss or a WAKE later never starts it again.
Closures are handled exactly as at any other time (their CONTACT heartbeats are HELLOs on the
slow cadence, and a closure across the end moves the check-in), a trial image still resets on
time (the slots never pass its expiry), and the debug window is independent of it.

**ACTIVE (contact open).**

- HEARTBEAT every 100 ms. On every 5th heartbeat ACKWIN is set and the probe listens for
  3 ms after the frame ends.
- A station reply refreshes the link (LINKED flag). The link timeout is 30 s, or 3 s before
  the first station reply after boot or WAKE. When it expires, the probe checks in (below),
  then returns to SNIFF. After a boot with the boot HELLO phase on (the default), the 3 s
  timeout starts that phase instead, and the check-in comes at its end (see "Boot HELLO phase"
  above).
- In a reply window the probe accepts:
  - ACK: link refresh, the service flag (see below) and LINK_R_QUERY (report the status
    tail). A WAKE is ignored while active.
  - SLEEP: back to SNIFF.
  - OTA_OFFER: see [OTA](#ota).
  - DIRECTIVE: see [Remote parameters and directives](#remote-parameters-and-directives).
- The platform filters received frames before the core sees them. A frame that fails the
  CRC, comes from a probe, or is addressed to another id (not broadcast) is dropped, and
  the RX window is re-opened if at least 400 µs remain, up to 4 times. A foreign frame
  therefore does not close the window. The core checks again and ignores such frames.
- The battery is read at boot, at every WAKE and then every 60 s. The value is the lowest
  VDDS that BATMON reported at the end of a transmission since the previous reading, or
  the idle value if nothing was sent: a cold or worn cell sags under the TX load (about 20 mA)
  long before its idle voltage looks low. LOWBAT is set below 2.4 V of that loaded reading.

**Check-in ("anything for me?").** When the link deadline is reached at a heartbeat slot, that
slot's normal frame (a HELLO while unlinked, else a HEARTBEAT) goes out with a forced reply
window and the status tail with CHECKIN (no tail while the contact is closed). Any station reply
answers it and is handled as usual: ACK keeps the probe linked for another link timeout, SLEEP
sniffs at once, a DIRECTIVE or OTA_OFFER is carried out. An RX timeout, a WAKE, a foreign or bad
frame: the next step sniffs, exactly as before. A new closure clears the check-in (it moves the
deadline) and takes the normal TRIGGERED path; a later deadline asks again. This covers the link
timeout, the first-link timeout (the 31st HELLO after a WAKE, or after a boot with the boot HELLO
phase off, carries CHECKIN), the end of the boot HELLO phase (after a boot with it on, the
first-link timeout starts the phase instead and the HELLO at `boot_hello_us` carries CHECKIN;
see "Boot HELLO phase" above) and the end of a stay-awake; after every boot and wake the HELLO itself is the question (BOOT flag
until the first reply). SLEEP is not followed by a second check-in: it only comes in a reply
window opened by a probe frame, so that frame was the question, and the station puts pending
one-shot directives before SLEEP. Cost: one frame and one 3 ms window per sleep entry the probe
starts itself, about 0.13 mAs (about one minute of sniff current); nothing on the SLEEP path.

**Status reports.** A report becomes pending when a directive was handled, a parameter set was
confirmed or reverted, a stay-awake ended, or an ACK carried LINK_R_QUERY. It rides as the
status tail on every following HELLO and every heartbeat with a reply window and the contact
open, until a station reply follows a frame that carried it: the station replies only to frames
it decoded, so no acknowledgement frame is needed. After a directive the next heartbeat (100 ms
later) opens a window out of turn, so the station has the result and the new parameter ID about
100 ms after it sent the directive.

**Service flag.** Every ACK the probe accepts sets or clears its service state from
LINK_R_SERVICE (a 2-byte ACK clears it). SLEEP and the OTA replies leave it as it is; entering
SNIFF clears it. For the first 2 minutes after it rose (`service_blink_us`), the LED blinks
evenly (see [Probe LED](#probe-led)); then the normal flashes return while it stays set, because
service mode lasts as long as a service page stays open. Each rise starts a new 2 minutes (a
2-byte ACK in between, re-linking after SNIFF, a reboot). The flag changes nothing else: the
radio actions, their timing and the contact handling are the same.

**TRIGGERED.** A contact closure is handled on the edge interrupt without debounce.

- The probe aborts any heartbeat TX or RX window in progress and sends TRIGGERED
  immediately. `trig_count` increments.
- The platform reports the first and the last contact edge since the previous step
  (`edge_first_us`, `edge_us`). `age_us` is the time from the **first** edge of the closure
  to the start of the frame, so bounces do not shorten it.
- It sends 5 TRIGGERED back to back (`LINK_TRIGGER_BURST_FRAMES`, about 19 ms with the
  radio staying on). The probe's bulk capacitor (C4, 470 µF) carries this burst; the CR2477
  cannot supply the TX current (about 20 mA) continuously once its internal resistance has
  grown (cold, part used). Then nothing until one heartbeat period after the edge, then
  10 Hz heartbeats with CONTACT set and their reply windows (every 5th). OTA_RESULT repeats
  kept across the closure wait for that first heartbeat slot. The link deadline moves to at
  least edge + 100 ms + 3 s. A closure whose burst is lost entirely reaches the station with
  the first CONTACT heartbeat, about 100 ms late: the station then latches its late-trip
  error. (A probe built with `LINK_TRIGGER_SLOW_US` > 0 sends one TRIGGERED every
  `LINK_TRIGGER_SLOW_PERIOD_US` until then; the default is 0, no slow repeats.)
- If the contact bounces open and closed again before the release debounce completes,
  this is the same closure. One edge whose level already reads open again (a contact
  shorter than the interrupt latency) still counts as a closure: one TRIGGERED, then the
  release.

**RELEASING.** An opening edge starts a 2 ms debounce; every further edge restarts it from
the **last** edge. If the contact is still open after it, the probe sends RELEASED three
times back to back (repeat 0, 1, 2) and returns to ACTIVE. Each RELEASED carries the
closure's `age_us`: a closure shorter than one frame sends only one TRIGGERED, and if that is
lost the station times the closure from the RELEASED instead. The first heartbeat follows
100 ms later. A new closure at any time goes straight to TRIGGERED.

Chatter: from the first opening edge until the contact has read closed with no edge for
20 ms, a closure is "unsettled". If the input keeps toggling and the release is still not
debounced 20 ms after that first opening edge, the closed-contact schedule goes on
(the rest of the TRIGGERED burst, CONTACT heartbeats with reply windows, the link timeout), so noise on
the input cannot silence the probe. While a closure is unsettled, edges do not abort its
heartbeats. RELEASED follows once the input has been open for 2 ms.

**Trial image.** When the running image is pending and not confirmed, the probe sets
TRIAL in its flags. On the first station reply (not a WAKE) it writes `confirmed` into its
own header. If it is still unconfirmed 120 s after boot, it resets, and the bootloader
counts one trial. The reset waits while the contact is closed or RELEASED / OTA_RESULT
repeats are pending, so it never hides a closure or its release from the station.
Two bench variants (the platform's `BOARD_TRIAL_CONFIRM_S`, core `trial_defer_us`):

- *Deferred*, T s: replies before T link and refresh the link but do not confirm (no flash
  write, TRIAL stays); a reply from T s until T + 120 s confirms (it is 0 s old, so "a station
  reply within the last 10 s" holds by construction); at T + 120 s the image resets.
- *Never confirmed*, with an expiry E: no reply confirms, nothing is written, the image resets at
  E s, so the bootloader's cap of 3 trial boots returns to the confirmed image after about
  3 x E s (the rollback proof).

In both the reset waits for a closure at most 60 s after the expiry (`trial_hold_us`), then cuts
it: a broken NC wire reads as a permanent touch and must not keep an unconfirmed image running.
The planned reboot causes (expiry, end, cut) are recorded in the probe's journal. The station
sends no directive to a TRIAL frame, and the probe answers CONFIG, DEFAULTS, SIM and an OTA_OFFER
with BUSY on a trial.

**Watchdog.** The application runs the CC13x0 watchdog: reload 2 s, reset on the second
time-out, so a hang resets the probe 4 s after the last feed. It is fed once per main-loop
step and around flash erases. It catches busy hangs: a driver spinning (for example on a
radio core that no longer answers), an endless loop, an interrupt storm, an idle wait
that never ends. It does **not** count in standby, so sleeps of any length need no feed and
a probe stuck in standby is not caught; for an unconfirmed image the 120 s trial reset
covers that only while its timer still works. The bootloader starts the watchdog before it
jumps to a trial image, so a trial image that hangs, even before its own `main()`, resets
and uses up one trial per hang. This covers hangs before the image's first station reply:
that reply confirms the image (with the default `BOARD_TRIAL_CONFIRM_S=0`), and after it a hang
only resets the probe, with no rollback. A deferred trial confirms only at a reply from T s, so
hangs until then are rolled back too; a never-confirm trial is always rolled back.
A confirmed image is started without it and arms it in `main()`. The bench power modes
(`BOARD_POWER_MODE` 0: WFI only, 1: TI idle, never standby; 2: standby, the default) keep standby
off after the debug window as well; their sleeps are chunked to at most 1 s and fed for good, so
the watchdog catches every hang there, and the JTAG power domain is switched off only where
standby becomes allowed (mode 2). Details: [firmware/probe_cc1310/README.md](../firmware/probe_cc1310/README.md).

**Reset reason.** HELLO carries `reset_reason` = `SysCtrlResetSourceGet()`:

| Value | Reset source |
|---|---|
| 0 | power-on (battery inserted) |
| 1 | reset pin; also a watchdog reset, which the CC13x0 turns into a pin reset (VERIFY on hardware) |
| 2 | VDDS loss (brown-out) |
| 3 | VDD loss |
| 4 | VDDR loss |
| 5 | clock loss |
| 6 | system reset (OTA reboot, trial timeout, fault handler, debugger) |
| 7 | warm reset |
| 8 | wake-up from shutdown |

A probe image built with the DC/DC bench variant `BOARD_TEST_RESET_REASON=1` (version 17, dry run
only) reports the injected sources 2..5 here at the 4 boots after an arming power-on, so the
station shows them as `reset=N` although the real reset was a pin reset: note them in the bench
log. The DC/DC controller itself (`BOARD_DCDC_RUNTIME`) changes nothing on the air; its state is in
the probe's journal, ring and log ([firmware/probe_cc1310/README.md](../firmware/probe_cc1310/README.md),
"DC/DC on the fly"). A probe that refuses the DC/DC after a VDDR loss (4) or a clock loss (5) shows
that reset reason in its next HELLO.

### Probe LED

The core sets the LED level of every action it returns (`probe_action_t.led_on`); the level
holds through the action, sleeps included, so no pattern costs an extra wake-up. Periods are
those of the probe's LF clock (`probe_config_t`).

| Pattern | When | How |
|---|---|---|
| One short flash per second | Active (linking or linked), contact open | The heartbeat nearest to the 1 s grid is sent with the LED on: one frame plus its reply window, 4–9 ms (`led_period_us`). |
| Short flashes, about 5 per second | Contact closed (TRIGGERED burst, CONTACT heartbeats) | One frame every 200 ms (`led_period_closed_us`). |
| One flash per second, about 10–16 ms | Receiving an update (OTA), also in service mode | One OTA_REQ with its 6 ms window and the OTA_DATA reply. |
| Even blink, 100 ms on / 100 ms off | The last ACK carried LINK_R_SERVICE (station in service mode), contact open or closed, for 2 minutes from the ACK that set the flag | Replaces the two flash patterns above (not the OTA flash). The level flips at the first action at least half a period (100 ms) after the last flip, at a heartbeat or HELLO already after a quarter period, so in the 10 Hz heartbeat rhythm every heartbeat flips it (`led_period_service_us` = 200 ms; 0 turns it off). After `service_blink_us` (120 s, the last field of `probe_config_t`; 0 = while the flag is set) the patterns above return although the flag stays set. |
| Off | SNIFF (asleep), no battery | |
| SOS three times (200 ms dots, 600 ms dashes, about 20 s), then off | No bootable image (bootloader); the chip then shuts down | Reprogram over cJTAG. |

There is no low-battery pattern; LOWBAT goes to the station in every frame. The service blink
has the rate of the closed-contact flashes but a 50 % duty cycle instead of about 2 %, so it is
seen as an even blink rather than a flicker. A protocol 1 image does not know the flag and keeps
its flashes in service mode.

### Timing budget

- **Latency from contact closure to the end of TRIGGERED at the station:**
  - interrupt and radio start-up: measured on the CC1310 bench (contact simulator, 616
    touches) 1.67 ms typical and at most 2.07 ms from the edge to the first preamble bit
    with the radio off and the CPU in WFI, about 2.37 ms after standby (the 24 MHz crystal
    starts from cold; waking from standby itself takes about 0.3 ms, the edge time is
    captured by the RTC in hardware), about 0.56 ms with the radio on;
  - the first TRIGGERED of a closure is therefore scheduled (`probe_platform_t.tx_sched_us`):
    it starts exactly 2.6 ms (radio on: 0.8 ms) after the core step that saw the edge, and
    its `age_us` is the exact edge -> TX start time. Without scheduling `age_us` came from
    the learned start-up delay and missed by 60 µs typical, up to 0.46 ms (the station's
    fixed-latency trip jittered by that much). The probe waits for radio commands in WFI,
    not in TI's idle mode: waking the CPU power domain for the radio interrupt took about
    60 µs and skewed the TX timing. Measured with scheduling, before and after the debug
    window (with standby): `age_us` within -18 to +14 µs of the TX start (p1-p99, one RTC
    tick), and in fixed-latency mode (9 ms) every trip of a bench run, those with a first
    TRIGGERED lost to the station's ACK included, at exactly 9000 µs. The cost is a
    constant 1 ms (edge to station 6.1 ms; 6.16 ms at p99);
  - frame air time: 3.52 ms.
  - Worst case without loss, about 7.7 ms: a station receiver that is busy when the first
    TRIGGERED starts misses it, and the back-to-back second one trips. The receiver is busy
    if it is sending a reply, or if it has locked onto the sync word of a heartbeat that the
    closure cut short (it keeps clocking in L bytes). The co-simulation measures 3.96 to
    7.74 ms. Each further lost TRIGGERED adds about 3.8 ms. On the bench about 0.7 % of
    touches hit the station's ACK (a 3 ms reply every 500 ms) and tripped after 8.04 to
    8.07 ms instead of 5.1 ms; `probe status` counts them (`first_lost`, `burst`).
  - The station recalibrates its synthesizer (RX deaf for about 0.8 ms) at most every
    5 minutes while linked: 10 ms after its ACK to a quiet heartbeat (the probe sends
    nothing for about 100 ms after it unless the contact closes), and only if no sync word
    has arrived since. A closure at the end of that heartbeat can lose its first TRIGGERED
    to the ACK. The back-to-back second one then has its sync word at the station at most
    about 4.5 ms plus the probe's hot TX lead (radio on, request to first preamble bit)
    after the ACK, which cancels the calibration as long as that lead stays below about
    5.5 ms. The co-simulation assumes 0.2 ms and also checks 1 ms (worst trip 9.2 ms); the
    CC1310 value is not measured. A calibration right after the ACK would lose the second
    TRIGGERED as well (11.3 ms), and one 5 ms after it would do so with a hot TX lead above
    about 0.47 ms (13.7 ms with a 1 ms lead).
  - A closure in a window of about 1.8 ms just before such a calibration can lose its first
    TRIGGERED, as with a random frame loss: about 8.4 ms when the probe was asleep (1 ms
    radio cold start).
  - RX quality block (protocol 5, see [Link metrics](#link-metrics)), only with fixed-latency
    mode off: a closure that cuts a block-carrying frame (heartbeat L 44, 8.48 ms; HELLO L 50,
    9.44 ms) after its sync word leaves the station receiving it to its declared end, so the
    first two TRIGGEREDs can be lost and the third trips, after about 11.3 ms in the
    co-simulation (about 11-12 ms with the CC1310's TX leads), below the 20 ms late-trip limit.
    The window is about 2 ms of each block frame, and the probe sends one block per request:
    one every 10 s on a clean link (about one closure in 5000). A station in fixed-latency mode
    does not ask (only `probe rxq`, once), so there the worst case stays at about 7.7 ms.
- **Service mode** (the 3-byte ACK, 3.20 ms instead of 3.04 ms). A closure whose first
  TRIGGERED starts while the station sends its ACK loses that frame, as without the flag; the
  window in which this happens is 0.16 ms longer. The worst case stays at about 7.7 ms: the
  co-simulation sweeps 41 closures across the 3-byte ACK (worst 7.74 ms, bound 7.75 ms).
- **Directives and parameter pushes** (protocol 4). AWAKE and SIM (3.20 ms) and DEFAULTS and
  RESET (3.04 ms) are no longer than the ACK they replace, so the worst case stays at about
  7.7 ms (the co-simulation sweeps 41 closures across the SIM reply: worst 7.74 ms, bound
  7.75 ms); an ACK with LINK_R_QUERY is the 3-byte ACK. A CONFIG reply takes 6.24 ms: a closure
  whose first TRIGGERED starts while it is on air loses up to two frames and trips after about
  11.8 ms (co-simulation: 29 closures swept across it, worst 11.5 ms), beyond the budget and in
  fixed-latency mode beyond the budget. The station therefore sends CONFIG only with READY low
  (it is part of "the probe does not run the target", see [Station](#station)), and the probe
  applies a set only with the contact open (an edge during the reception aborts it; the station
  sends it again). The trip-relevant parameters change frame counts and the release time, never
  the time of the first TRIGGERED.
- **During an update** READY is low (see [Station](#station)), so probing must not rely on
  the probe. READY drops when the station decides its first OTA_DATA reply, before that
  reply goes on air. A closure still stops the transfer at once and is reported; READY
  returns together with the trip. The station is deaf while it sends an OTA_DATA reply
  (10.88 ms), so the trip comes within about 15.1 ms, when the fourth TRIGGERED is the
  first one the station can hear (the co-simulation sweeps the closure across the reply:
  3.9 to 15.06 ms). Two short windows remain with READY high. The OTA_OFFER reply (4.8 ms)
  goes out while READY is still high: a closure in the first 1 ms of the reply window that
  carries it trips after about 11.3 ms. A closure in the 0.15 ms between the first OTA_REQ
  and the station's decision sees READY drop right after it. Arm updates while the
  machine is not probing.
- **Late-trip error at the station** (`LINK_STATION_LATE_US` 20 ms,
  `LINK_STATION_LATE_HOLD_US` 2 minutes): a new trip that the station shows the machine more
  than 20 ms after its contact edge (frame end − air time − `age_us`; in fixed-latency mode
  more than the budget, if that is longer), or with no edge estimate (`age_us` saturated or
  unknown, or the closure seen only in a HELLO, HEARTBEAT, OTA frame or an old probe's
  RELEASED), latches an error: READY drops with the trip and stays low until the contact has
  been seen open for 2 minutes; each new closure restarts that wait from its own release, also
  one the station could not hear (during a link lapse, seen by a changed `trig_count`), from
  the first frame after it. It does not clear by itself earlier; unpairing,
  `probe hold`/`sleep`/`wake` leave it, only a station restart clears it. The machine thus
  sees a failed measurement instead of a position latched too late. The worst cases above
  stay below the limit; a trip heard only from the fifth frame of the burst (the first four
  lost) ends about 19.4 ms after the edge with the 0.2 ms hot TX lead the co-simulation
  assumes, but about 22.6 ms with a 1 ms lead (not measured on the CC1310), and then latches
  the error as well. Status: state `LATE_TRIP`, display LATE TRIP with the seconds left,
  `probe status` and `/status` (`lateError`, `lateLeft`).
- **Fixed-latency mode at the station** (`probe latency <us>`): the station can delay its
  output so that the total latency becomes a constant. It subtracts the frame's `age_us`
  and air time from a fixed budget (default 9 ms). The budget must exceed the worst case
  above: 9 ms (`probe latency 9000`, the chosen setting) covers a first TRIGGERED lost to
  the station's ACK; 12 ms would also cover a second lost TRIGGERED and the recalibration
  case (2 of 18798 trips in a 6 h bench run, before the receiver fix of version 15). In this
  mode the station asks for no RX quality block on its own (a cut block frame could cost a
  second TRIGGERED, see [Link metrics](#link-metrics)); `probe rxq` asks once. A probe that a
  station asked since its boot still sends the block in a check-in and in the first HELLO
  after its own sniff (link trouble already, at most one frame each).
  For the machine a constant latency L is an overtravel of feed × L in the probing
  direction: calibration sees it as a smaller effective stylus radius (or shifted trigger
  points) and removes it, as long as measuring uses the same feed as calibrating (another
  feed shifts every point by the feed difference × L). Only latency that varies scatters
  the points: 1 ms is 1.7 µm at 100 mm/min. A TRIGGERED frame
  with a valid `age_us` that arrives after edge + budget trips at once and is counted as
  late; a closure without an edge estimate (saturated `age_us`, or seen only in a HELLO,
  HEARTBEAT, OTA frame or an old probe's RELEASED) also trips at once but is not counted. Both
  also go through the late-trip error check above.
- **Reply windows:**
  - The probe listens 3 ms from the end of its frame, its TX->RX turnaround included. The
    station's sync word must arrive inside that window.
  - With 1.28 ms of preamble and sync, the station must start its reply within about
    1.7 ms of the probe frame's end; the target is under 1 ms (estimated 0.15–0.4 ms).
  - The station drops a reply instead of sending it into a closed window: its radio task
    must decide it by `Action::replyBy`, the window end minus 1.28 ms and 0.2 ms to load
    and start it (1.52 ms after a frame with ACKWIN, 4.52 ms after OTA_REQ).

### Power estimate (to be measured)

Estimates for the E70-433MT14S with the default build (LDO, no DC/DC; RCOSC_LF), at 3 V,
from the CC1310 datasheet scaled to the Ebyte figures (RX 9 mA, TX 32 mA at 14 dBm):

| State | Average current |
|---|---|
| SNIFF: standby about 0.7 µA (RCOSC_LF: close to the crystal figure, VERIFY), plus 12 ms of RX (about 8–9 mA) every 60 s | about 2.5 µA |
| ACTIVE: 10 heartbeats/s, each 3.52 ms of TX at 10 dBm (about 20 mA) plus about 1 ms of radio start-up; a 3 ms reply window (about 9 mA) on every 5th; the LED flashes | about 0.85 mA |
| Touch: 5 TRIGGERED back to back (about 19 ms at about 20 mA), then CONTACT heartbeats as in ACTIVE | about 0.4 mAs (0.1 µAh) per touch on top of ACTIVE |
| Service blink, on top of ACTIVE for 2 minutes after each rise of the service flag (entering service mode, and again after a re-link or restart while it stays on) | about 1–1.5 mA more (LED 2–3 mA at 50 % duty, not measured) |
| Protocol 4: status tail on a HELLO (1.28 ms more TX), normally 1-2 per wake or boot | about 0.026 mAs each |
| Check-in before a sleep the probe starts itself (one 4.8 ms frame and a 3 ms window) | about 0.13 mAs (0.036 uAh), about one minute of sniff; nothing on SLEEP |
| Parameter push per wake with a desired set that is not the defaults (HELLO tail, CONFIG instead of an ACK, forced window, report tail, confirm tail) | about 0.14 mAs (0.04 uAh); the co-simulation measures 0.11 mAs per wake |
| Stay-awake (`probe awake`), worst case 1800 s with the station gone (ACTIVE, WFI instead of standby, a HELLO every slot) | about 1.5 mAh per command (0.15 % of a CR2477) |
| Boot HELLO phase (`BOARD_BOOT_HELLO_S`, 130 s), after a reset with no station reply: about 127 HELLOs, each 5.76 ms of TX with the status tail, radio start-up, a 3 ms window and the 1 Hz flash (about 0.17 mAs each), standby between them | about 22 mAs (0.006 mAh) per boot, against 0.13 mAs for the one check-in without it; continuous (about 0.17 mA) only in a reset loop whose boots all end within the phase |

Steady ACTIVE costs nothing more with protocol 4: tails go out only with a report or a check-in.

**Peak current and the cell.** The average is within the CR2477's rating (Renata CR2477N:
1.0 mA standard, 2.5 mA maximum continuous discharge), the 20 mA frames are not: under load
VDD = cell voltage − 20 mA × the cell's internal resistance, which makers do not specify for
the CR2477 and which grows in the cold and as the cell is used (TI SWRA349 measured CR2032s
going from about 10 Ω to tens and hundreds of ohms). C1 (100 µF ceramic, about 45 µF at 3 V)
covers only about 1 ms of a frame; C4 (470 µF MnO2 tantalum, no DC-bias loss) carries every
frame and most of the 19 ms burst, so the cell supplies mainly the average current. Estimated
largest cell resistance at which VDD stays at 2.0 V (in brackets 1.8 V, the CC1310's minimum),
3.0 V open circuit, a touch at the worst moment of ACTIVE (the average current has already
lowered the capacitors): with C1 alone about 60 Ω (90 Ω) for the heartbeats and 50 Ω (60 Ω)
for a touch; with C4 about 930 Ω (1.1 kΩ) for the heartbeats and 230 Ω (410 Ω) for a touch.
Beyond that a touch resets the probe; its closure is then found closed after the reset (age
unknown), so the station latches its late-trip error instead of reporting a wrong position.
More capacitance or a shorter burst would raise the touch limit (a second 470 µF about
590 Ω (790 Ω); 3 frames about 470 Ω (670 Ω), but 3 frames no longer cover the worst cases of
the timing budget). A burst of continuous TX (the 1 s of back-to-back TRIGGERED of earlier
images) would need about 40 mF and is therefore gone: a touch is 5 frames, the rest goes in
CONTACT heartbeats.

A CR2477 (about 1000 mAh nominal) therefore lasts at most about 49 days of continuous
ACTIVE time. Its usable capacity is somewhat lower, because these cells are specified for
smaller loads, and the voltage under load (which LOWBAT reports) falls first; plan for 4 to 6
weeks. C4's leakage (typically below 1 µA at 3 V, VERIFY) adds to SNIFF. The service blink costs at most about 0.05 mAh per rise of the
service flag; service mode itself costs the probe practically nothing more (its ACKs are one
byte longer), also when a forgotten page
keeps it on for hours.
In SNIFF only, the battery life is limited by self-discharge. On a module that has the DC/DC
inductor, `BOARD_DCDC=1` gives about 1.8 µA in SNIFF and about 0.6 mA ACTIVE (RX about 5.5 mA,
TX about 13 mA at 10 dBm).

## Station

Implemented in `firmware/station/`, which replaces `firmware/probe_rx` for the CC1310 probe.
The logic is in `StationLink.h` (portable, host-tested). The CC1101 packet driver is in
`Cc1101Packet.h`.

### Link and outputs

- **Pairing.** The station stores one paired probe id in NVS. When it is unpaired, it sends
  broadcast WAKEs and pairs with the first probe that answers with HELLO (id 0 and the
  broadcast id never pair). The UART command `probe pair` clears the pairing. The unpaired
  station pairs only on a HELLO and stops answering the active probe, so the probe pairs
  again about 90 s later: its 30 s link timeout, then one 60 s sniff period until it hears
  the broadcast WAKE. Removing and re-inserting the probe battery pairs it at once, because
  a booting probe sends HELLO immediately.
  - A probe keeps no pairing of its own: a sleeping probe answers **any** broadcast WAKE at
    its next sniff. An unpaired station in range of several probes therefore adopts
    whichever sleeping probe hears it first, possibly another machine's, and every station
    paired with that probe then keeps it awake and reports its closures. With several stations and probes
    in range, pair one at a time: while one station is unpaired, keep the other probes out
    of range or remove their batteries, and the other stations paired (a paired station
    wakes and answers only its own id). Check the paired id in `probe status` or on the
    display before using the machine.
- **Waking.**
  - With no link, the station repeats a cycle: a WAKE frame (2.88 ms), then 3.5 ms of RX.
  - A sync word received in the RX gap extends the RX until the frame is complete.
  - Any valid frame from the paired probe stops the WAKE cycle.
  - Waking pauses only in station maintenance (a station firmware upload, saved settings or a
    requested restart, until the restart) and after the UART command `probe sleep` (until
    `probe wake` or `probe hold`; a `probe awake <s>` wakes the probe for that time only),
    never for Wi-Fi.
- **READY output.** High only while the paired probe is linked and monitoring for the
  machine: valid frames from it have arrived within the last 350 ms (after 1 s of silence
  the station resumes waking), and none of these holds:
  - `probe hold` (the probe stays awake, the outputs inactive);
  - `probe sleep`: READY drops at the command, before the probe has disarmed its input;
  - an update runs: from the station's first OTA_DATA reply (or any probe frame with the
    OTA flag) until its verdict after the probe's restart (display UPDATE, state
    `PROBE_UPDATE`). The station is deaf for 10.88 ms per OTA_DATA reply, so the latency
    budget does not hold then. `probe update off` ends the wait for a verdict;
  - a late-trip error is latched (see [Timing budget](#timing-budget)): until the contact
    has been seen open for 2 minutes (state `LATE_TRIP`);
  - protocol 4, state `PROBE_SETUP` (display SETUP): the probe does not run the station's
    parameter target (its compiled defaults, or the operator's desired set), including while a
    push is on its way and while the parameters are unknown after a station restart; during a
    CONFLICT; while a `probe reset` is pending (see [Probe parameters and directives](#probe-parameters-and-directives)).

  Both outputs are also inactive (READY low, loop open) when the radio task has not run for
  100 ms, under the output guard of `MachineOutputs.h`, in station maintenance (until the
  restart), and while the station writes flash (NVS settings or pairing, a probe bundle
  upload), because a flash write stalls the radio task. Wi-Fi is no input: READY behaves the
  same with Wi-Fi on or off.
- **Contact and trip.**
  - Contact is closed after TRIGGERED, or after any frame with CONTACT set or with a
    `trig_count` different from the last one seen. The count is compared only while
    linked: the HELLO of a restarted probe and the first frame after READY dropped resync it
    (a restarted probe counts from 0). A HELLO is a restart when it has no status tail
    (protocol 1-3 send HELLO only at boot and wake) or its tail has BOOT; a protocol 4 HELLO
    without BOOT while linked comes from a probe under a stay-awake whose link timed out (it
    sends a HELLO in every slot then) and is compared like a HEARTBEAT, so a closure missed in
    full still trips (with the late-trip error). In OTA_VERIFY, too, only a restarted probe
    gives the verdict.
  - It opens after RELEASED, or after a frame without CONTACT and with the same
    `trig_count`.
  - Machine outputs keep the existing `MachineOutputs::levels(link, contact)` mapping
    and output guard, with READY as the link input.
- **Reply windows.** On every frame with ACKWIN, the station answers with one of, in this order:
  - a pending one-shot DIRECTIVE (RESET before AWAKE before SIM: an AWAKE or SIM sent before a
    RESET would be lost by it), protocol 4 and only to an eligible frame (below);
  - SLEEP, if requested;
  - OTA_OFFER, if an update is armed and the probe runs a different version;
  - the parameter push (DIRECTIVE CONFIG or DEFAULTS), eligible frames only; after SLEEP and the
    offer, because a sleep and an update's reboot restore the defaults anyway;
  - ACK otherwise, with LINK_R_SERVICE in service mode and LINK_R_QUERY while the parameters are
    unknown (at most 6 times), if the answered frame carries RFLAGS.

  Eligible for a DIRECTIVE: a HELLO or HEARTBEAT of a probe that has sent a status tail, without
  CONTACT, OTA or TRIAL (a trial image is confirmed by a plain ACK, never by a directive that
  exercises new code in the same step), the contact open at the station, no transfer or verdict
  pending, no other directive in flight. One DIRECTIVE per window.

  The reply should start within 1 ms of the probe frame's end and must start within about
  1.7 ms; a reply the radio task decides after `Action::replyBy` is dropped (see
  [Timing budget](#timing-budget)).
- **Radio task** (`StationRadio` in `Cc1101Packet.h`). Every wake-up reads all complete
  packets in the RX FIFO, oldest first, each with its own end time stamped by the GDO0
  interrupt (also a packet that ends while the task is draining; a packet whose end the
  interrupt has not stamped yet gets the current time, never an earlier packet's), and
  sends only the last reply. When the link drops, the RX FIFO is flushed
  once, so a stale frame can never be fed later as a fresh one. A GDO0 interrupt storm or a
  lost IOCFG0 value (checked about once a second) makes it reset and reconfigure the
  CC1101.
- **Recalibration.** The CC1101 calibrates only when it passes through IDLE, which costs
  about 0.8 ms of RX. Unlinked, a calibration rides on a WAKE at most every 30 s. Linked, at
  most every 5 minutes, it runs 10 ms after the station's ACK to a contact-open HEARTBEAT,
  and only if no sync word has arrived since, nothing is being received or sent and no
  WAKE is due.
- **Commands** (UART, 115200 baud):

  | Command | Effect |
  |---|---|
  | `probe help` | Lists the probe commands. |
  | `probe status` | Link, probe, frame and radio counters (`first_lost`: closures tripped by a later frame of the TRIGGERED burst because the first one was lost), update and fixed-latency state (`burst`: burst index of the TRIGGERED that tripped the last closure), the late-trip error (limit in force, hold, seconds left, count, last latency), `service_flag` and `service_holds`, the touch lengths (see below). |
  | `probe sleep` | READY drops at once; SLEEP is sent in the next reply window; no WAKE until `probe wake` or `probe hold`. Ends a stay-awake. |
  | `probe wake` | Normal operation: wake the probe, outputs follow it. Also ends `probe hold`. |
  | `probe hold` | Keep the probe awake but leave READY low and the loop open. Also ends `probe sleep` (the station wakes the probe again). |
  | `probe pair` | Clear the pairing (see Pairing). |
  | `probe update` | Arm the stored bundle; it is offered in the probe's next reply window. |
  | `probe update off` | Cancel the update; also stops waiting for the verdict of a finished transfer. |
  | `probe latency <1000-60000>` | Fixed-latency trip with this budget in µs (saved in NVS). |
  | `probe latency off` | Trip as soon as a frame arrives (default). |
  | `probe stats save` | Write the touch lengths to NVS now (READY is held low during the write). |
  | `probe stats reset` | Clear the touch lengths and write them to NVS. |
  | `probe rxq` | Ask the probe for its RX quality block once (see [Link metrics](#link-metrics)), also in fixed-latency mode, where the station never asks on its own; `probe status` shows the report. |
  | `probe config` | The parameter table: name, unit, desired value, the probe's value (when known), default, range; the desired and reported IDs, the state and the directive slots. |
  | `probe config set <name> <value>` | Set one desired parameter (natural units: s, ms, frames; range checked, clear errors). Saved in NVS (READY low for the write); sent in the probe's next reply window. |
  | `probe config default [<name>]` | One parameter, or all, back to the probe's own default. |
  | `probe config retry` | Clear a failure mark and push again. |
  | `probe reset` | Restart the probe in its next reply window once its contact is open (READY low until it is back). |
  | `probe awake <1-1800> \| off` | Keep the probe out of sniff and standby that long (rounded up to 10 s), e.g. to attach a debugger without RST; ends on its own, with `probe awake off` or `probe sleep`. Under `probe sleep` the station wakes the probe for it and lets it sleep again afterwards (sleep mode stays; READY stays low); `probe awake off` never wakes a sleeping probe. |
  | `probe sim <0-253> \| on \| off` | Contact simulator of a rig image: select a scenario, resume, stop. Other images answer unsupported. |
  | `probe dcdc [on [<1-2000 s>] \| off \| rearm \| auto on\|off]` | The probe's DC/DC converter, protocol 6 images with the remote controller only: show the state, switch on once (when the probe reports ready), off ("no", also sets auto off), clear the failure mark, auto. See [Station-commanded DC/DC](#station-commanded-dcdc). |

  The service page shows the same status, accepts probe update bundles and has a parameter
  table with Set / Default buttons, All defaults, Retry, Reset probe and Stay awake.
- **Touch lengths** (`StationLink::TouchStats`, for spotting electrical noise on the machine:
  noise shows up as many closures under a few milliseconds). Every closure is counted once by
  the `closed_ms` of the first RELEASED heard (closing edge to the release that stayed open) in
  one of five bins, under 1 ms, 1-4 ms, 5-19 ms, 20-99 ms and 100 ms or more, plus the shortest
  closure seen. A closure whose three RELEASED frames were all lost has no length (the
  `closures` counter has it). The counters survive restarts: one fixed 28-byte NVS blob
  (namespace `probe-stats`, key `touch`), rewritten in place, so it never grows. An NVS write
  holds READY low and stalls the radio task, so the station writes the blob on its own only
  while READY is low anyway (no link, `probe sleep` or `probe hold`, an update, a late trip),
  only when the counters changed and at most every 10 minutes; `nvs=pending` in `probe status`
  marks counts not written yet. Counts of a session with READY high all the time are lost at
  power-off unless `probe stats save` is given first.

### Probe parameters and directives

`StationLink.h` (host-tested) holds the logic; `ProbeParamText.h` formats the text, `station.ino`
stores the set.

- **Desired set.** One 28-byte NVS blob (`DesiredConfig`, namespace `probe-cfg`, key `desired`:
  magic, the 20-byte parameter block, 4 reserved bytes), written only on operator commands with
  READY held low (like `probe latency`). An invalid blob (magic, layout, reserved bytes, a value
  out of range, an interrupted write) gives the defaults and a message at boot. The set belongs to
  the station (one station, one machine, one probe): unpairing keeps it. On every change the
  station picks `gen` (the smallest value whose ID differs from the previous desired ID and from
  the station set the probe last reported), so a CRC clash of a multi-field change cannot fake
  convergence; a single-field change never needs it. The same value again changes nothing.
- **Target and match.** The target is NONE (directives off, nothing known yet, an older probe,
  another layout on its defaults, CONFLICT), DESIRED (a set that is not all defaults, no failure
  mark) or DEFAULTS (otherwise; also for a probe on a set the station cannot read). It matches
  when the probe reports the desired ID on a station set, or the defaults for DEFAULTS.
- **Push.** When the target does not match, the station sends CONFIG (or DEFAULTS) in the next
  eligible window; the probe reports the new state in its forced window 100 ms later. A push
  episode has at most 6 sends; then the mark NO_ANSWER (target DESIRED) or DEFAULTS_FAILED.
- **Judging.** One directive is in flight at a time, judged at the next eligible frame (a HELLO
  or HEARTBEAT with a reply window and the contact open, or a HELLO with BOOT). The probe repeats a
  pending report on every such frame, so a frame without the result proves the directive was
  lost (resent with the same id for one-shots; a push counts in its budget). A frame the station
  did not hear judges nothing, so a lost result never causes a resend. Ids are seeded from the
  probe's reported `dir_id` and never equal it, and the op nibble and the reported config ID are
  checked, so a stale result after a station restart is never taken for a new directive.
- **Failure marks** (RAM only: a station restart allows at most one more attempt).

  | Mark | Set by | Effect | Cleared by |
  |---|---|---|---|
  | NO_ANSWER | 6 sends without a match | target DEFAULTS | the probe's next HELLO, a change, `probe config retry` |
  | LINK | a set this station watched on probation came back reverted with LINK_LOST | target DEFAULTS | a change, retry |
  | RESTART | 2 resets that are not power-on (battery change), our RESET or an update, within 10 minutes of the probe taking the desired set | target DEFAULTS | a change, retry |
  | REJECTED | the probe answered RANGE or FORMAT (the field is shown) | target DEFAULTS | a change, retry |
  | LAYOUT | the probe answered UNSUPPORTED (layout) | target DEFAULTS | a change, retry |
  | CONFLICT | two pieces of evidence of another paired station within 10 minutes: after a match, the probe's set changed without a sniff revert or a reboot (another station pushes its own), or a station frame other than WAKE addressed to the probe (we never hear our own; the other station's replies can clear the probe's pending report before we hear its tail, so our view could be stale even with equal sets) | no pushes, READY low | retry, a change |
  | DEFAULTS_FAILED | 6 DEFAULTS sends without the probe taking them | READY low ("probe keeps unknown parameters"; the station never resets the probe by itself, any sniff reverts it anyway) | the next HELLO, a change, retry |

  A LINK_LOST revert that no watch of this station boot covers (the station was off, a machine
  power cycle during the probation) is ignored and the set pushed once more.
- **READY.** Low while the probe does not run the target (also while it is unknown, after a
  station restart: at most about 1 s for a protocol 4 probe asked with QUERY, about 3 s once for
  a protocol 2/3 one, and while a push is on its way), in CONFLICT and while a RESET is pending
  (the reboot drops the link and re-arms the input). The compiled defaults are the known-good,
  tested state every reset and sleep returns to: READY stays high on them, also after any
  failure mark, so a failed tuning attempt is no machine outage. The operator's desired set is
  range-checked twice: READY is high with it, on probation too. Anything else (the previous set
  after a change, another station's, a set the station cannot read, nothing known) is a set
  nobody approved now. At link-up after a wake READY rises about 0.1 s later than without a
  desired set; an operator change dips READY for about 0.3-0.6 s (NVS write, one window, the
  report). `setup` in `/status` and the display detail give the reason (reading, sending,
  conflict, reset pending, unknown set).
- **One-shot slots** (RESET, AWAKE, SIM; one each, a new command replaces the old). A command
  puts its slot in PENDING; the next `feed()` or `poll()` stamps it (`apply()` has no clock). One
  id per command for all its resends, at most 6 sends, dropped 120 s after the command if not
  done (never run hours later). A probe that turns out to be protocol 1-3 after the command makes
  the slot unsupported at once.
  - RESET answers no HELLO with BOOT (no station reply since the probe's reset): if it rebooted at
    once and the next HELLO were lost, a later HELLO of the new boot could not be told from a
    repeat of the old one, and the RESET would go out again (a second reboot). That window gets
    an ACK, which ends BOOT, and nothing that the reset would undo; the RESET follows in the next
    window. Reboots are recognized by BOOT after a frame without it, or a seq that did not move
    on (a signed 8-bit difference, so a long one-way run of repeated HELLOs that wraps the seq is
    still one boot). RESET is done at the first reboot after a send. Sent and not shown lost, or
    accepted (the probe waits for its contact to open), it never expires: the probe would still
    reboot after the release, with READY high again. It ends at the reboot, or when an eligible
    frame shows it lost (then EXPIRED if the 120 s are over, else sent again).
  - AWAKE runs until its estimated end, a HELLO with BOOT, a tail without the AWAKE flag,
    `probe awake off` or `probe sleep`. Given under `probe sleep`, it keeps sleep mode: the
    station wakes the probe and answers ACK instead of SLEEP while the AWAKE is pending, sent or
    running, and SLEEP again once it is over (or cancelled, expired, refused). `probe sleep`
    cancels a pending or unconfirmed AWAKE and ends a running one (SLEEP in the next window).
- **Shown** in `probe config`, one line of `probe status`
  (`Parameters desired=47E5 probe=47E5 confirmed revert=none state=in sync sends=0/6 | reset=- awake=running 512 s sim=- | checkins=3 one_way=1 directives=5 queries=1`),
  event lines on the console (confirmed, failed, rejected, conflict, directive results),
  `/status` (below) and the service page. `one_way` counts check-ins the station heard while it
  was linked: its replies had not reached the probe for a link timeout.
- **`/status` fields** (`ProbeParamText::json()`, appended by `statusJson()` from a 2048-byte
  buffer; the host test checks that every state gives valid JSON well inside it). The page reads
  the rows by index, so their order is part of the format:

  ```
  "setup": null | "reading probe parameters" | "sending probe parameters" | "probe parameters conflict"
           | "probe reset pending" | "probe runs unknown parameters",
  "params": {"state": "<the state text of probe config>", "reason": null | "<failure mark>",
             "desired": "47E5" | null, "probe": "47E5" | null (null: unknown or the defaults),
             "source": "defaults" | "probation" | "confirmed" | null,
             "revert": "none" | "link lost" | "link timeout" | "sleep" | "defaults" | null,
             "layout": 1 | null, "sends": 0,
             "rows": [[name, unit, desired | null (the probe default), default, min, max, zeroOk, probe | null], ... 9 rows in table order]},
  "directives": {"reset": {...}, "awake": {...}, "sim": {...}}   each {"state": "none" | "pending" | ... | "cancelled"}
                plus "id", "tries", "arg", "det" unless none, and "units", "left" (s) for a running AWAKE,
  "checkins": 3, "oneWay": 1
  ```

Example of `probe config`:

```
Probe parameters (layout 1): desired 47E5 (2 changed), probe 47E5 confirmed, state in sync, sends 0/6.
name                  unit    desired   probe   default  range
link_timeout          s       60 *      60      30       5-300
trigger_burst         frames  3 *       3       5        2-5
release_debounce      ms      default   2       2        1-10
...
service_blink_time    s       default   120     120      0 (while the service flag is set) or 10-1800
* = set by you; default = the probe's built-in value; probe ? = not known.
Directives: reset -, awake running (~512 s left), sim unsupported.
```

### Service mode (Wi-Fi)

`ServicePolicy.h` (`StationService::Policy`, host-tested) decides when the service network
(Wi-Fi and the web page, `ServiceWeb.h`) runs. The user's view is in
[wifi-update.md](wifi-update.md#cc1310-station-service-mode).

| Phase | Wi-Fi | Ends |
|---|---|---|
| BOOT | On, as configured | At the first valid frame of the paired probe (an upload or a restart in progress holds it open until it ends). |
| OFF | Off | At a service gesture. |
| SERVICE | On, as configured (access point, router or both) | 10 minutes (`IDLE_MS`) without an authenticated web request; at a restart. |

- **Gesture.** `StationLink` counts a hold (`Stats::serviceHolds`) when the paired probe's
  contact has been seen closed for 60 s (`Config::serviceHoldUs`), judged on frame end
  times: the hold starts at the first frame that leaves the contact closed and counts at the
  first frame that still shows it closed 60 s later. A frame that opens the contact, a link
  loss (no frame for 350 ms, also seen by `poll()`) or unpairing restarts it; the raw contact
  state is used, also in fixed-latency mode. Each hold counts once. A hold enters SERVICE from
  BOOT or OFF; in SERVICE it restarts the idle timer.
- **Idle timer.** Every authenticated request (page, status poll, upload chunk) restarts it;
  an upload or a restart in progress holds it. Unauthenticated requests do not count.
- **Reply flag.** `loop()` passes the phase to the link (`setService()`) at the top of each
  pass, before the policy update, so the flag follows one pass later. The pass that enters
  SERVICE also starts the Wi-Fi, which blocks `loop()` (up to a few seconds; the radio task
  keeps running), so the ACKs carry LINK_R_SERVICE from the next reply window after the Wi-Fi
  start (within about 0.5 s of it; the CONTACT heartbeats keep their reply windows). At the end
  the flag goes the same way, within about 0.5 s after the Wi-Fi stop.
- **Outputs and link.** The phase decides neither READY nor the outputs nor waking. Only the
  link calls and the output drive run under the link lock; no Wi-Fi, web, serial or NVS work
  does.
- **Shown** on the display (`SERVICE` in front of the Wi-Fi state in the first line; while the
  contact is held, `HELD 12s, SERVICE AT 60s` from 3 s on), on the serial console (event
  messages, `HOLD=..s/60s` and `WIFI=phase(seconds left)` in the status line) and on the page
  (Service Wi-Fi state and time left).

## Link metrics

Version 16 / protocol 5. Version 14 lost about 89 % of the station's replies at the probe (a carrier
offset against the probe's 98 kHz filter: the CRC failed, always at the same bit of byte 1 of the
ACK); only the probe's UART dumps showed it, the station saw nothing wrong. The metrics below make
such a fault visible on the station alone, also with a field image (no probe log).

### Probe (every build, `probe_core.c`)

The core counts, from the events the platform delivers anyway (no clock read, no output, no wait):

- every reply window that ends (HELLO, heartbeat with ACKWIN, OTA_REQ; not a sniff RX, not a window a
  contact edge aborted) as ok (a station reply), bad (no reply, but the platform rejected an entry
  for its length or software CRC, or the radio core counted a packet not OK), silent (no sync word)
  or other (a sync word, nothing for us); the platform reports per RX action `rx_bad`, `rx_sync` and
  the highest RSSI of the rejected entries (`probe_event_t`);
- the RSSI of the valid replies (min / sum / count) and the highest RSSI of rejected entries, per
  report period and per platform interval;
- the time without a valid reply, running from each reply and from boot or WAKE, frozen in sniff,
  saturating at 2000 s: its maximum per period, per interval and since boot;
- unanswered check-ins (probe-initiated sniff entries; a SLEEP is none), check-ins, links;
- sniff windows per sniff period until the WAKE, and those with a rejected entry.

The report period ends when a block is delivered (`rseq` + 1); the interval when the platform's
stats snapshot reads it (`probe_rxq_interval()`). About 70 bytes of RAM, a few compares per step.

The block (see [Frames](#frames)) goes out only after an ACK with LINK_R_RXQ, once per request: in
the next HELLO or tailed heartbeat (a station that did not get it asks again in its next ACK). Once
a station has asked since boot, also in every check-in and in the first HELLO after the probe's own
sniff (an unanswered check-in), so the station learns what happened before the loss. Never on
TRIGGERED, RELEASED, OTA frames or with the contact closed. Until a protocol 5 station asks, every
frame is that of version 15 except the pflag bit and the protocol byte. Once per request keeps the
long frame rare also when the downlink fails (see "Cost and risks" below): a lossy downlink adds no
blocks, an unlinked AWAKE does not put one in every HELLO.

The bring-up log (BOARD_RX_DIAG, default with the log) prints the interval in four more stats lines
(firmware/probe_cc1310/README.md, "Receiver diagnostics"), a "link lost" / "link up" line at every
unanswered check-in and link, the locator on the "rx bad:" dump lines, and the sniff RSSI without
the receiver start (version 13-15 logged a bogus 0 dBm there).

### Station

Per frame (`StationLink::Link::feed()`, O(1), no SPI access between a frame end and its reply): the
paired probe's frames, RSSI and CC1101 LQI (7 bits, lower is better), the longest gap between two of
its frames while linked, its sequence numbers (a gap of up to 64 counts as lost frames, a larger one
as a jump; not across a loss or a restart's HELLO; heartbeats aborted by a contact edge before their
TX and frames the probe failed to send count as lost too), bad, discarded and foreign frames
(`lastFeed`), replies built and dropped (`replyDropped()`: decided too late, replaced in the same
drain, or a failed TX), the windows heard. Per window the radio task (`StationRadio`, Cc1101Packet.h)
adds its sync words (GDO0 rising edges, our own frames subtracted), packets, RX_SKIP / RX_ERROR
reads, bad frames carrying the paired id (corrupted probe frames rather than noise), FREQEST
min/max/last (`freq_off` is now the last station minute's, no longer "since the last `probe
status`"), the noise floor (an RSSI read at most every 100 ms at the end of a service pass when
nothing is on the air for 1 ms, kept only if no sync word follows within 1.5 ms; never in the reply
path) and up to 3 bad frames with their bytes.

**The report.** The station asks a probe that advertises LINK_P_RXQ (`Config::rxqPeriodUs`, 10 s; at
once after a relink or a probe restart; repeated in every ACK until a block arrives: a lossy downlink
is exactly when it matters). Never on its own in fixed-latency mode; there `probe rxq` asks once (the
same repetition until a block arrives), and `probe status` shows the last report. The first block after a restart, a counter that went back or an
inconsistent block only sets a baseline; then each block's differences against the previous one,
set against our own counts in between (windows heard, replies sent = built - dropped, both counted
before the frame that carries the block, as the probe counts), give:

- `up_lost` = its windows we did not hear (win - heard),
- `not_sent` = windows heard but not answered in time (heard - sent),
- `down_lost` = replies sent that it did not receive as valid (sent - ok): its `bad` part was heard
  but corrupted (the version 14 fault), its `silent` part never arrived.

A second station paired to the probe makes ok > sent (clamped; the CONFLICT logic flags it). The
probe's stats minute and the station's window are not aligned: the decomposition is aligned per
report, not per minute.

**Loss and relink records.** At each READY loss: its cause (`sleep`: the last reply was SLEEP or
sleep mode; `restart`: an update or a RESET pending; `checkin`: the last frame was a check-in, so our
answer did not reach the probe; `silent` otherwise), the last frame and the window so far. At the
first frame after a loss: its type, whether the probe restarted, its reset reason, the WAKEs since.

**Serial lines** (`LinkStatsText.h`; the 1 s state line is unchanged). Every minute, `loop()` closes
the window and prints:

```
LINKSTATS t=<s> frames=<n> lost=<seq lost> bad=<n> bad_id=<n> disc=<n> skip=<n> rxerr=<n> syncs=<received> false_sync=<n> rssi=<min>/<avg>/<max> lqi=<best>/<avg>/<worst> bad_rssi=<dBm> freq=<min>..<max>kHz noise=<min>/<avg>/<max>(<n>) gap=<ms> gap_boot=<ms> losses=<n> relinks=<n> polls=<n> reports=<n>[ warn=<flags>]
PROBERX t=<s> win=<n> heard=<n> sent=<n> ok=<n> bad=<n> silent=<n> up_lost=<n> not_sent=<n> down_lost=<n> rssi=<min>/<avg>/<max> bad_rssi=<dBm> gap=<s.d>s gap_boot=<s.d>s losses=<n> checkins=<n> links=<n> sniff=<windows>/<corrupted> report=#<rseq> <age>s[ warn=...]
```

(PROBERX once a report is known; `false_sync` = received syncs - frames - foreign; unknown values
print "-"). At events: `LINK LOST t=<s> cause=<...> last=<TYPE> flags=0x<xx> seq=<n> rssi=<dBm>
lqi=<n> freq=<kHz> | minute: frames=<n> lost=<n> bad=<n> | probe: ok=<ok>/<win> bad=<n> silent=<n>
gap=<s>s (report <age>s old|none)`, `LINK UP t=<s> down=<s.mmm>s|- first=<TYPE> restarted=<0|1>
reset=<n> wakes=<n> rssi=<dBm> lqi=<n>` and `BADFRAME t=<s> len=<L> rssi=<dBm> lqi=<n>
id=<paired|other> fix=<byte>.<bit>|none|ok: <hex bytes>` (at most 3 per minute). Warnings:
`downlink` (down_lost >= 2 and >= 5 % of sent), `uplink` (up_lost >= 2 and >= 5 % of the windows),
`frames` (seq lost >= 3 and >= 2 %), `corrupt` (>= 3 bad frames with the paired id), `noise` (noise
floor up to -90 dBm), `gap` (the probe went 10 s, a third of its link timeout, without a valid reply).
`probe status` adds the last minute, the totals, the last report, loss and relink. The /status JSON
gains `linkMin`, `linkTotal`, `probeRx` (null until a report) and `lastLoss` (null until a loss);
`link` (bool) stays. RAM only: the metrics are for live troubleshooting (an NVS write would hold
READY low and stall the radio task).

**Cost and risks.** A block costs 4.96 ms more TX every 10 s (about 1 % of the probe's active TX
charge). The probe sends one block per request it receives: with a lossy downlink the station's
repeated request gets through now and then and each one that does costs one block (one per poll
once the uplink delivers it); an unlinked AWAKE sends at most its first HELLO with it
(`rxqPeriodUs` is the knob). An ACK that asks is 1 byte longer (160 us). A closure that cuts a
block-carrying frame early leaves the station receiving that frame for its whole length (the CC1101
reads L bytes after the sync word): up to two TRIGGEREDs are lost and the third trips, about 11.3 ms
after the edge instead of at most 7.7 ms (co-simulation; about 11-12 ms with the CC1310's TX leads),
below the 20 ms late-trip limit. The window is about 2 ms of each block frame (from its sync word
until #2 would start after the frame's end): with one block every 10 s about one closure in 5000.
Above a fixed-latency budget of 9 ms that would be a late trip, a position error of feed x about
3 ms, so a station in fixed-latency mode never asks on its own (only `probe rxq`, once; the
co-simulation sweeps closures across an ACKWIN heartbeat and the ACK in that mode with the default
poll configuration: every trip at the budget). What remains there is a probe that a station asked
since its boot: its check-in and the first HELLO after its own sniff carry the block (each at most
once per event, and only while the link is already failing). `nRxNok` on the CC1310 with
`bUseCrc` 0 is not verified on the bench (it only moves windows between bad and other). A noise
sample may still catch the start of a frame that never produced a sync word.

## Remote parameters and directives

Protocol 4. Goal: tune the probe's behaviour from the station without reflashing or JTAG (the
probe is assembled; radio is its only access), and make it impossible to lose the probe by
doing so: the station must always get it back, and the probe must always fall back to a
known-good state on its own.

### Parameters

The probe keeps a station set in RAM only, never in flash: a reset or a battery change returns
to the compiled defaults, and the station pushes again. The CONFIG argument is one 20-byte block:
layout (1), gen (picked by the station, only part of the ID), then 9 values, u16 little-endian,
in their wire unit; 0xFFFF means "this probe's own compiled default". Its ID is the CRC-16 of the
20 bytes (0 mapped to 1, because 0 means "the defaults"); example: link_timeout 60 and
trigger_burst 3, the rest 0xFFFF (`01 00 3C 00 03 00` then 14 x `FF`) has the ID 0x47E5. The
probe checks the whole block against its own table and refuses it whole (RANGE with the first
bad field, FORMAT, UNSUPPORTED layout) instead of clamping, so it never runs an out-of-range
value and the ID it reports is always that of a block a station sent. A valid block is built in
a copy and taken in one assignment, so a half-applied set cannot exist; the active block again
changes nothing.

| # | Name | Unit | Field | Default | Range | 0 allowed |
|---|---|---|---|---|---|---|
| 0 | link_timeout | s | link_timeout_us | 30 | 5-300 | no |
| 1 | trigger_burst | frames | trigger_burst_frames | 5 | 2-5 | no |
| 2 | release_debounce | ms | release_debounce_us | 2 | 1-10 | no |
| 3 | release_repeats | frames | released_repeats | 3 | 1-5 | no |
| 4 | led_period | ms | led_period_us | 1000 | 200-10000 | no |
| 5 | led_closed_period | ms | led_period_closed_us | 200 | 100-2000 | no |
| 6 | battery_period | s | battery_period_us | 60 | 10-1800 | no |
| 7 | service_blink_period | ms | led_period_service_us | 200 | 100-2000 | yes (no service blink) |
| 8 | service_blink_time | s | service_blink_us | 120 | 10-1800 | yes (while the service flag is set) |

Why these ranges: link_timeout 5 s is 10 reply windows, 300 s caps the awake time after the
station disappears (about 0.07 mAh per loss), and on probation the deadline uses at most the
compiled 30 s. trigger_burst at most 5 because the 470 uF bulk capacitor (C4) is sized for 5 frames
back to back (more would brown out a worn cell during a touch), at least 2 because 2 cover the
documented no-loss worst case (first frame lost while the station transmits); fewer frames only
mean more late-trip errors, a safe failure. release_debounce up to 10 ms stays well below the
20 ms chatter limit; release_repeats up to 5 frames back to back, no more than the burst. The LED
periods are cosmetic plus LED current. All periods stay below the 2^31 us reach of the clock
comparisons. Defaults are shared: `LinkProtocol.h` holds each once (`LINK_PROBE_*` and the link
defaults) for the probe's `probe_default_config()` and the station's table.

Never configurable (compiled only): the heartbeat period (READY timeout, the quiet-100-ms
recalibration rule, the LED grid, the latency analysis); `ack_every_n` (station air occupancy,
the first-TRIGGERED loss analysis, a reply window at least every 500 ms, which is the recovery
channel); the reply windows (the station's reply deadline is compiled against them); sniff
period and window and the first-link timeout (the recovery path; a sleeping probe always runs the
defaults anyway); the slow trigger repeats (continuous TX the coin cell cannot carry); trial
confirmation and OTA retries (update and rollback safety); the PHY (frequency, rate, deviation,
preamble, sync word, TX power).

**Apply, probation, confirm, revert.** A CONFIG that passed every check is applied at once and
starts a 10 s probation (`LINK_CFG_PROBATION_US`) with the link timeout capped at the compiled
30 s. The first station reply 10 s or more after it confirms the set (reported at the next
regular window): the station still answers with it in force. A set that breaks the link does so
within the next reply windows (0.5 s each), so on probation the probe checks in after at most
30 s of silence, sniffs and reverts. Every sniff entry restores the compiled set (reason: link
lost on probation, link timeout after it, sleep for a SLEEP command), and so does DEFAULTS
(reason defaults) and any reset (reason none). A sleeping probe therefore always runs the
compiled sniff timing.

**Directives on the probe.**

| op | Busy unless | Checks | Effect | Result |
|---|---|---|---|---|
| CONFIG | idle | layout, length, every field | apply (above) | applied |
| DEFAULTS | idle | - | back to the compiled set | applied |
| RESET | not in OTA | - | reboot once the contact is open and the RELEASED / OTA_RESULT repeats are out (the existing reboot rule) | accepted |
| AWAKE | not in OTA, no reboot pending | length, at most 180 units | 0 ends it, else stay awake that long | applied |
| SIM | idle | length, the image has the simulator | the simulator's answer | applied / range / unsupported |
| DCDC | off: never; on: idle and the image's own conditions (busy reasons uptime, trial, vdds, mode, reboot, ota, gap, awake) | length, mode, lease, flags, the image has the remote controller (and allows keep_in_sniff when asked) | off: back to the LDO now (applied in every state); on: a request switched at the next quiet reply step (see "Station-commanded DC/DC") | applied (off) / accepted / busy / refused / range / format / unsupported |
| other | - | - | - | unsupported |

Idle: contact open (the release debounce included), no RELEASED or OTA_RESULT repeats, not in
OTA, no reboot pending, not a trial image. `contact_update()` runs before the frame in the same
step, so a closure makes the directive BUSY, and an edge during the reception aborts it (the
station resends). There is no duplicate filter: every op is idempotent or harmless when
repeated. A RESET with the contact open reboots at once, before it can report; the station takes
the HELLO with BOOT as the result.

**Stay-awake.** While an AWAKE runs, reaching the link deadline does not check in: the probe
drops LINKED and sends a HELLO with a reply window in every slot (AWAKE flag set), as after a
wake, so a restarted or re-paired station still pairs. At its end comes one check-in, then sniff
if it is unanswered. It also ends on AWAKE 0, SLEEP and any reset; at most 1800 s. On the CC1310
(`app/main.c`) it holds the debug window's power constraints (no standby, no idle: WFI only), so
a debugger can attach without the RST line; the sleeps stay chunked with a watchdog feed, so
the watchdog keeps counting.

**Simulator.** Rig images (`BOARD_CONTACT_SIM`): stop (contact released) lasts until resume,
select or a reset; select and resume start touches after the usual 3 s pause.

### Reachability

1. A sleeping probe always runs the compiled sniff timing (never remote, and the set reverts at
   every sniff entry): a WAKE reaches it within 60 s, unless the operator chose `probe sleep`.
2. An active probe opens a reply window at least every 500 ms, and in every slot while unlinked
   (about every 1 s during the boot HELLO phase). None of that is remote, so DEFAULTS, RESET and
   AWAKE reach it while the station hears it.
3. If the station cannot reach an active probe, the link times out within 300 s (30 s on
   probation, at most 1800 s under AWAKE); then one check-in, then sniff with the defaults:
   point 1.
4. Any reset gives the defaults and a HELLO: point 2.

The DC/DC (protocol 6) changes none of these points: the probe keeps its state in RAM only, every boot
starts on the LDO, the converter goes back to the LDO by itself at every link loss (5 s without a station
reply), before sniff (unless keep_in_sniff), at the lease end and on any trigger, and an off from the
station is applied in every state.

### Failure analysis

| # | Failure | Recovery without JTAG, or why it cannot happen |
|---|---|---|
| F1 | Bad value (typo, out of range) | The station refuses it with name, unit and range; the probe validates the whole block, changes nothing and answers RANGE with the field; the station marks REJECTED and targets the defaults. |
| F2 | Valid but unwanted set | `probe config default`: one 3.04 ms DEFAULTS frame. Any sniff or reset restores the defaults as well. |
| F3 | Set that breaks the link | Link timing is not configurable; still: probation link timeout at most 30 s, check-in, sniff, revert (LINK_LOST), WAKE, HELLO; the station that watched it marks FAILED(LINK) and stops. Outage at most 30 s + 60 s, no loop. |
| F4 | Set that crashes or resets the probe | Defaults after the reset. A HELLO with BOOT (not power-on) within 10 minutes of the set taking effect is a strike; 2 strikes give FAILED(RESTART). |
| F5 | Half-applied set | Impossible: the whole block is validated, then taken in one assignment; RAM only. |
| F6 | Bad station NVS blob | Magic, layout, reserved bytes and ranges are checked: defaults and a message. NVS writes are atomic per key. |
| F7 | Stuck awake, draining the battery | link_timeout at most 300 s; AWAKE at most 1800 s and ending on its own, also unlinked; first-link 3 s fixed; the boot HELLO phase compiled (at most 2000 s, a HELLO about every second, after a reset only, latched off; about 22 mAs per boot at 130 s, see "Power estimate"); a check-in is one frame; OTA bounded by its retry limit; the trial reset (its closure wait bounded at 60 s for deferred and never-confirm trials). Station pushes are bounded. |
| F8 | Stuck in sniff | Sniff timing is never remote; revert at every entry; WAKE within 60 s; `probe wake` ends `probe sleep`, `probe awake <s>` wakes the probe for that time. A stalled standby timer is caught by the ClockP guard (RTC channel 2). |
| F9 | Missed check-in (frame or answer lost) | Sniff as before; the station wakes it within 60 s; that HELLO is the next check-in; pending one-shots wait (dropped after 120 s). |
| F10 | Hung firmware (outside the protocol) | Busy hang: the watchdog (4 s), which counts in WFI and TI idle; stay-awake, debug and power mode 0/1 sleeps are chunked with feeds (modes 0 and 1 have no standby, so the watchdog catches every hang). Standby hang (mode 2): the ClockP guard. A new image: bootloader watchdog, 3 trials, 120 s trial reset (T + 120 s or E for deferred and never-confirm trials). After any reset: F4 / F22. |
| F11 | Failed or interrupted OTA | Unchanged A/B slots, CRC, trial and rollback. No directive during OTA (OTA and TRIAL flags, transfer and verdict states at the station; BUSY at the probe). The reboot gives the defaults; the push follows the verdict; the station's own update reboot is no strike. |
| F12 | Unconfirmed trial image | No directive to a TRIAL frame: the trial is confirmed by a plain ACK as before; trial confirmation is not remote (a deferred or never-confirm trial is a build option); a trial that cannot answer rolls back. A deferred trial keeps the station in OTA_VERIFY (READY low) for T s; `probe update off` ends that wait. A never-confirm trial ends with the station reporting the update failed (old version) after the rollback: the expected result. |
| F13 | Station restart | The probe keeps its RAM set (or sniffs and reverts if the restart outlasts its link timeout). The station reads the desired set from NVS, learns the probe's state with QUERY (about 1 s, READY held), seeds its ids. Match: nothing sent; mismatch: a push. A LINK_LOST it did not watch is ignored, so at most one more attempt per station boot. |
| F14 | Two stations paired to one probe | Each one hears the other's replies to the probe whenever it missed the probe frame itself (we never hear our own transmissions), and may see its set replaced: two such pieces of evidence within 10 minutes give CONFLICT (READY low, no pushes, a message to pair one station), also with equal desired sets, because the other station's replies can clear the probe's pending report before this one hears the tail, so its view could be stale. The co-simulation shows CONFLICT on both stations and a handful of pushes per station, all within the first minute. |
| F15 | Protocol mismatch | The matrix above: DIRECTIVE only after a tail, QUERY ignored by protocol 2/3 and never sent to protocol 1, older stations decode tolerantly and never send DIRECTIVE, another layout gets no CONFIG. |
| F16 | Lost directive | An eligible frame without the result proves the loss. One-shots are resent with the same id, at most 6 sends, then FAILED(no answer), and dropped after 120 s. A parameter push takes a new id per send (it is judged by the reported config ID) and counts against its 6-send budget per episode (a probe session: a boot or a wake, not every HELLO), then NO_ANSWER. |
| F17 | Lost result | The probe repeats the tail on every eligible frame until a reply follows one; the station never judges a frame it did not hear. |
| F18 | Duplicated directive | Idempotent ops; a duplicate CONFIG does not restart the probation; a duplicate RESET gives one reboot. |
| F19 | Stale result taken for a new directive after a station restart | Ids seeded from the probe's reported `dir_id` and never equal to it; op nibble and config ID checked. |
| F20 | Directive during a closure, release, OTA or reboot | Station gates; probe BUSY (`contact_update()` first); an edge aborts the reception (lost, resent). TRIGGERED is untouched. |
| F21 | Directive delivered hours late | One-shots are dropped 120 s after the command; parameters are state, not commands. |
| F22 | Battery pull or brown-out | RAM lost: defaults, HELLO (a power-on is no strike), one push. A touch in progress comes back with its age unknown (the existing late-trip error). |
| F23 | RESET lost, deferred or doubled | Resent up to 6 times; ACCEPTED while the contact is closed; READY low until the HELLO with BOOT. Never sent to a HELLO with BOOT, so its reboot is recognized even if the first HELLO after it is lost (never a second reboot). The 120 s expiry releases the hold only for a RESET that cannot be armed on the probe (never sent, or shown lost by an eligible frame); a sent or accepted one waits for the reboot or that proof, also through a long closure. A probe found to be protocol 1-3 makes it unsupported at once. |
| F24 | Probe keeps a set it will not drop | DEFAULTS refused 6 times gives DEFAULTS_FAILED: READY low, "probe reset or remove the battery"; retried at the next HELLO; any sniff reverts anyway. |
| F25 | CRC-16 ID clash | gen avoids the previous desired ID and the probe's ID; single-field changes cannot clash. |
| F26 | Noise passing the CRC as a DIRECTIVE | It needs our id, the type, layout 1 and in-range values; even then every value is safe. |
| F27 | Machine power cycle during the probation | The probe reverts with LINK_LOST, but the new station boot has no watch: it ignores it and pushes again. |
| F28 | SLEEP or `probe sleep` during the probation | Revert with reason SLEEP: no failure. |
| F29 | Debugger halts the CPU during a stay-awake | The link drops; after the resume the AWAKE end still bounds the time; the watchdog behaves as in the boot window (stall mode). |
| F30 | A DC/DC fault resets the probe (no inductor, a bad converter) | The boot comes back on the LDO (CCFG DC/DC off, the PWRCTL clear); the gate refuses for the reset source (VDD or VDDR loss) or the attempt left open in the journal and writes the failure record; the station marks FAILED (F1: a restart during its attempt, or F4: the probe's evidence) and pushes no more, across its own restarts (NVS), until `probe dcdc rearm`. |
| F31 | Link lost while on | The probe reverts after 5 s without a station reply (close link); a station that still hears it marks F3 (the close), one that lost READY marks F2 and sends off at the relink while its last block shows ON (a probe that stayed on reports nothing new, so its first reply is the off, also in fixed-latency mode). |
| F32 | Station restart while on | The probe reverts after 5 s (link). The restarted station finds its NVS record open: INTERRUPTED, judged by the probe's block at the relink (link or sniff: explained by the outage; a failure close: F3); auto pushes once more in that session. The record reaches NVS only while READY is low, so a start (or a mark) written last before a power loss with READY high since is not there: the restarted station then knows only what the probe reports (see "NVS"). |
| F33 | Station NVS lost, or a second station | The probe's evidence (a refusal for an open attempt, DC/DC bits, a failure record, a VDD / VDDR reset source) marks F4 at any station that hears it, once per probe boot. A second station that did not start an attempt says off (auto off) or adopts it (auto on); with two stations the parameter CONFLICT stops every push: no ping-pong. |
| F34 | A battery pull or power-on loses the probe's evidence | The journal and the record are SRAM: a cold boot allows again. The station's NVS mark still stops pushes; after a rearm the exposure is one more attempt, bounded by the same reverts and the same gate. |
| F35 | Off lost | Resent like every one-shot (same id, up to 6 sends, F16), and after that slot fails or expires a new off follows, for as long as the station's last block shows the probe ON or PENDING and it still says "no" (the mark, `probe dcdc off`, F5, the lease watchdog, an attempt it did not start): "no" holds until the probe shows it. The probe's own reverts (link 5 s, sniff, lease) do not depend on it, but on a link that still passes some replies only the lease bounds an attempt without that persistent off (auto attempts have none); the station's lease watchdog sends off 10 s after the lease. |
| F36 | Noise passing the CRC as a DCDC | It needs our id, the type, op 6 and valid arguments; even then the probe's gate and run-time conditions apply, and the reverts and the station's tracking end it. |

### What is acknowledged, and how

- DIRECTIVE: its result rides in the status tail of the probe's next eligible frames; the tail is
  proven delivered by any station reply to a frame that carried it.
- SLEEP: unacknowledged, as before (the probe's silence and the station's WAKE cycle cover it).
- OTA_OFFER: through OTA_REQ / OTA_RESULT, as before.
- WAKE: through the HELLO.
- LINK_R_QUERY: through the tail.
- DCDC: its result in the tail like every DIRECTIVE; whether the probe really switched, in the DC/DC
  block (ON with the attempt's id).

### Station-commanded DC/DC

Protocol 6, probe images built with `BOARD_DCDC_REMOTE=1` (version 18, see the probe README
"Station-commanded"). The probe never switches its DC/DC converter on by itself: it boots on the LDO,
reports READY in its DC/DC block once its own conditions hold, and switches only on the station's DCDC
on; it goes back to the LDO by itself on every revert. The station decides when, and says "no" (off)
whenever something looks wrong. Everything at the probe is RAM; the station keeps one small NVS record.

**The DCDC slot.** A one-shot slot like RESET, AWAKE and SIM (a new command replaces the old one). An on
goes out only to a probe whose last block says READY, not with CONFLICT, in sleep mode or with the
failure mark; a manual on waits up to 600 s for READY (then EXPIRED), once sent the usual 120 s and 6
sends apply. An off goes out in the next reply window. Results: ACCEPTED starts the attempt (STARTING),
RUNNING once a block shows ON with its id; a block that shows READY or WAIT instead, or no ON within 5 s,
is a lapse (sent again within the slot's budget); REFUSED rejects it; BUSY is retried.

**Failure marks.** Sticky, stored, shown as FAILED; they stop every push (an on not yet running is
cancelled, `probe dcdc on` is refused) until `probe dcdc rearm`:

| Mark | When |
|---|---|
| F1 reboot | The probe restarted (HELLO with BOOT) while our on was sent, accepted or running, and this station did not plan it (its RESET, an update). |
| F2 link | READY dropped during our attempt and this station did not cause it (its SLEEP, an update, its RESET); an off is the first reply after the relink while the last block shows ON (a probe that went off meanwhile reports that first). |
| F3 revert | Our attempt closed with link, vdds, rf, readback, unexpected, lost, stuck, or sniff without a SLEEP of ours. Lease, station, ota, flash, reboot, trial and sniff after our SLEEP are benign. The probe itself refuses for the rest of its boot after vdds, rf, readback, unexpected, lost and stuck (F4 evidence for any station); link and sniff it cannot tell from a station outage. |
| F4 probe | The block reports DC/DC failure evidence, also without an attempt of ours: refused for an attempt open at boot, DC/DC bits set at start, a failure record, a VDD or VDDR loss reset. Judged once per probe boot. Other refusals (a VDDS or clock loss reset, a lost journal) are reported once and not counted. |
| F5 quality | 30 or more uplink frames lost in a station minute during which our attempt was on; the station sends off. |

The lease watchdog sends off when an attempt with a lease is still ON 10 s after the lease. An
attempt ON or PENDING that this station session did not start (another station, a station restart)
is adopted when auto would start one now (auto on, no mark, no CONFLICT), else ended with an off.

**"No" holds.** Once the station says no (the failure mark, `probe dcdc off`, F5, the lease watchdog,
an attempt it does not adopt), an off goes out again before every reply while its last block shows the
probe ON or PENDING and no off is on its way, also after the last off slot failed (6 sends) or expired,
until a block shows the probe off (or the probe restarts, or the operator gives `probe dcdc on`). It is
judged on the last known block, not on a new tail: a probe that stays on reports nothing new (in
fixed-latency mode its heartbeats carry no tail), and the off is the reply to its next eligible frame.

**Auto** (`probe dcdc auto on`; off by default, stored): one on per probe session (a boot or a wake: a
HELLO after a restart or after the link had lapsed) when the probe's last block says READY, judged
before every reply (so also right after `probe dcdc auto on`, a rearm or the end of a backoff, with the
block unchanged); at most 3 slots that end without ON, 30 s apart; never with the mark, in sleep mode,
during an update, a RESET, a CONFLICT or a closure. A READY drop with a relink through heartbeats is no
new session. The record belongs to the paired probe: a newly paired probe starts with auto off and no
mark.

**NVS.** One 24-byte blob, namespace "probe-dcdc", key "last" (magic, probe id, the last attempt's id,
mode, lease, outcome and reason, the flags failed / auto / keep, the station boot number and uptime at
its start, its seconds on), and the station boot counter ("boots"). An attempt found open at a station
start becomes INTERRUPTED and is judged by the probe's block at the relink: a close explained by the
outage (link, sniff) or benign stays INTERRUPTED, a failure close is F3. An invalid blob gives auto off and
no mark, with a message. Operator commands write at once (outputs held low for the write, as for every
station NVS write); everything else is written while READY is low anyway, at most every 10 s (a mark
takes effect in RAM at once). A write while READY is high would open the probe loop for its duration,
a trip the machine did not cause, at any moment of a cycle, so attempt starts and marks set with READY
high wait in RAM: a station power loss before READY drops loses them. A mark comes back anyway when the
probe keeps evidence for its boot, judged as F4 at the relink: a reset while on (the gate refuses for
the open attempt or the reset source, so an F1 comes back this way), a failure record, and the vdds, rf,
readback, unexpected, lost and stuck closes (refused for the boot). An F3 mark for a link or sniff close
and an F5 mark have no such evidence and are lost then: auto may push once more in the next session,
bounded by the probe's reverts and gate like any attempt. After a restart an F5 count reads as "30 or
more" (the record keeps 4 bits of the reason).

**Commands.**

| Command | Effect |
|---|---|
| `probe dcdc` | The probe's side (remote image real or dry run, state, wait reason, attempt, seconds on, lease, keep_in_sniff, last close; the refusal), the station's (auto, the failure mark, the last attempt and its outcome), the usage. |
| `probe dcdc on [1-2000 s]` | One attempt, sent once the probe reports READY (at most 600 s from now); auto unchanged. Refused with the mark (rearm first) and for a probe without the controller. |
| `probe dcdc off` | "No": auto off, and an off to the probe if it may be on (block unknown, ON or PENDING, or an attempt of ours), again until it shows the probe off. |
| `probe dcdc rearm` | Clears the failure mark; on again only by `probe dcdc on` or auto. |
| `probe dcdc auto on\|off` | Auto. |

**Status.** `probe status` adds `DC/DC probe=<state>[/<wait>] id=<n> on_s=<s> lease=yes|none close=<reason>
refused=<reason> | auto=0|1 failed=0|1 slot=<state> last=<id>/<outcome>`; the status JSON an object
`"dcdc"`: `support` ("remote", "none", null), `dry`, `state`, `wait`, `left`, `attempt`, `onS`, `keep`,
`lease`, `close`, `refused`, `src`, `openAtBoot`, `auto`, `failed`, `fail` ("reboot", "link", "revert
<close>", "probe <refusal>", "quality" or null) and `last` (`id`, `mode`, `lease`, `outcome`, `reason`,
`boot`, `startS`, `onS`, or null). Slot changes, marks, auto pushes, adoptions and closes print an event
line.

**READY.** The DC/DC does not change READY and has no setup hold: the DCDC frame stays within the
3-byte ACK's trip bound (see the DIRECTIVE table), the switch runs in the probe's sleep step (no
trip-path event), and after a failure the probe is back on the tested LDO state. READY dips only for
the NVS write of an operator command, like every station NVS write.

## OTA

### Flash layout and images

See `ProbeImageFormat.h`.

- **Layout.** An 8 KiB bootloader, two 56 KiB slots (A at 0x2000, B at 0x10000), a reserved
  NV sector, and the last sector with CCFG, which belongs to the bootloader.
- **Image header.** Each image has a 256-byte header at the slot base, and its vector table
  at base + 0x100.
- **Two links.** The application is linked twice, once per slot. `tools/mkimage.py`
  produces:
  - `probe_bundle.bin` for the station: header, image A, image B;
  - `probe_factory.hex` for JTAG: bootloader + CCFG + image A, with seq = 1 and confirmed
    preset.

### Transfer

1. The station has a bundle and the update is armed (`probe update` or the service page). It
   receives a frame with ACKWIN from a probe whose version differs from the bundle's (or is
   unknown). It then answers with OTA_OFFER for the probe's inactive slot, taken from the
   SLOT_B flag. `image_size` is header + body as written to the slot; OTA_REQ offsets count
   from the slot base, header included.
2. The probe accepts the offer only if:
   - the contact is open;
   - the slot is its inactive slot;
   - the size fits;
   - the version differs from the running one.

   Otherwise it answers OTA_RESULT with the reason. A probe still running an unconfirmed
   trial image answers BUSY, so its only fallback image is never overwritten.
3. The probe pulls the image: OTA_REQ(offset), then a 6 ms window, in which the station
   answers OTA_DATA(offset, up to 48 bytes) from the matching image. Each 4 KiB sector is
   erased when the first byte for it arrives. An unanswered request is repeated; after 20
   in a row the transfer fails with TIMEOUT. One round takes about 16 ms, so 32 KiB takes
   about 11 s. From the first OTA_DATA until the verdict (step 4 and
   [Boot selection](#boot-selection)) READY is low and the station shows PROBE_UPDATE,
   except around a contact closure (step 5).
4. When the last byte has arrived, the probe checks the header for that slot and the body
   CRC against the header and the offer. If both match, it writes `seq` = running seq + 1
   and `pending`, sends OTA_RESULT OK 3 times, and resets. Every OTA_RESULT (failures
   too) is sent 3 times back to back and carries the offered version. The bootloader then
   starts the new image as a trial, with the watchdog running, and the image confirms
   itself on the first station reply (not a WAKE).
5. A contact closure during OTA aborts the transfer at once and is handled as TRIGGERED;
   the station leaves the transfer, READY returns with the trip, and the update is offered
   again after the release. A closure after the last byte (while the probe checks the image
   or sends its results) is reported the same way, but the transfer is not repeated: the
probe sends its 3 results again after the RELEASED repeats (with CONTACT at the first
CONTACT heartbeat slot, 100 ms after the edge, if the contact is still closed then), and after
OK it resets only once they and the release are out. READY is low
   again from the first OK the station hears until the verdict. OTA_ABORT ends the transfer
   without a result; SLEEP in an OTA window goes straight to sniff.

### Boot selection

`pimg_select_boot` in `ProbeImageFormat.h` is used by the bootloader and by the tests.

1. A valid, non-rejected, pending and unconfirmed image with fewer than 3 trials is booted
   as a trial. The bootloader first clears one trial bit. If its trials are used up, it is
   marked rejected instead.
2. Otherwise the confirmed image with the highest seq boots.
3. Otherwise any valid image boots. With no valid image, the bootloader blinks SOS three
   times on the LED, then shuts the chip down (about 0.2 µA); only a reset or a power
   cycle restarts it. Reprogram it over JTAG.

Recovery from a bad image takes at most three trials, about 6 minutes, after which the
previous image runs again (3 x (T + 120) s for a deferred trial, 3 x E s for a never-confirm
one, plus at most 60 s per trial when a closure holds the reset). A trial image must hear a station reply to confirm, so this also
covers an image whose transmitter does not work (the station never hears it, although the
image still hears the station's WAKEs), one whose receiver does not work, and one that
hangs before its first station reply (the watchdog resets it, one trial per hang). The
first reply confirms the image, so a fault that shows only later (a hang after it, or a
feature that does not work) is not rolled back: install a fixed image with another update
while the image still links, or over JTAG.

The station judges the update from SLOT_B and TRIAL in the probe's frames, because the
version is only in HELLO. The new image runs from the slot that was written. Frames from that
slot without TRIAL mean success. Frames from the old slot mean failure once the probe is
known to have restarted: a HELLO with the old version, or the first frame after READY
dropped. Before that, the old image may still be running because a closure delayed its
reset. The first frame heard from a restarted probe may be a TRIGGERED or RELEASED instead
of its HELLO, so the slot decides, not the version. A HELLO with the new version while the
transfer is still open means the transfer finished and all three OK results were lost: it
is judged like an OK. A failed update is not offered again until it is re-armed.

## Validation status

The host tests (`scripts/test.py`) cover the following:

- frame encoding and decoding;
- the probe state machine with simulated radio and time;
- the probe platform code (`app/main.c`, the bootloader) against a model of the CC13x0 SDK:
  watchdog, shutdown sequence, contact edge times, arming with a closed contact, battery
  reading under load;
- the station link logic, the CC1101 register table and SPI helpers, and the station's
  radio task against a CC1101 register model;
- image and bundle tools, and boot selection;
- a co-simulation of both: the real `probe_core.c` and `StationLink.h` over a simulated
  half-duplex channel (`tests/link_sim_wasm.cpp`). It models air time, turnarounds, RX
  windows, collisions, random loss, drifting 32-bit clocks, the bootloader, and the
  station platform's reply deadline, recalibration and RX restart on link loss. The
  scenarios cover waking, pairing, READY under loss, trip and release latency, closures
  aimed at the station's recalibration, a contact already closed when the input is armed,
  SLEEP, power loss on either side, OTA under loss with a closure mid-transfer, closures
  swept across an OTA_DATA reply, a corrupted image, rollback of images with a broken
  receiver, radio or transmitter, the reply window and deadline, a foreign probe on
  the channel, and service mode end to end: the station's `loop()` and service policy, the
  60 s gesture (59.9 s does nothing), the reply flag, the probe's LED pattern, trips and
  READY unchanged (also closures swept across the 3-byte ACK), the idle timeout, a probe
  update from the page in service mode, and a protocol 1 probe (never a 3-byte ACK, stays
  linked). The probe's LF clock runs at 0 and 12 ppm in most scenarios and at ±500 and
  ±2000 ppm (calibrated RC oscillator, stress case) in a dedicated one.
- protocol 4 (remote parameters, check-in, directives): the shared table, codecs and the pinned
  config ID; the probe core (tail rules, check-in before every sniff it starts, report delivery,
  apply / refuse / busy / probation / confirm / revert, every field at its limits, the first
  TRIGGERED unchanged with any set, AWAKE, RESET, SIM, duplicates); the station (parser, NVS
  blob, gen against CRC clashes, push, gating and priority, budgets and marks, restart strikes,
  conflict (also from another station's frames), READY and PROBE_SETUP, QUERY, one-shot slots,
  RESET never to a HELLO with BOOT and never expiring while it may be armed, the 8-bit seq wrap,
  stay-awake under `probe sleep`, a HELLO without BOOT compared like a heartbeat, id seeding; the
  operator text of `ProbeParamText.h`: the documented table, the command replies and event lines
  word for word, valid `/status` JSON in every state); the co-simulation (one
  packet, defaults in one packet, one push per wake and its cost, a set that breaks the link, a
  set that resets the probe, a battery pull, a station restart, two stations hearing each other,
  10 % / 30 % loss and the push budget per episode, the check-in rescue, stay-awake with the
  station gone and with a dead downlink (a closure missed in full still trips), RESET during a
  closure, closures swept across the CONFIG and SIM replies, an update with a desired set,
  protocol 1 / 3 probes, a protocol 4 probe with an older station); the platform (`app/main.c` on the host model: the
  stay-awake holds both power constraints past the debug window and releases them once, also in
  the field build and without a debug window; the SIM directive drives the contact simulator).
- version 12 (power modes, trial variants, boot HELLO phase): the probe core (deferred and
  never-confirm trials, the 60 s closure bound, the bootloader's trial cap, the boot HELLO phase
  with its jitter, linking, closures, latching and a trial expiry inside it, across the clock
  wrap); the platform on the host model (golden digests that prove power mode 2 with the default
  trial and no HELLO phase is version 11 exactly; modes 0 and 1 with the watchdog fed in 1 s
  chunks; the uncapped window; the trial lines, resets and journal causes; the trial cap end to
  end through the bootloader; the HELLO phase of the default build and of the bench option sets:
  power modes 0 and 1, 120 s); the co-simulation (an update with a deferred image and `probe update
  off`, rollbacks of deferred and never-confirm images with the station gone or linked and with a
  stuck contact, the rollbacks of broken and never-confirm images also with the boot HELLO phase
  in every trial, a station powered up during and after the HELLO phase).
- version 16 / protocol 5 (link metrics): the RX quality block codec, the locator (every bit of
  frames L 8..60 found exactly, the length byte, the CRC field; 2-bit errors never, 3-bit errors
  rarely and always as a valid single-bit explanation); the probe core (window classification, RSSI,
  gaps, losses, sniff windows, the block only after LINK_R_RXQ and never on trip, OTA or CONTACT
  frames, delivery, QUERY + RXQ + SERVICE); the platform on the host model (the receiver counts in the
  events, the 17 stats lines and their widths, the link lines, the dump locator, the sniff RSSI fix,
  the block in the field build, the version 11 digests unchanged); the station (LQI, sequence losses
  and jumps, gaps, verdicts, the poll rules, the report decomposition and its baselines, loss causes,
  relink records, every `LinkStatsText.h` line word for word, the JSON in every state); the radio task
  (window counts, bad-frame capture, the noise floor, the reply path's SPI accesses unchanged); the
  co-simulation (a clean channel, the version 14 fault as `P_DOWN_BAD` at 89 % and 100 %, muted
  replies, missed probe frames against the channel's ground truth, protocol 1 / 3 / 4 probes and a
  protocol 4 station never polled, the trip path with the poll on). Scenarios of earlier versions that
  aim closures at frame boundaries computed for plain heartbeats, or check exact ACK lengths, run with
  a protocol 4 station (`ST_RXQ_S` 0).
- version 18 / protocol 6 (station-commanded DC/DC): the block codec (found from the end, after the RX
  quality block, never taken for one by the protocol 5 rule, malformed lengths ignored); the probe core
  (the DCDC directive through the platform hook, its busy reasons, the block on every tailed frame,
  the report rule); the platform on the host model (`app/main.c` remote builds, dry and real: the gate's
  refusals, every busy reason, the REQ switch at the quiet reply step and its lapse, the off in every
  state, re-arm after a benign close, refusal for the boot after a failure close, the journal bit and
  close reason 14, the log lines and stats, the version 11 digests unchanged); the station (the slot,
  attempt tracking, F1-F5, the lease watchdog, auto and its budget, reconcile, the NVS record across a
  restart, the commands and texts word for word, the JSON, a protocol 5 station); the co-simulation
  (auto, a converter fault that resets the probe, a station restart while on, sleep and wake, a lossy
  downlink, two stations without ping-pong, older peers, closures swept across the DCDC reply).

READY drops after 350 ms without a valid frame, which is 3 lost heartbeats in a row. At 10 %
random frame loss the co-simulation shows such a dropout about once per 100 s. The real
loss rate in the machine must be measured.

These still need checking on hardware:

- E70 bring-up: reading Ebyte's factory flash and CCFG before the first erase (debug lock,
  chip erase allowed), the RF front-end mode and bias, whether the module has the DC/DC
  inductor, the parked pins (DIO6/DIO7 LNA_EN/PA_EN left alone);
- RF settings (`smartrf_settings.c` values marked VERIFY) and range;
- RCOSC_LF: standby current, calibration time at each radio start, real timing error;
- current consumption, including the TX current with the LDO and the battery voltage under
  load, and the LED current of the service blink;
- CC1310 flash programming from the application;
- the bootloader hand-off, the watchdog and the shutdown without an image;
- latency, the station's real reply turnaround and recalibration time;
- service mode: the CC1310 receiving the 3-byte ACK from the CC1101, the LED pattern's
  visibility, the 60 s gesture at the machine, and Wi-Fi running on the ESP32 while the
  radio task serves the probe (coexistence: CPU load, flash and NVS access during the Wi-Fi
  start, `WebServer::begin()` after `stop()`);
- protocol 4: the CC1310 receiving the 31-byte CONFIG frame whose sync arrives inside the 3 ms
  window (the frame ends about 7.7 ms after the window starts); the CC1101 loading and starting
  that reply by `replyBy` (`late_replies` stays 0); `ClockP_stop` / `ClockP_start` with
  interrupts masked in the simulator's SIM handler; the WFI current during a stay-awake; a
  closure across a CONFIG reply on the real radios staying below 20 ms; the station sketch and
  the service page compiled with arduino-cli.
- protocol 5: the CC1101 receiving the 53-byte block frames (FIFO, sync hold); what `nRxNok` counts
  on the CC1310 with `bUseCrc` 0; the station's noise floor readings against a known channel; the
  RSSI settle of the CC1310 sniff window (2 readings); the version 14 fault reproduced (a station
  offset, `FSCTRL0`) showing as `down_lost` with `warn=downlink` and `fix=1.x` on both sides.
- protocol 6: the CC1101 receiving the L 58 frames with both blocks (61 bytes in the FIFO); the remote DC/DC on the bench
  (dry run, then real, the plan's steps D7a-D7e), the station sketch compiled with arduino-cli.

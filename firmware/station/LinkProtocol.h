// Radio link between the CC1310 probe board and the ESP32 + CC1101 station.
// Canonical copy: firmware/station/LinkProtocol.h. The CC1310 firmware includes this
// file from here (its Makefile adds -I ../station); do not fork it.
//
// Plain C99 / C++11, header only, no allocation, no platform includes. Every multi-byte
// field is little-endian except the CRC, which is sent MSB first. The full design is in
// docs/probe-link.md.
//
// Frame buffer convention (both radios use it unchanged):
//   f[0]          length byte L = number of bytes that follow it (header + body + CRC)
//   f[1]          type
//   f[2..5]       probe id (u32 LE): the probe's own id in probe->station frames, the
//                 target probe id in station->probe frames (WAKE may use LINK_BROADCAST_ID)
//   f[6]          sequence number of the sender (u8, increments per transmitted frame)
//   f[7..L-2]     body (type specific: a minimum size per type, see link_body_len(); OTA_DATA
//                 and DIRECTIVE carry variable data, HELLO / HEARTBEAT an optional status tail)
//   f[L-1..L]     CRC-16/CCITT-FALSE over f[0..L-2], high byte first
// The radios run with hardware CRC, whitening and address filtering disabled. The
// CC1101 variable-length mode and the CC1310 bVarLen mode both send f[0] as the
// length byte, so the bytes on air are identical.
//
// Compatibility (protocol 2 and later). A station must keep talking to, and updating, probe
// images older than itself, and a probe image must keep working with a newer station:
//   - Fields are only ever appended to a body, and new flag bits only take unused bits.
//     link_body_len() is the minimum body length of a type; link_decode() accepts longer
//     bodies and ignores the extra bytes, and receivers ignore flag bits they do not know.
//   - Protocol 1 probes decoded every body at its exact length and never set flag bit 0x80.
//     Probes of protocol 2 and later set LINK_F_RFLAGS in every frame, and a station sends
//     an extended frame only in reply to a frame that carries it (today: the ACK with reply
//     flags, see LINK_BODY_ACK_RFLAGS). This needs no HELLO, so it also holds for a probe
//     that stayed linked across a station restart.
//   - An unpaired station pairs with any protocol >= LINK_PROTO_MIN_VERSION, also a newer
//     one: newer probes still accept the frames of older stations, and older stations
//     decode their frames by the rules above.
//   - Protocol 4 probes append the 8-byte status tail (link_tail_t) to HELLO and to some
//     HEARTBEATs; older stations ignore it. A station sends DIRECTIVE and the LINK_R_QUERY
//     flag only to a probe that has sent a tail: an older probe would drop the unknown frame
//     type, and a dropped reply leaves its link unrefreshed.
//   - Protocol 5 probes set LINK_P_RXQ in every status tail and, after an ACK with LINK_R_RXQ,
//     append the RX quality block (link_rxq_t) after the tail of the next HELLO or tailed
//     HEARTBEAT, once per request. A station sets LINK_R_RXQ only for a probe whose tail
//     carries LINK_P_RXQ; older stations never ask and ignore a longer body.
//   - Protocol 6 probes with the remote DC/DC controller set LINK_P_DCDC in every status tail and
//     end every frame that carries the tail with the DC/DC block (link_dcdc_t), after the RX
//     quality block when that rides along. The block is found from the end (its last byte is its
//     length) and is always shorter than the RX quality block, so a protocol 5 station never takes
//     it for one and decodes an RX quality block at its fixed offset as before. A station sends the
//     DCDC directive only to a probe whose tail carries LINK_P_DCDC.
// HELLO carries the probe's protocol (LINK_PROTO_VERSION of its image).
#ifndef LINK_PROTOCOL_H
#define LINK_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Physical layer (both radios must match) ------------------------------------ */
#define LINK_PROTO_VERSION        6u  /* 2: tolerant decoding, ACK reply flags; 3: age_us in RELEASED,
                                         5-frame TRIGGERED burst, age_us 0xFFFF for a closure found at arming;
                                         4: status tail on HELLO/HEARTBEAT, DIRECTIVE frame, LINK_R_QUERY,
                                         check-in before sniff;
                                         5: RX quality block on request (LINK_R_RXQ, LINK_P_RXQ);
                                         6: DCDC directive, DC/DC block (LINK_P_DCDC), result REFUSED */
#define LINK_PROTO_MIN_VERSION    1u  /* oldest probe protocol a station pairs with and serves */
#ifndef LINK_FREQ_HZ
#define LINK_FREQ_HZ              433920000u  /* centre frequency */
#endif
#define LINK_BITRATE_BPS          50000u      /* 2-GFSK, BT 0.5 */
#define LINK_DEVIATION_HZ         25000u
#define LINK_PREAMBLE_BYTES       4u          /* 0xAA... */
#define LINK_SYNC_WORD            0xD391D391u /* CC1101: SYNC1/0 = D3/91, 30/32 sync mode */
#define LINK_SYNC_BYTES           4u
#define LINK_MAX_LEN              60u         /* max length byte; fits the 64-byte CC1101 FIFO */
#define LINK_FRAME_MAX            (1u + LINK_MAX_LEN)
#define LINK_HEADER_LEN           6u          /* type + id + seq (bytes after the length byte) */
#define LINK_CRC_LEN              2u
#define LINK_BROADCAST_ID         0xFFFFFFFFu
#define LINK_US_PER_BYTE          (8u * 1000000u / LINK_BITRATE_BPS) /* 160 us */

/* Air time of a frame with length byte L: preamble + sync + length byte + L bytes. */
static inline uint32_t link_airtime_us(uint8_t len_byte) {
  return (uint32_t)(LINK_PREAMBLE_BYTES + LINK_SYNC_BYTES + 1u + len_byte) * LINK_US_PER_BYTE;
}

/* ---- Frame types ------------------------------------------------------------------ */
enum {
  /* probe -> station */
  LINK_T_HELLO      = 0x01, /* answer to WAKE */
  LINK_T_HEARTBEAT  = 0x02, /* periodic status, 10 Hz while active */
  LINK_T_TRIGGERED  = 0x03, /* contact closed; LINK_TRIGGER_BURST_FRAMES back to back */
  LINK_T_RELEASED   = 0x04, /* contact opened (debounced); sent LINK_RELEASED_REPEATS times */
  LINK_T_OTA_REQ    = 0x05, /* request image bytes at offset */
  LINK_T_OTA_RESULT = 0x06, /* end of a transfer */
  /* station -> probe */
  LINK_T_WAKE       = 0x81, /* repeated until the probe answers */
  LINK_T_ACK        = 0x82, /* reply in the probe's receive window */
  LINK_T_SLEEP      = 0x83, /* go back to sniff mode */
  LINK_T_OTA_OFFER  = 0x84, /* an image for the probe's inactive slot */
  LINK_T_OTA_DATA   = 0x85, /* image bytes */
  LINK_T_OTA_ABORT  = 0x86,
  LINK_T_DIRECTIVE  = 0x87  /* protocol 4: parameters and one-shot commands, only in a reply window */
};

/* Body sizes (bytes between seq and CRC): the minimum a receiver accepts (longer bodies are
   accepted, see Compatibility); HELLO and HEARTBEAT may carry the status tail as well.
   OTA_DATA carries 4..LINK_OTA_DATA_BODY_MAX. */
#define LINK_BODY_HELLO       11u
#define LINK_BODY_HEARTBEAT    5u
#define LINK_BODY_TRIGGERED    5u
#define LINK_BODY_RELEASED     5u  /* flags, trig_count, closed_ms, repeat: protocol 1 and 2, also the minimum */
#define LINK_BODY_RELEASED_AGE 7u  /* + age_us (protocol 3): what the station needs to time a missed closure */
#define LINK_BODY_OTA_REQ      9u
#define LINK_BODY_OTA_RESULT   6u
#define LINK_BODY_WAKE         1u
#define LINK_BODY_ACK          2u  /* rssi, ack_seq: protocol 1, also the minimum */
#define LINK_BODY_ACK_RFLAGS   3u  /* + rflags (protocol 2): sent only when rflags != 0 */
#define LINK_BODY_SLEEP        1u
#define LINK_BODY_OTA_OFFER   13u
#define LINK_OTA_CHUNK        48u
#define LINK_BODY_OTA_DATA_MAX (3u + LINK_OTA_CHUNK)
#define LINK_BODY_OTA_ABORT    1u
#define LINK_BODY_DIRECTIVE    2u  /* dir_id, op: the minimum; the op's arguments follow */
#define LINK_TAIL_LEN          8u  /* status tail (protocol 4), appended to the minimum body */
#define LINK_BODY_HELLO_TAIL      (LINK_BODY_HELLO + LINK_TAIL_LEN)      /* 19 */
#define LINK_BODY_HEARTBEAT_TAIL  (LINK_BODY_HEARTBEAT + LINK_TAIL_LEN)  /* 13 */
/* RX quality block (protocol 5), appended after the status tail on request (link_rxq_t). */
#define LINK_RXQ_LAYOUT        1u
#define LINK_RXQ_LEN          23u
#define LINK_RXQ_GAP_UNIT_US  10000u
#define LINK_BODY_HELLO_RXQ       (LINK_BODY_HELLO_TAIL + LINK_RXQ_LEN)      /* 42: L 50, 9.44 ms on air */
#define LINK_BODY_HEARTBEAT_RXQ   (LINK_BODY_HEARTBEAT_TAIL + LINK_RXQ_LEN)  /* 36: L 44, 8.48 ms on air */
typedef char link_rxq_fits_check[LINK_HEADER_LEN + LINK_BODY_HELLO_RXQ + LINK_CRC_LEN <= LINK_MAX_LEN ? 1 : -1];

/* Probe status flags (first body byte of every probe frame). */
#define LINK_F_CONTACT  0x01u /* contact currently counts as triggered */
#define LINK_F_TRIAL    0x02u /* running image not yet confirmed */
#define LINK_F_SLOT_B   0x04u /* running image is in slot B (else slot A) */
#define LINK_F_LOWBAT   0x08u /* battery below LINK_LOWBAT_MV */
#define LINK_F_ACKWIN   0x10u /* probe listens for a reply right after this frame */
#define LINK_F_LINKED   0x20u /* probe heard the station within its link timeout */
#define LINK_F_OTA      0x40u /* probe is in OTA mode */
#define LINK_F_RFLAGS   0x80u /* protocol 2 and later: the probe accepts longer bodies (the
                                 ACK with reply flags); set in every frame */

/* WAKE flags. */
#define LINK_W_BROADCAST 0x01u /* addressed to LINK_BROADCAST_ID (pairing) */

/* ACK reply flags (third ACK body byte, protocol 2). A station sends the 3-byte body only
   while a flag is set and the frame it answers carries LINK_F_RFLAGS, so every other ACK
   keeps the 2-byte body and its air time (3.04 ms; 3.20 ms with flags). A 2-byte ACK means
   "no flags". The probe takes the flags from each ACK it accepts. */
#define LINK_R_SERVICE   0x01u /* the station's Wi-Fi service mode is on (probe: fast blink) */
#define LINK_R_QUERY     0x02u /* protocol 4: "send your status tail" (a station that restarted and does
                                  not know the probe's parameters; older probes ignore the bit) */
#define LINK_R_RXQ       0x04u /* protocol 5: "send your RX quality block" (sent only to a probe whose
                                  tail carries LINK_P_RXQ; older probes ignore the bit) */

/* ---- Status tail and directives (protocol 4) ----------------------------------------------
   Status tail, 8 bytes appended to a HELLO (always) or to a HEARTBEAT with ACKWIN and without
   CONTACT that carries a check-in or a pending report:
     t0 layout   LINK_CFG_LAYOUT the image accepts (0 = no remote parameters)
     t1-t2       cfg_id u16 LE: ID of the station set in force, 0 = the compiled defaults run
     t3          cfg_state: bits 0-1 source (LINK_SRC_*), bits 2-4 last revert reason (LINK_RV_*)
     t4          pflags (LINK_P_*)
     t5          dir_id of the last directive handled since boot (0 = none)
     t6          dir_res = (op & 0x0F) << 4 | result (LINK_DR_*)
     t7          dir_det: RANGE the field index (0 for AWAKE/SIM, the argument byte for DCDC), UNSUPPORTED
                 LINK_DU_*, DCDC BUSY LINK_DCW_*, REFUSED LINK_DCR_*, else 0
   A pending report is repeated in every such frame until a station reply follows a frame that
   carried it: the station replies only to frames it decoded, so no acknowledgement frame is
   needed. DIRECTIVE body: dir_id (1..255; 0 = ignore, the frame still counts as a reply), op,
   the op's arguments (longer arguments are accepted, shorter ones give FORMAT). */
enum { LINK_D_CONFIG = 1, LINK_D_DEFAULTS = 2, LINK_D_RESET = 3, LINK_D_AWAKE = 4, LINK_D_SIM = 5, LINK_D_DCDC = 6 };
enum {
  LINK_DR_NONE = 0, LINK_DR_APPLIED = 1,
  LINK_DR_ACCEPTED = 2,     /* RESET scheduled: waits for the contact to open and the repeats; DCDC on taken */
  LINK_DR_BUSY = 3,         /* precondition not met (contact, repeats, OTA, reboot, trial); nothing changed */
  LINK_DR_RANGE = 4,        /* a value outside its range or an unknown scenario; nothing changed */
  LINK_DR_FORMAT = 5,       /* arguments too short; nothing changed */
  LINK_DR_UNSUPPORTED = 6,  /* dir_det: LINK_DU_* */
  LINK_DR_REFUSED = 7       /* protocol 6, DCDC only: refused for the rest of the probe's boot; dir_det = LINK_DCR_* */
};
enum { LINK_DU_OP = 0, LINK_DU_LAYOUT = 1, LINK_DU_BUILD = 2 };
enum { LINK_SRC_DEFAULTS = 0, LINK_SRC_PROBATION = 1, LINK_SRC_CONFIRMED = 2 };
enum { LINK_RV_NONE = 0, LINK_RV_LINK_LOST = 1, LINK_RV_LINK_TIMEOUT = 2, LINK_RV_SLEEP = 3, LINK_RV_DEFAULTS = 4 };
#define LINK_P_CHECKIN   0x01u /* last frame before a probe-initiated sniff ("anything for me?") */
#define LINK_P_BOOT      0x02u /* no station reply since reset */
#define LINK_P_AWAKE     0x04u /* an AWAKE directive runs */
#define LINK_P_SIM       0x08u /* this image has the contact simulator */
#define LINK_P_RXQ       0x10u /* protocol 5: this image sends the RX quality block on request */
#define LINK_P_DCDC      0x20u /* protocol 6: this image has the remote DC/DC controller: it takes DCDC on/off, and
                                  every frame that carries the status tail ends with the DC/DC block */
#define LINK_SIM_RESUME  0xFEu /* SIM argument: resume the scenario cycle; 0..253 select one */
#define LINK_SIM_STOP    0xFFu /* SIM argument: stop, contact released */
/* Config block (CONFIG argument, and the station's NVS content): layout, gen, then LINK_CFG_N
   u16 LE wire values in table order (link_cfg_field); LINK_CFG_DEFAULT = this probe's own
   compiled default. A new layout number for every change of field set, order or unit (never
   reused); a default or range change needs none (the probe validates against its own table). */
#define LINK_CFG_LAYOUT        1u
#define LINK_CFG_N             9u
#define LINK_CFG_BLOCK_LEN     (2u + 2u * LINK_CFG_N)  /* 20 */
#define LINK_CFG_DEFAULT       0xFFFFu
#define LINK_CFG_PROBATION_US  10000000u  /* a set is proven when the station still answers 10 s after it took effect */
#define LINK_AWAKE_UNIT_S      10u        /* AWAKE argument unit */
#define LINK_AWAKE_MAX_UNITS   180u       /* 1800 s, below the 2^31 us reach of a clock difference */

/* ---- DC/DC on the probe, station-commanded (protocol 6) --------------------------------------
   DCDC directive arguments: a0 mode (LINK_DCDC_MODE_*; 2 = recharge on the DC/DC is reserved and
   always RANGE), a1-a2 lease_s u16 LE (0 = until the next revert, at most LINK_DCDC_LEASE_MAX_S;
   ignored for off), a3 flags (LINK_DCDC_F_KEEP; any other bit RANGE; ignored for off). Off needs
   1 byte, on 4 (else FORMAT); longer arguments are accepted. Off is applied in every state; on is
   ACCEPTED (the probe switches at its next quiet reply step), BUSY (dir_det LINK_DCW_*), REFUSED
   (LINK_DCR_*: for the rest of the probe's boot) or UNSUPPORTED (LINK_DU_BUILD: no controller, or
   the keep flag in a build that does not allow it). RANGE dir_det: the argument byte (0, 1, 3).
   DC/DC block, LINK_DCDC_BLOCK_LEN bytes, the last bytes of every frame with the status tail of an
   image with LINK_P_DCDC (after the RX quality block when that rides along), found from the end:
     d0      bits 0-2 state (LINK_DCS_*), bit 3 a dry-run image, bits 4-7 wait reason (LINK_DCW_*,
             state WAIT only)
     d1      bits 0-3 close reason of this boot's last attempt (LINK_DCO_*, 0 = none yet), bits 4-7
             refusal reason (LINK_DCR_*, state REFUSED only)
     d2      attempt: dir_id of the DCDC directive of the running attempt, else of this boot's last one
     d3      bits 0-3 flags (LINK_DCB_*), bits 4-7 the refusal's reset source (LINK_DCR_SRC)
     d4-d5   on_s u16 LE: seconds on of the running attempt, else of this boot's last one (saturating)
     d6      left: seconds until the probe's earliest switch-on time, saturating at 255 (0 = reached)
     d7      block length (8 in protocol 6)
   Later versions only append fields before the length byte and raise it, always below
   LINK_RXQ_LEN. */
#define LINK_DCDC_ARGS        4u
#define LINK_DCDC_LEASE_MAX_S 2000u   /* below the 2^31 us reach of the station's clock differences */
enum { LINK_DCDC_MODE_LDO = 0, LINK_DCDC_MODE_ACTIVE = 1 };
#define LINK_DCDC_F_KEEP      0x01u   /* stay on through sniff; other flag bits: RANGE */
#define LINK_DCDC_BLOCK_LEN   8u
typedef char link_dcdc_len_check[LINK_DCDC_BLOCK_LEN < LINK_RXQ_LEN ? 1 : -1];
typedef char link_dcdc_fits_check[LINK_HEADER_LEN + LINK_BODY_HELLO_RXQ + LINK_DCDC_BLOCK_LEN + LINK_CRC_LEN <= LINK_MAX_LEN ? 1 : -1];
/* Block state: REFUSED = LDO until a power-on or a reflash; WAIT = armed, an on now would be BUSY;
   READY = an on now would be accepted; PENDING = an on was accepted, the switch is due at the next
   quiet reply step; ON = on (a dry-run image: virtually on). */
enum { LINK_DCS_REFUSED = 1, LINK_DCS_WAIT, LINK_DCS_READY, LINK_DCS_PENDING, LINK_DCS_ON };
/* Wait reasons (block d0, BUSY dir_det). AWAKE: within 10 s of the end of a stay-awake hold (power modes 1, 2). */
enum { LINK_DCW_UPTIME = 1, LINK_DCW_TRIAL, LINK_DCW_VDDS, LINK_DCW_MODE, LINK_DCW_REBOOT, LINK_DCW_OTA, LINK_DCW_GAP,
       LINK_DCW_AWAKE };
/* Close reasons (the probe's DCDC_OFF_* numbers). */
enum { LINK_DCO_LEASE = 1, LINK_DCO_LINK, LINK_DCO_SNIFF, LINK_DCO_VDDS, LINK_DCO_RF, LINK_DCO_OTA, LINK_DCO_FLASH,
       LINK_DCO_REBOOT, LINK_DCO_TRIAL, LINK_DCO_READBACK, LINK_DCO_UNEXPECTED, LINK_DCO_LOST, LINK_DCO_STUCK,
       LINK_DCO_STATION };
/* Refusal reasons (the probe's DCDC_REF_* numbers). */
enum { LINK_DCR_SRC = 1, LINK_DCR_LOST, LINK_DCR_OPEN, LINK_DCR_PWRCTL, LINK_DCR_VDDS, LINK_DCR_RF, LINK_DCR_READBACK,
       LINK_DCR_UNEXPECTED, LINK_DCR_STUCK };
#define LINK_DCB_OPEN_AT_BOOT 0x01u   /* the gate found an attempt left open: the previous boot ended while on */
#define LINK_DCB_REC          0x02u   /* refused by a failure record of an earlier boot */
#define LINK_DCB_KEEP         0x04u   /* the running attempt stays on through sniff */
#define LINK_DCB_LEASE        0x08u   /* the running attempt has a lease */

/* SLEEP reasons, OTA_ABORT reasons. */
enum { LINK_SLEEP_COMMAND = 0, LINK_SLEEP_SHUTDOWN = 1 };
enum { LINK_ABORT_CANCELLED = 0, LINK_ABORT_BAD_REQUEST = 1, LINK_ABORT_NO_IMAGE = 2 };

/* OTA_RESULT status. */
enum {
  LINK_OTA_OK = 0, LINK_OTA_CRC = 1, LINK_OTA_HEADER = 2, LINK_OTA_FLASH = 3,
  LINK_OTA_TIMEOUT = 4, LINK_OTA_SAME = 5, LINK_OTA_BUSY = 6, LINK_OTA_SLOT = 7
};

/* RSSI value meaning "not available". */
#define LINK_RSSI_NONE   (-128)
#define LINK_LOWBAT_MV   2400u

/* ---- Timing (defaults; both sides rely on these) ---------------------------------- */
#define LINK_HEARTBEAT_PERIOD_US    100000u  /* 10 Hz while active and free */
#define LINK_ACK_EVERY_N            5u       /* every 5th heartbeat opens a reply window */
#define LINK_ACK_WINDOW_US          3000u    /* probe RX after a frame with LINK_F_ACKWIN */
#define LINK_OTA_WINDOW_US          6000u    /* probe RX after OTA_REQ */
#define LINK_SNIFF_PERIOD_US        60000000u /* sleeping probe listens once per 60 s */
#define LINK_SNIFF_WINDOW_US        12000u   /* >= one WAKE cycle + one WAKE frame */
#define LINK_PROBE_LINK_TIMEOUT_US  30000000u /* no station reply for 30 s -> sleep */
#define LINK_PROBE_FIRST_LINK_US    3000000u /* after boot or WAKE: first station reply within 3 s */
/* A closure: LINK_TRIGGER_BURST_FRAMES TRIGGERED back to back (about 19 ms, carried by the
   probe's bulk capacitor), then heartbeats with LINK_F_CONTACT. A coin cell cannot supply the
   TX current continuously, so there is no slow repeat phase (LINK_TRIGGER_SLOW_US = 0); a
   probe built with one sends a TRIGGERED every LINK_TRIGGER_SLOW_PERIOD_US until then. */
#define LINK_TRIGGER_BURST_FRAMES   5u
#define LINK_TRIGGER_SLOW_PERIOD_US 20000u
#define LINK_TRIGGER_SLOW_US        0u
#define LINK_RELEASE_DEBOUNCE_US    2000u    /* contact must stay open this long */
#define LINK_RELEASED_REPEATS       3u
#define LINK_TRIAL_CONFIRM_US       120000000u /* unconfirmed image resets after 120 s */
/* Probe-local defaults, here so that the station's parameter table (link_cfg_field) and
   probe_default_config() share one value each. */
#define LINK_PROBE_LED_PERIOD_US          1000000u   /* 1 Hz flash while active, contact open */
#define LINK_PROBE_LED_PERIOD_CLOSED_US    200000u   /* ~5 Hz while the contact is closed */
#define LINK_PROBE_LED_PERIOD_SERVICE_US   200000u   /* service mode: 100 ms on, 100 ms off */
#define LINK_PROBE_SERVICE_BLINK_US     120000000u   /* ... for 2 minutes after each rise of the service flag */
#define LINK_PROBE_BATTERY_PERIOD_US     60000000u
#define LINK_STATION_WAKE_GAP_US    3500u    /* station listens between WAKE frames */
#define LINK_STATION_REPLY_US       1000u    /* target for the station reply start (limit about 1.7 ms, see replyDeadline()) */
#define LINK_STATION_READY_TIMEOUT_US 350000u /* READY drops without a valid probe frame */
#define LINK_STATION_REWAKE_US      1000000u /* then resume WAKE after this much silence */
/* Late-trip error: a new closure reported to the machine more than LINK_STATION_LATE_US after
   its contact edge (frame end - air time - age_us), or without an edge estimate (age_us
   saturated or unknown, or the closure seen only in a HELLO, HEARTBEAT, OTA frame or an older
   probe's 5-byte RELEASED), latches an error that holds READY low until the contact has been
   seen open for LINK_STATION_LATE_HOLD_US. */
#define LINK_STATION_LATE_US        20000u
#define LINK_STATION_LATE_HOLD_US   120000000u

/* ---- CRC ------------------------------------------------------------------------- */
/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
   Check value for "123456789" is 0x29B1. link_crc16_upd continues a CRC over n more bytes. */
static inline uint16_t link_crc16_upd(uint16_t crc, const uint8_t *p, size_t n) {
  while (n--) {
    crc ^= (uint16_t)((uint16_t)(*p++) << 8);
    for (int i = 0; i < 8; ++i) crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
}
static inline uint16_t link_crc16(const uint8_t *p, size_t n) { return link_crc16_upd(0xFFFFu, p, n); }

/* ---- Single-bit error locator (diagnostics, run at print time only) ------------------------
   For one flipped bit the CRC syndrome (CRC computed over f[0..len-2] XOR the CRC received)
   names its position: with equal lengths CRC(d ^ e) = CRC(d) ^ CRC_0(e), and a flipped data bit
   k bits before the CRC field gives x^(k+16) mod G. G has order 32767, far more than the 488 bits
   of the longest frame, so every position has its own syndrome, never a single bit (which is a
   flipped bit of the CRC field itself). G has the factor x + 1, so every odd number of flipped bits
   is detected: two flipped bits never look like one. Three or more give a random syndrome that
   matches some position with a probability of about (8L + 16) / 65536 (0.15 % for an ACK): the
   result is a hint, not proof; the same position in several dumps is the signature.
   Results: byte << 3 | bit (bit 0 = LSB, byte 0 = the length byte), LINK_FIX_OK (the CRC
   matches) or LINK_FIX_NONE. Text form: "fix=<byte>.<bit>", "fix=ok", "fix=none". */
#define LINK_FIX_NONE (-1)
#define LINK_FIX_OK   (-2)
/* syn for a frame with length byte len (8..60). Byte 0 is never named here: a flipped length byte
   changes the frame's extent (see link_crc_fix). At most 464 steps, no data needed. */
static inline int link_crc_locate(uint8_t len, uint16_t syn) {
  if (!syn) return LINK_FIX_OK;
  if (!(syn & (syn - 1u))) {  /* one bit: in the CRC field (high byte first) */
    int b = 0;
    while (!((syn >> b) & 1u)) ++b;
    return b >= 8 ? (int)(((unsigned)len - 1u) << 3 | (unsigned)(b - 8)) : (int)((unsigned)len << 3 | (unsigned)b);
  }
  if (len < 3u) return LINK_FIX_NONE;
  uint16_t r = 0x1021u;  /* the last data byte (len - 2), bit 0 */
  const unsigned bits = 8u * ((unsigned)len - 2u);
  for (unsigned j = 0; j < bits; ++j) {
    if (r == syn) return (int)(((unsigned)len - 2u - j / 8u) << 3 | (j % 8u));
    r = (uint16_t)((r << 1) ^ ((r & 0x8000u) ? 0x1021u : 0u));
  }
  return LINK_FIX_NONE;
}
/* A received entry of n bytes from its length byte on: the position of a single flipped bit.
   First with its own length byte (when that is legal and the entry complete), then the hypothesis
   that the length byte itself took the flip: every one-bit change of it that gives a legal length
   whose frame fits in n bytes and whose CRC then matches (a flip that cut the frame short cannot
   be checked). */
static inline int link_crc_fix(const uint8_t *f, size_t n) {
  if (n < 1u) return LINK_FIX_NONE;
  const uint8_t len = f[0];
  if (len >= LINK_HEADER_LEN + LINK_CRC_LEN && len <= LINK_MAX_LEN && n >= (size_t)len + 1u) {
    const uint16_t syn = (uint16_t)(link_crc16(f, len - 1u) ^ (uint16_t)((f[len - 1u] << 8) | f[len]));
    const int r = link_crc_locate(len, syn);
    if (r != LINK_FIX_NONE) return r;
  }
  for (unsigned b = 0; b < 8u; ++b) {
    const uint8_t l2 = (uint8_t)(len ^ (1u << b));
    if (l2 < LINK_HEADER_LEN + LINK_CRC_LEN || l2 > LINK_MAX_LEN || (size_t)l2 + 1u > n) continue;
    const uint16_t c = link_crc16_upd(link_crc16_upd(0xFFFFu, &l2, 1u), f + 1, (size_t)l2 - 2u);
    if (c == (uint16_t)((f[l2 - 1u] << 8) | f[l2])) return (int)b;
  }
  return LINK_FIX_NONE;
}

/* ---- Little-endian helpers --------------------------------------------------------- */
static inline void link_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void link_put24(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); }
static inline void link_put32(uint8_t *p, uint32_t v) { link_put16(p, (uint16_t)v); link_put16(p + 2, (uint16_t)(v >> 16)); }
static inline uint16_t link_get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t link_get24(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16); }
static inline uint32_t link_get32(const uint8_t *p) { return (uint32_t)link_get16(p) | ((uint32_t)link_get16(p + 2) << 16); }

/* Expected body length for a type; OTA_DATA returns 0 (variable). -1 = unknown type. */
static inline int link_body_len(uint8_t type) {
  switch (type) {
    case LINK_T_HELLO: return LINK_BODY_HELLO;
    case LINK_T_HEARTBEAT: return LINK_BODY_HEARTBEAT;
    case LINK_T_TRIGGERED: return LINK_BODY_TRIGGERED;
    case LINK_T_RELEASED: return LINK_BODY_RELEASED;
    case LINK_T_OTA_REQ: return LINK_BODY_OTA_REQ;
    case LINK_T_OTA_RESULT: return LINK_BODY_OTA_RESULT;
    case LINK_T_WAKE: return LINK_BODY_WAKE;
    case LINK_T_ACK: return LINK_BODY_ACK;
    case LINK_T_SLEEP: return LINK_BODY_SLEEP;
    case LINK_T_OTA_OFFER: return LINK_BODY_OTA_OFFER;
    case LINK_T_OTA_DATA: return 0;
    case LINK_T_OTA_ABORT: return LINK_BODY_OTA_ABORT;
    case LINK_T_DIRECTIVE: return LINK_BODY_DIRECTIVE;
    default: return -1;
  }
}
static inline bool link_from_probe(uint8_t type) { return type < 0x80u; }

/* ---- Frame building ------------------------------------------------------------------ */
/* Writes header; returns pointer to the body. */
static inline uint8_t *link_begin(uint8_t *f, uint8_t type, uint32_t id, uint8_t seq) {
  f[1] = type; link_put32(f + 2, id); f[6] = seq;
  return f + 1 + LINK_HEADER_LEN;
}
/* Sets the length byte and CRC for a body of body_len bytes; returns total bytes (L + 1). */
static inline size_t link_finish(uint8_t *f, size_t body_len) {
  const size_t len = LINK_HEADER_LEN + body_len + LINK_CRC_LEN;
  f[0] = (uint8_t)len;
  const uint16_t crc = link_crc16(f, len - 1u);
  f[len - 1u] = (uint8_t)(crc >> 8); f[len] = (uint8_t)crc;
  return len + 1u;
}

/* ---- Decoded frame ----------------------------------------------------------------- */
/* Status tail (protocol 4), see LINK_R_QUERY above for the byte layout. */
typedef struct {
  uint8_t layout;
  uint16_t cfg_id;
  uint8_t cfg_state, pflags, dir_id, dir_res, dir_det;
} link_tail_t;

/* RX quality block (protocol 5): the probe's view of the station's replies, sent once after an
   ACK with LINK_R_RXQ (and in a check-in and the HELLO after a probe-initiated sniff, once a
   station has asked since boot), directly after the status tail of a HELLO or HEARTBEAT (never
   without it, never with the contact closed).
   Totals since the probe's boot are cumulative and wrap, so a lost or repeated block changes
   nothing: the station takes differences. 23 bytes, u16 little-endian:
     q0      layout (LINK_RXQ_LAYOUT; a receiver decodes the first 23 bytes of any layout >= 1)
     q1      rseq: report period number, +1 when a station reply followed a frame that carried it
     q2-3    win: reply windows that ended (HELLO, heartbeat with ACKWIN, OTA_REQ; not sniff RX,
             not a window aborted by a contact edge)
     q4-5    ok: ... with a valid station reply
     q6-7    bad: ... without one but with a rejected entry (length, software CRC) or a packet the
             radio core rejected
     q8-9    silent: ... with no sync word at all
     q10-12  rssi_min, rssi_avg, rssi_max: dBm of the valid replies of the period (LINK_RSSI_NONE)
     q13     bad_rssi: highest RSSI of the rejected entries of the period ("heard but corrupted")
     q14-15  gap: longest time without a valid reply in the period, an ongoing gap included,
             LINK_RXQ_GAP_UNIT_US units, saturating at 0xFFFF
     q16-17  gap_boot: the same since boot
     q18     losses: probe-initiated sniff entries (unanswered check-ins) since boot
     q19     checkins: check-ins started since boot
     q20     links: unlinked -> linked transitions since boot
     q21     snf: sniff windows of the last sniff period until the WAKE (saturating; 0 after boot)
     q22     snf_bad: ... of them with rejected entries (WAKE heard but corrupted) */
typedef struct {
  uint8_t layout, rseq;
  uint16_t win, ok, bad, silent;
  int8_t rssi_min, rssi_avg, rssi_max, bad_rssi;
  uint16_t gap, gap_boot;
  uint8_t losses, checkins, links, snf, snf_bad;
} link_rxq_t;

/* DC/DC block (protocol 6), see LINK_DCDC_BLOCK_LEN for the byte layout. wait is meaningful in
   state WAIT only, refusal in state REFUSED only (the encoder writes 0 otherwise). */
typedef struct {
  uint8_t state, wait, close, refusal, attempt, flags, src, left;
  bool dry;
  uint16_t on_s;
} link_dcdc_t;

typedef struct {
  uint8_t type, seq;
  uint32_t id;
  bool has_tail;     /* HELLO / HEARTBEAT long enough to carry the status tail */
  link_tail_t tail;
  bool has_rxq;      /* ... and the RX quality block after it (protocol 5, layout >= 1) */
  link_rxq_t rxq;
  bool has_dcdc;     /* ... and the DC/DC block at its end (protocol 6, the tail carries LINK_P_DCDC) */
  link_dcdc_t dcdc;
  union {
    struct { uint8_t flags, trig_count; uint16_t battery_mv; uint32_t fw_version; uint8_t reset_reason; int8_t rssi; uint8_t proto; } hello;
    struct { uint8_t flags, trig_count; uint16_t battery_mv; int8_t rssi; } heartbeat;
    struct { uint8_t flags, trig_count; uint16_t age_us; uint8_t burst; } triggered;
    struct { uint8_t flags, trig_count; uint16_t closed_ms; uint8_t repeat; uint16_t age_us; } released;  /* age_us 0xFFFF for a 5-byte body */
    struct { uint8_t flags, slot; uint32_t offset; uint32_t fw_version; } ota_req;
    struct { uint8_t flags, status; uint32_t fw_version; } ota_result;
    struct { uint8_t wflags; } wake;
    struct { int8_t rssi; uint8_t ack_seq, rflags; } ack;  /* rflags 0 for a 2-byte body */
    struct { uint8_t reason; } sleep;
    struct { uint8_t slot; uint32_t fw_version, image_size, body_crc32; } ota_offer;
    struct { uint32_t offset; uint8_t len; const uint8_t *data; } ota_data; /* data points into the frame */
    struct { uint8_t reason; } ota_abort;
    struct { uint8_t dir_id, op, len; const uint8_t *data; } directive;   /* data (len bytes) points into the frame */
  } u;
} link_msg_t;

static inline void link_get_tail(const uint8_t *t, link_tail_t *out) {
  out->layout = t[0]; out->cfg_id = link_get16(t + 1); out->cfg_state = t[3]; out->pflags = t[4];
  out->dir_id = t[5]; out->dir_res = t[6]; out->dir_det = t[7];
}
static inline void link_get_rxq(const uint8_t *q, link_rxq_t *out) {
  out->layout = q[0]; out->rseq = q[1];
  out->win = link_get16(q + 2); out->ok = link_get16(q + 4); out->bad = link_get16(q + 6); out->silent = link_get16(q + 8);
  out->rssi_min = (int8_t)q[10]; out->rssi_avg = (int8_t)q[11]; out->rssi_max = (int8_t)q[12]; out->bad_rssi = (int8_t)q[13];
  out->gap = link_get16(q + 14); out->gap_boot = link_get16(q + 16);
  out->losses = q[18]; out->checkins = q[19]; out->links = q[20]; out->snf = q[21]; out->snf_bad = q[22];
}
/* The first LINK_DCDC_BLOCK_LEN - 1 bytes of a DC/DC block (any length >= LINK_DCDC_BLOCK_LEN). */
static inline void link_get_dcdc(const uint8_t *d, link_dcdc_t *out) {
  out->state = d[0] & 7u; out->dry = (d[0] & 8u) != 0; out->wait = d[0] >> 4;
  out->close = d[1] & 15u; out->refusal = d[1] >> 4; out->attempt = d[2];
  out->flags = d[3] & 15u; out->src = d[3] >> 4; out->on_s = link_get16(d + 4); out->left = d[6];
}
/* The status tail of a HELLO (tail_end = LINK_BODY_HELLO_TAIL) or HEARTBEAT ends at b + tail_end, the
   body at b + body: the DC/DC block found from the end (protocol 6, only with LINK_P_DCDC: its last
   byte is its length, LINK_DCDC_BLOCK_LEN .. LINK_RXQ_LEN - 1), then the RX quality block at the end
   of the tail when at least LINK_RXQ_LEN bytes of layout >= 1 are left in front of the DC/DC block. */
static inline void link_get_blocks(const uint8_t *b, size_t body, size_t tail_end, link_msg_t *out) {
  size_t end = body;
  if ((out->tail.pflags & LINK_P_DCDC) && body >= tail_end + LINK_DCDC_BLOCK_LEN) {
    const size_t n = b[body - 1u];
    if (n >= LINK_DCDC_BLOCK_LEN && n < LINK_RXQ_LEN && body - n >= tail_end) {
      out->has_dcdc = true; link_get_dcdc(b + body - n, &out->dcdc); end = body - n;
    }
  }
  if (end >= tail_end + LINK_RXQ_LEN && b[tail_end] >= 1u) { out->has_rxq = true; link_get_rxq(b + tail_end, &out->rxq); }
}

/* Validates length, CRC, type and body size. n = bytes available in f (>= f[0] + 1).
   A body longer than the type's minimum is accepted and its extra bytes are ignored (see
   Compatibility). Returns false for anything malformed; out is then undefined. */
static inline bool link_decode(const uint8_t *f, size_t n, link_msg_t *out) {
  if (n < 1u) return false;
  const uint8_t len = f[0];
  if (len < LINK_HEADER_LEN + LINK_CRC_LEN || len > LINK_MAX_LEN || n < (size_t)len + 1u) return false;
  const uint16_t crc = (uint16_t)((f[len - 1u] << 8) | f[len]);
  if (link_crc16(f, len - 1u) != crc) return false;
  const uint8_t type = f[1];
  const int want = link_body_len(type);
  const size_t body = (size_t)len - LINK_HEADER_LEN - LINK_CRC_LEN;
  if (want < 0) return false;
  if (want == 0) { if (body < 4u || body > LINK_BODY_OTA_DATA_MAX) return false; }
  else if (body < (size_t)want) return false;
  const uint8_t *b = f + 1 + LINK_HEADER_LEN;
  out->type = type; out->id = link_get32(f + 2); out->seq = f[6];
  out->has_tail = false;
  out->has_rxq = false;
  out->has_dcdc = false;
  switch (type) {
    case LINK_T_HELLO:
      out->u.hello.flags = b[0]; out->u.hello.trig_count = b[1]; out->u.hello.battery_mv = link_get16(b + 2);
      out->u.hello.fw_version = link_get32(b + 4); out->u.hello.reset_reason = b[8];
      out->u.hello.rssi = (int8_t)b[9]; out->u.hello.proto = b[10];
      if (body >= LINK_BODY_HELLO_TAIL) {
        out->has_tail = true; link_get_tail(b + LINK_BODY_HELLO, &out->tail);
        link_get_blocks(b, body, LINK_BODY_HELLO_TAIL, out);
      }
      break;
    case LINK_T_HEARTBEAT:
      out->u.heartbeat.flags = b[0]; out->u.heartbeat.trig_count = b[1];
      out->u.heartbeat.battery_mv = link_get16(b + 2); out->u.heartbeat.rssi = (int8_t)b[4];
      if (body >= LINK_BODY_HEARTBEAT_TAIL) {
        out->has_tail = true; link_get_tail(b + LINK_BODY_HEARTBEAT, &out->tail);
        link_get_blocks(b, body, LINK_BODY_HEARTBEAT_TAIL, out);
      }
      break;
    case LINK_T_TRIGGERED:
      out->u.triggered.flags = b[0]; out->u.triggered.trig_count = b[1];
      out->u.triggered.age_us = link_get16(b + 2); out->u.triggered.burst = b[4]; break;
    case LINK_T_RELEASED:
      out->u.released.flags = b[0]; out->u.released.trig_count = b[1];
      out->u.released.closed_ms = link_get16(b + 2); out->u.released.repeat = b[4];
      out->u.released.age_us = body >= LINK_BODY_RELEASED_AGE ? link_get16(b + 5) : (uint16_t)0xFFFFu; break;
    case LINK_T_OTA_REQ:
      out->u.ota_req.flags = b[0]; out->u.ota_req.slot = b[1];
      out->u.ota_req.offset = link_get24(b + 2); out->u.ota_req.fw_version = link_get32(b + 5); break;
    case LINK_T_OTA_RESULT:
      out->u.ota_result.flags = b[0]; out->u.ota_result.status = b[1]; out->u.ota_result.fw_version = link_get32(b + 2); break;
    case LINK_T_WAKE: out->u.wake.wflags = b[0]; break;
    case LINK_T_ACK:
      out->u.ack.rssi = (int8_t)b[0]; out->u.ack.ack_seq = b[1];
      out->u.ack.rflags = body >= LINK_BODY_ACK_RFLAGS ? b[2] : (uint8_t)0; break;
    case LINK_T_SLEEP: out->u.sleep.reason = b[0]; break;
    case LINK_T_OTA_OFFER:
      out->u.ota_offer.slot = b[0]; out->u.ota_offer.fw_version = link_get32(b + 1);
      out->u.ota_offer.image_size = link_get32(b + 5); out->u.ota_offer.body_crc32 = link_get32(b + 9); break;
    case LINK_T_OTA_DATA:
      out->u.ota_data.offset = link_get24(b); out->u.ota_data.len = (uint8_t)(body - 3u); out->u.ota_data.data = b + 3; break;
    case LINK_T_OTA_ABORT: out->u.ota_abort.reason = b[0]; break;
    case LINK_T_DIRECTIVE:
      out->u.directive.dir_id = b[0]; out->u.directive.op = b[1];
      out->u.directive.len = (uint8_t)(body - LINK_BODY_DIRECTIVE); out->u.directive.data = b + LINK_BODY_DIRECTIVE; break;
    default: return false;
  }
  return true;
}

/* ---- Encoders (return total bytes written, f must hold LINK_FRAME_MAX) ---------------- */
static inline size_t link_encode_hello(uint8_t *f, uint32_t id, uint8_t seq, uint8_t flags, uint8_t trig_count,
                                       uint16_t battery_mv, uint32_t fw_version, uint8_t reset_reason, int8_t rssi) {
  uint8_t *b = link_begin(f, LINK_T_HELLO, id, seq);
  b[0] = flags; b[1] = trig_count; link_put16(b + 2, battery_mv); link_put32(b + 4, fw_version);
  b[8] = reset_reason; b[9] = (uint8_t)rssi; b[10] = (uint8_t)LINK_PROTO_VERSION;
  return link_finish(f, LINK_BODY_HELLO);
}
static inline size_t link_encode_heartbeat(uint8_t *f, uint32_t id, uint8_t seq, uint8_t flags, uint8_t trig_count,
                                           uint16_t battery_mv, int8_t rssi) {
  uint8_t *b = link_begin(f, LINK_T_HEARTBEAT, id, seq);
  b[0] = flags; b[1] = trig_count; link_put16(b + 2, battery_mv); b[4] = (uint8_t)rssi;
  return link_finish(f, LINK_BODY_HEARTBEAT);
}
static inline size_t link_encode_triggered(uint8_t *f, uint32_t id, uint8_t seq, uint8_t flags, uint8_t trig_count,
                                           uint16_t age_us, uint8_t burst) {
  uint8_t *b = link_begin(f, LINK_T_TRIGGERED, id, seq);
  b[0] = flags; b[1] = trig_count; link_put16(b + 2, age_us); b[4] = burst;
  return link_finish(f, LINK_BODY_TRIGGERED);
}
/* age_us: from the closure's first edge to the start of this frame, as in TRIGGERED (0xFFFF:
   65.535 ms or more, or unknown). A station that missed every TRIGGERED times the closure by it. */
static inline size_t link_encode_released(uint8_t *f, uint32_t id, uint8_t seq, uint8_t flags, uint8_t trig_count,
                                          uint16_t closed_ms, uint8_t repeat, uint16_t age_us) {
  uint8_t *b = link_begin(f, LINK_T_RELEASED, id, seq);
  b[0] = flags; b[1] = trig_count; link_put16(b + 2, closed_ms); b[4] = repeat; link_put16(b + 5, age_us);
  return link_finish(f, LINK_BODY_RELEASED_AGE);
}
static inline size_t link_encode_ota_req(uint8_t *f, uint32_t id, uint8_t seq, uint8_t flags, uint8_t slot,
                                         uint32_t offset, uint32_t fw_version) {
  uint8_t *b = link_begin(f, LINK_T_OTA_REQ, id, seq);
  b[0] = flags; b[1] = slot; link_put24(b + 2, offset); link_put32(b + 5, fw_version);
  return link_finish(f, LINK_BODY_OTA_REQ);
}
static inline size_t link_encode_ota_result(uint8_t *f, uint32_t id, uint8_t seq, uint8_t flags, uint8_t status,
                                            uint32_t fw_version) {
  uint8_t *b = link_begin(f, LINK_T_OTA_RESULT, id, seq);
  b[0] = flags; b[1] = status; link_put32(b + 2, fw_version);
  return link_finish(f, LINK_BODY_OTA_RESULT);
}
static inline size_t link_encode_wake(uint8_t *f, uint32_t target, uint8_t seq) {
  uint8_t *b = link_begin(f, LINK_T_WAKE, target, seq);
  b[0] = target == LINK_BROADCAST_ID ? (uint8_t)LINK_W_BROADCAST : (uint8_t)0;
  return link_finish(f, LINK_BODY_WAKE);
}
/* rflags 0 gives the 2-byte body (protocol 1 layout); see LINK_R_SERVICE. */
static inline size_t link_encode_ack_flags(uint8_t *f, uint32_t target, uint8_t seq, int8_t rssi, uint8_t ack_seq,
                                           uint8_t rflags) {
  uint8_t *b = link_begin(f, LINK_T_ACK, target, seq);
  b[0] = (uint8_t)rssi; b[1] = ack_seq; b[2] = rflags;
  return link_finish(f, rflags ? LINK_BODY_ACK_RFLAGS : LINK_BODY_ACK);
}
static inline size_t link_encode_ack(uint8_t *f, uint32_t target, uint8_t seq, int8_t rssi, uint8_t ack_seq) {
  return link_encode_ack_flags(f, target, seq, rssi, ack_seq, 0u);
}
static inline size_t link_encode_sleep(uint8_t *f, uint32_t target, uint8_t seq, uint8_t reason) {
  uint8_t *b = link_begin(f, LINK_T_SLEEP, target, seq);
  b[0] = reason;
  return link_finish(f, LINK_BODY_SLEEP);
}
static inline size_t link_encode_ota_offer(uint8_t *f, uint32_t target, uint8_t seq, uint8_t slot, uint32_t fw_version,
                                           uint32_t image_size, uint32_t body_crc32) {
  uint8_t *b = link_begin(f, LINK_T_OTA_OFFER, target, seq);
  b[0] = slot; link_put32(b + 1, fw_version); link_put32(b + 5, image_size); link_put32(b + 9, body_crc32);
  return link_finish(f, LINK_BODY_OTA_OFFER);
}
/* len must be 1..LINK_OTA_CHUNK. */
static inline size_t link_encode_ota_data(uint8_t *f, uint32_t target, uint8_t seq, uint32_t offset,
                                          const uint8_t *data, uint8_t len) {
  uint8_t *b = link_begin(f, LINK_T_OTA_DATA, target, seq);
  link_put24(b, offset);
  for (uint8_t i = 0; i < len; ++i) b[3 + i] = data[i];
  return link_finish(f, 3u + len);
}
static inline size_t link_encode_ota_abort(uint8_t *f, uint32_t target, uint8_t seq, uint8_t reason) {
  uint8_t *b = link_begin(f, LINK_T_OTA_ABORT, target, seq);
  b[0] = reason;
  return link_finish(f, LINK_BODY_OTA_ABORT);
}
/* n argument bytes (at most LINK_MAX_LEN - LINK_HEADER_LEN - LINK_CRC_LEN - 2 = 50). */
static inline size_t link_encode_directive(uint8_t *f, uint32_t target, uint8_t seq, uint8_t dir_id, uint8_t op,
                                           const uint8_t *args, uint8_t n) {
  uint8_t *b = link_begin(f, LINK_T_DIRECTIVE, target, seq);
  b[0] = dir_id; b[1] = op;
  for (uint8_t i = 0; i < n; ++i) b[LINK_BODY_DIRECTIVE + i] = args[i];
  return link_finish(f, LINK_BODY_DIRECTIVE + (size_t)n);
}
/* f holds a finished HELLO or HEARTBEAT: appends the 8-byte status tail after its body,
   rewrites the length byte and the CRC, and returns the new total size (L + 1). */
static inline size_t link_append_tail(uint8_t *f, const link_tail_t *t) {
  const size_t body = (size_t)f[0] - LINK_HEADER_LEN - LINK_CRC_LEN;
  uint8_t *p = f + 1 + LINK_HEADER_LEN + body;
  p[0] = t->layout; link_put16(p + 1, t->cfg_id); p[3] = t->cfg_state; p[4] = t->pflags;
  p[5] = t->dir_id; p[6] = t->dir_res; p[7] = t->dir_det;
  return link_finish(f, body + LINK_TAIL_LEN);
}
/* f holds a finished frame that ends with the status tail: appends the RX quality block (layout
   written as LINK_RXQ_LAYOUT), rewrites the length byte and the CRC, returns the new size (L + 1). */
static inline size_t link_append_rxq(uint8_t *f, const link_rxq_t *q) {
  const size_t body = (size_t)f[0] - LINK_HEADER_LEN - LINK_CRC_LEN;
  uint8_t *p = f + 1 + LINK_HEADER_LEN + body;
  p[0] = (uint8_t)LINK_RXQ_LAYOUT; p[1] = q->rseq;
  link_put16(p + 2, q->win); link_put16(p + 4, q->ok); link_put16(p + 6, q->bad); link_put16(p + 8, q->silent);
  p[10] = (uint8_t)q->rssi_min; p[11] = (uint8_t)q->rssi_avg; p[12] = (uint8_t)q->rssi_max; p[13] = (uint8_t)q->bad_rssi;
  link_put16(p + 14, q->gap); link_put16(p + 16, q->gap_boot);
  p[18] = q->losses; p[19] = q->checkins; p[20] = q->links; p[21] = q->snf; p[22] = q->snf_bad;
  return link_finish(f, body + LINK_RXQ_LEN);
}
/* f holds a finished frame that ends with the status tail (and the RX quality block, if any): appends
   the DC/DC block (wait only in state WAIT, refusal only in state REFUSED, length LINK_DCDC_BLOCK_LEN),
   rewrites the length byte and the CRC, returns the new size (L + 1). */
static inline size_t link_append_dcdc(uint8_t *f, const link_dcdc_t *d) {
  const size_t body = (size_t)f[0] - LINK_HEADER_LEN - LINK_CRC_LEN;
  uint8_t *p = f + 1 + LINK_HEADER_LEN + body;
  p[0] = (uint8_t)((d->state & 7u) | (d->dry ? 8u : 0u) | (d->state == LINK_DCS_WAIT ? (d->wait & 15u) << 4 : 0u));
  p[1] = (uint8_t)((d->close & 15u) | (d->state == LINK_DCS_REFUSED ? (d->refusal & 15u) << 4 : 0u));
  p[2] = d->attempt;
  p[3] = (uint8_t)((d->flags & 15u) | (d->src & 15u) << 4);
  link_put16(p + 4, d->on_s);
  p[6] = d->left;
  p[7] = (uint8_t)LINK_DCDC_BLOCK_LEN;
  return link_finish(f, body + LINK_DCDC_BLOCK_LEN);
}
/* Names for the station's texts (static inline: a translation unit that does not call them emits
   nothing). NULL for 0 (none), "?" past the table. */
static inline const char *link_dcdc_state_name(unsigned s) {
  static const char *const n[] = {NULL, "refused", "wait", "ready", "pending", "on"};
  return s < sizeof n / sizeof n[0] ? n[s] : "?";
}
static inline const char *link_dcdc_wait_name(unsigned w) {
  static const char *const n[] = {NULL, "uptime", "trial", "vdds", "mode", "reboot", "ota", "gap", "awake"};
  return w < sizeof n / sizeof n[0] ? n[w] : "?";
}
static inline const char *link_dcdc_close_name(unsigned c) {
  static const char *const n[] = {NULL, "lease", "link", "sniff", "vdds", "rf", "ota", "flash", "reboot", "trial",
                                  "readback", "unexpected", "lost", "stuck", "station"};
  return c < sizeof n / sizeof n[0] ? n[c] : "?";
}
static inline const char *link_dcdc_ref_name(unsigned r) {
  static const char *const n[] = {NULL, "src", "lost", "open", "pwrctl", "vdds", "rf", "readback", "unexpected", "stuck"};
  return r < sizeof n / sizeof n[0] ? n[r] : "?";
}

/* ---- Remote parameters, layout 1 (protocol 4) -----------------------------------------------
   Wire index = table order; every value is a u16 in its wire unit, field = value x scale.
   0xFFFF (LINK_CFG_DEFAULT) means "this probe's compiled default" and is never a valid value.
   Recovery-path timing (heartbeat, reply windows, sniff, first-link timeout), the slow trigger
   repeats, trial confirmation, OTA retries and the PHY are never remote: the station's
   ability to reach the probe cannot be configured away. Ranges keep each field in the regime
   the code was analysed for (docs/probe-link.md, "Remote parameters and directives").
   Switches in static inline functions: a translation unit that does not call them emits
   nothing, so the probe does not link the station's names. */
typedef struct {
  uint16_t def, min, max;  /* wire units; def from the LINK_* defaults */
  bool zero_ok;            /* 0 is allowed and has a meaning of its own (link_cfg_note) */
  uint32_t scale;          /* 1, 1000 or 1000000: field value = wire value x scale */
} link_cfg_range_t;

static inline bool link_cfg_field(unsigned i, link_cfg_range_t *r) {
  r->zero_ok = false;
  switch (i) {
    case 0: r->def = (uint16_t)(LINK_PROBE_LINK_TIMEOUT_US / 1000000u); r->min = 5; r->max = 300; r->scale = 1000000u; return true;
    case 1: r->def = (uint16_t)LINK_TRIGGER_BURST_FRAMES; r->min = 2; r->max = 5; r->scale = 1u; return true;
    case 2: r->def = (uint16_t)(LINK_RELEASE_DEBOUNCE_US / 1000u); r->min = 1; r->max = 10; r->scale = 1000u; return true;
    case 3: r->def = (uint16_t)LINK_RELEASED_REPEATS; r->min = 1; r->max = 5; r->scale = 1u; return true;
    case 4: r->def = (uint16_t)(LINK_PROBE_LED_PERIOD_US / 1000u); r->min = 200; r->max = 10000; r->scale = 1000u; return true;
    case 5: r->def = (uint16_t)(LINK_PROBE_LED_PERIOD_CLOSED_US / 1000u); r->min = 100; r->max = 2000; r->scale = 1000u; return true;
    case 6: r->def = (uint16_t)(LINK_PROBE_BATTERY_PERIOD_US / 1000000u); r->min = 10; r->max = 1800; r->scale = 1000000u; return true;
    case 7: r->def = (uint16_t)(LINK_PROBE_LED_PERIOD_SERVICE_US / 1000u); r->min = 100; r->max = 2000; r->zero_ok = true;
            r->scale = 1000u; return true;
    case 8: r->def = (uint16_t)(LINK_PROBE_SERVICE_BLINK_US / 1000000u); r->min = 10; r->max = 1800; r->zero_ok = true;
            r->scale = 1000000u; return true;
    default: r->def = r->min = r->max = 0; r->scale = 1u; return false;
  }
}
static inline const char *link_cfg_name(unsigned i) {
  switch (i) {
    case 0: return "link_timeout";
    case 1: return "trigger_burst";
    case 2: return "release_debounce";
    case 3: return "release_repeats";
    case 4: return "led_period";
    case 5: return "led_closed_period";
    case 6: return "battery_period";
    case 7: return "service_blink_period";
    case 8: return "service_blink_time";
    default: return "?";
  }
}
static inline const char *link_cfg_unit(unsigned i) {
  switch (i) {
    case 0: case 6: case 8: return "s";
    case 1: case 3: return "frames";
    default: return "ms";
  }
}
/* Meaning of the value 0 where it is allowed, else NULL. */
static inline const char *link_cfg_note(unsigned i) {
  switch (i) {
    case 7: return "no service blink";
    case 8: return "while the service flag is set";
    default: return NULL;
  }
}
static inline bool link_cfg_value_ok(unsigned i, uint16_t v) {
  link_cfg_range_t r;
  if (!link_cfg_field(i, &r)) return false;
  return v == LINK_CFG_DEFAULT || (v == 0u && r.zero_ok) || (v >= r.min && v <= r.max);
}
/* Checks a whole block of n bytes: LINK_DR_APPLIED (valid), LINK_DR_UNSUPPORTED (another
   layout; *det = LINK_DU_LAYOUT), LINK_DR_FORMAT (too short) or LINK_DR_RANGE (*det = the first
   bad field). Longer blocks are accepted, the extra bytes ignored. */
static inline uint8_t link_cfg_check(const uint8_t *a, size_t n, uint8_t *det) {
  *det = 0;
  if (n < 1u || a[0] != LINK_CFG_LAYOUT) { *det = LINK_DU_LAYOUT; return LINK_DR_UNSUPPORTED; }
  if (n < LINK_CFG_BLOCK_LEN) return LINK_DR_FORMAT;
  for (unsigned i = 0; i < LINK_CFG_N; ++i) {
    if (!link_cfg_value_ok(i, link_get16(a + 2u + 2u * i))) { *det = (uint8_t)i; return LINK_DR_RANGE; }
  }
  return LINK_DR_APPLIED;
}
/* ID of a block: CRC-16 over its LINK_CFG_BLOCK_LEN bytes; 0 means "the compiled defaults"
   and is never an ID. */
static inline uint16_t link_cfg_id(const uint8_t *a) {
  const uint16_t id = link_crc16(a, LINK_CFG_BLOCK_LEN);
  return id ? id : (uint16_t)1u;
}

#ifdef __cplusplus
}
#endif
#endif /* LINK_PROTOCOL_H */

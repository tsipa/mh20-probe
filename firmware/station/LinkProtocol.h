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
//   f[7..L-2]     body (type specific, fixed size per type except OTA_DATA)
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
#define LINK_PROTO_VERSION        3u  /* 2: tolerant decoding, ACK reply flags; 3: age_us in RELEASED,
                                         5-frame TRIGGERED burst, age_us 0xFFFF for a closure found at arming */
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
  LINK_T_OTA_ABORT  = 0x86
};

/* Body sizes (bytes between seq and CRC): what this version sends, and the minimum it
   accepts (longer bodies are accepted, see Compatibility). OTA_DATA carries
   4..LINK_OTA_DATA_BODY_MAX. */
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
   Check value for "123456789" is 0x29B1. */
static inline uint16_t link_crc16(const uint8_t *p, size_t n) {
  uint16_t crc = 0xFFFFu;
  while (n--) {
    crc ^= (uint16_t)((uint16_t)(*p++) << 8);
    for (int i = 0; i < 8; ++i) crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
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
typedef struct {
  uint8_t type, seq;
  uint32_t id;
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
  } u;
} link_msg_t;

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
  switch (type) {
    case LINK_T_HELLO:
      out->u.hello.flags = b[0]; out->u.hello.trig_count = b[1]; out->u.hello.battery_mv = link_get16(b + 2);
      out->u.hello.fw_version = link_get32(b + 4); out->u.hello.reset_reason = b[8];
      out->u.hello.rssi = (int8_t)b[9]; out->u.hello.proto = b[10]; break;
    case LINK_T_HEARTBEAT:
      out->u.heartbeat.flags = b[0]; out->u.heartbeat.trig_count = b[1];
      out->u.heartbeat.battery_mv = link_get16(b + 2); out->u.heartbeat.rssi = (int8_t)b[4]; break;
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

#ifdef __cplusplus
}
#endif
#endif /* LINK_PROTOCOL_H */

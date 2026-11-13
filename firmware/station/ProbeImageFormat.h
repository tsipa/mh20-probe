// CC1310 probe firmware image, flash layout and station update bundle.
// Canonical copy: firmware/station/ProbeImageFormat.h, shared with firmware/probe_cc1310
// (its Makefile adds -I ../station) and with firmware/probe_cc1310/tools/mkimage.py.
// Plain C99 / C++11, header only. All fields little-endian. See docs/probe-link.md.
//
// CC1310F128 flash (128 KiB, 4 KiB sectors, erased = 0xFF, programming clears bits):
//   0x00000-0x01FFF  bootloader (8 KiB)
//   0x02000-0x0FFFF  slot A (56 KiB)
//   0x10000-0x1DFFF  slot B (56 KiB)
//   0x1E000-0x1EFFF  reserved NV sector (unused by protocol v1)
//   0x1F000-0x1FFFF  bootloader-owned last sector with CCFG at 0x1FFA8; never erased by
//                    the application
//
// A slot holds one image: a 256-byte header at the slot base, then the body. The body
// starts with the Cortex-M vector table at slot base + 0x100 (VTOR needs 256-byte
// alignment for the CC13x0 table size), linked for that address. The same source is
// therefore linked twice (once per slot) and the station sends the copy that matches
// the probe's inactive slot.
//
// Header words 0x40-0x53 (five words at 0x40..0x50) are state words. They are 0xFFFFFFFF
// in the image file and on the air, and are programmed later on the probe (each word at
// most a few times, only clearing bits):
//   seq        boot preference, written once when the image is accepted (OTA or factory)
//   pending    0 = "try this image": written once when an OTA image has been verified
//   trial      one bit cleared by the bootloader per trial boot (bits 0,1,2)
//   confirmed  0 = the application reached the station while running this image
//   rejected   0 = the bootloader gave up on this image (trials exhausted)
#ifndef PROBE_IMAGE_FORMAT_H
#define PROBE_IMAGE_FORMAT_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define PIMG_FLASH_SIZE        0x20000u
#define PIMG_SECTOR_SIZE       0x1000u
#define PIMG_BOOT_BASE         0x00000u
#define PIMG_BOOT_SIZE         0x02000u
#define PIMG_SLOT_A_BASE       0x02000u
#define PIMG_SLOT_B_BASE       0x10000u
#define PIMG_SLOT_SIZE         0x0E000u
#define PIMG_NV_BASE           0x1E000u
#define PIMG_CCFG_SECTOR       0x1F000u
#define PIMG_HEADER_SIZE       0x100u
#define PIMG_BODY_MAX          (PIMG_SLOT_SIZE - PIMG_HEADER_SIZE)

#define PIMG_MAGIC             0x4950484Du /* "MHPI" */
#define PIMG_HEADER_VERSION    1u
#define PIMG_SLOT_A            0u
#define PIMG_SLOT_B            1u
#define PIMG_ERASED            0xFFFFFFFFu
#define PIMG_SET               0x00000000u  /* value programmed into pending/confirmed/rejected */
#define PIMG_MAX_TRIALS        3u           /* trial bits 0..2 */

/* Header field offsets (bytes from the slot base). */
#define PIMG_OFF_MAGIC         0x00u /* u32 */
#define PIMG_OFF_HDR_VERSION   0x04u /* u16 */
#define PIMG_OFF_SLOT          0x06u /* u8  PIMG_SLOT_A / PIMG_SLOT_B */
#define PIMG_OFF_FLAGS         0x07u /* u8  reserved, 0xFF */
#define PIMG_OFF_FW_VERSION    0x08u /* u32 */
#define PIMG_OFF_BODY_SIZE     0x0Cu /* u32 bytes from base + 0x100 */
#define PIMG_OFF_BODY_CRC      0x10u /* u32 CRC-32 (zlib) of the body */
#define PIMG_OFF_LINK_ADDR     0x14u /* u32 vector table address = base + 0x100 */
#define PIMG_OFF_BUILD_TIME    0x18u /* u32 unix seconds */
#define PIMG_OFF_BUILD_ID      0x1Cu /* 16 bytes, e.g. git hash prefix, zero padded */
#define PIMG_OFF_HEADER_CRC    0x2Cu /* u32 CRC-32 of bytes 0x00..0x2B */
#define PIMG_OFF_SEQ           0x40u
#define PIMG_OFF_PENDING       0x44u
#define PIMG_OFF_TRIAL         0x48u
#define PIMG_OFF_CONFIRMED     0x4Cu
#define PIMG_OFF_REJECTED      0x50u
#define PIMG_HEADER_CRC_SPAN   0x2Cu
/* Bytes 0x30..0x3F and 0x54..0xFF are reserved and stay 0xFF. */

typedef struct {
  uint32_t magic;
  uint16_t hdr_version;
  uint8_t slot, flags;
  uint32_t fw_version, body_size, body_crc32, link_address, build_time;
  uint8_t build_id[16];
  uint32_t header_crc32;
  uint32_t seq, pending, trial, confirmed, rejected;
} pimg_header_t;

static inline uint32_t pimg_slot_base(uint8_t slot) { return slot == PIMG_SLOT_B ? PIMG_SLOT_B_BASE : PIMG_SLOT_A_BASE; }
static inline uint8_t pimg_other_slot(uint8_t slot) { return slot == PIMG_SLOT_B ? PIMG_SLOT_A : PIMG_SLOT_B; }

/* CRC-32 (zlib/PNG: reflected poly 0xEDB88320, init and final XOR 0xFFFFFFFF), streamable:
   crc = pimg_crc32(0, a, n); crc = pimg_crc32(crc, b, m); "123456789" -> 0xCBF43926.
   Nibble table: small enough for the bootloader. */
static inline uint32_t pimg_crc32(uint32_t crc, const uint8_t *p, size_t n) {
  static const uint32_t t[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    crc = (crc >> 4) ^ t[crc & 15u];
    crc = (crc >> 4) ^ t[crc & 15u];
  }
  return ~crc;
}

static inline uint32_t pimg_rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline uint16_t pimg_rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

/* Parses a header from 256 bytes at h (no validation). */
static inline void pimg_parse(const uint8_t *h, pimg_header_t *o) {
  o->magic = pimg_rd32(h + PIMG_OFF_MAGIC); o->hdr_version = pimg_rd16(h + PIMG_OFF_HDR_VERSION);
  o->slot = h[PIMG_OFF_SLOT]; o->flags = h[PIMG_OFF_FLAGS];
  o->fw_version = pimg_rd32(h + PIMG_OFF_FW_VERSION); o->body_size = pimg_rd32(h + PIMG_OFF_BODY_SIZE);
  o->body_crc32 = pimg_rd32(h + PIMG_OFF_BODY_CRC); o->link_address = pimg_rd32(h + PIMG_OFF_LINK_ADDR);
  o->build_time = pimg_rd32(h + PIMG_OFF_BUILD_TIME);
  for (int i = 0; i < 16; ++i) o->build_id[i] = h[PIMG_OFF_BUILD_ID + i];
  o->header_crc32 = pimg_rd32(h + PIMG_OFF_HEADER_CRC);
  o->seq = pimg_rd32(h + PIMG_OFF_SEQ); o->pending = pimg_rd32(h + PIMG_OFF_PENDING);
  o->trial = pimg_rd32(h + PIMG_OFF_TRIAL); o->confirmed = pimg_rd32(h + PIMG_OFF_CONFIRMED);
  o->rejected = pimg_rd32(h + PIMG_OFF_REJECTED);
}

/* Static header check for an image meant for `slot` (header CRC, magic, version, slot,
   link address, body size). Does not check the body CRC. */
static inline bool pimg_header_ok(const uint8_t *h, uint8_t slot) {
  pimg_header_t x;
  pimg_parse(h, &x);
  return x.magic == PIMG_MAGIC && x.hdr_version == PIMG_HEADER_VERSION && x.slot == slot &&
         x.link_address == pimg_slot_base(slot) + PIMG_HEADER_SIZE &&
         x.body_size >= 8u && x.body_size <= PIMG_BODY_MAX &&
         pimg_crc32(0, h, PIMG_HEADER_CRC_SPAN) == x.header_crc32;
}

/* Full check: header plus body CRC. `slot_mem` points at the slot base (memory-mapped
   flash on the target, a buffer in tests). */
static inline bool pimg_image_ok(const uint8_t *slot_mem, uint8_t slot) {
  if (!pimg_header_ok(slot_mem, slot)) return false;
  const uint32_t size = pimg_rd32(slot_mem + PIMG_OFF_BODY_SIZE);
  return pimg_crc32(0, slot_mem + PIMG_HEADER_SIZE, size) == pimg_rd32(slot_mem + PIMG_OFF_BODY_CRC);
}

/* State word helpers. A word counts as set only when fully programmed to 0, so a write
   interrupted by power loss leaves the image in its previous (safer) state, except for
   `rejected`, where any cleared bit counts. */
static inline bool pimg_is_set(uint32_t w) { return w == PIMG_SET; }
static inline unsigned pimg_trials_used(uint32_t trial) {
  unsigned n = 0;
  for (unsigned i = 0; i < 8u; ++i) if (!(trial & (1u << i))) ++n;
  return n;
}
/* seq is valid when written (not erased) and not zero. */
static inline bool pimg_seq_valid(uint32_t seq) { return seq != PIMG_ERASED && seq != 0u; }

/* ---- Boot selection (shared by the bootloader and the host tests) -------------------- */
typedef enum {
  PIMG_BOOT_NONE = 0,  /* no bootable image: stay in the bootloader */
  PIMG_BOOT_NORMAL,    /* boot a confirmed image */
  PIMG_BOOT_TRIAL,     /* clear one trial bit of the image, then boot it */
  PIMG_BOOT_FALLBACK   /* no confirmed image left: boot any valid image (non-rejected ones first) */
} pimg_boot_kind_t;

typedef struct {
  pimg_boot_kind_t kind;
  uint8_t slot;
  uint8_t reject_slot;  /* 0xFF, or a slot whose trials are exhausted: mark it rejected first */
} pimg_boot_t;

/* valid[s] = pimg_image_ok() result for slot s; hdr[s] = parsed headers.
   Rules, in order:
   1. A valid, non-rejected, pending, unconfirmed image with fewer than PIMG_MAX_TRIALS
      trials used is booted as a trial (the newest such image by seq if both qualify).
      One with PIMG_MAX_TRIALS used is reported in reject_slot.
   2. Otherwise the valid, non-rejected, confirmed image with the highest valid seq.
   3. Otherwise any valid, non-rejected image (highest seq first, slot A on a tie);
      then any valid image at all.
   Rejected images are never trial-booted again. */
static inline pimg_boot_t pimg_select_boot(const bool valid[2], const pimg_header_t hdr[2]) {
  pimg_boot_t r = {PIMG_BOOT_NONE, 0, 0xFFu};
  int best = -1;
  for (uint8_t s = 0; s < 2; ++s) {
    const pimg_header_t *h = &hdr[s];
    if (!valid[s] || h->rejected != PIMG_ERASED || !pimg_is_set(h->pending) || pimg_is_set(h->confirmed)) continue;
    if (pimg_trials_used(h->trial) >= PIMG_MAX_TRIALS) { r.reject_slot = s; continue; }
    if (best < 0 || (pimg_seq_valid(h->seq) && (!pimg_seq_valid(hdr[best].seq) || h->seq > hdr[best].seq))) best = s;
  }
  if (best >= 0) { r.kind = PIMG_BOOT_TRIAL; r.slot = (uint8_t)best; return r; }
  for (uint8_t s = 0; s < 2; ++s) {
    const pimg_header_t *h = &hdr[s];
    if (!valid[s] || h->rejected != PIMG_ERASED || s == r.reject_slot || !pimg_is_set(h->confirmed)) continue;
    if (best < 0 || (pimg_seq_valid(h->seq) && (!pimg_seq_valid(hdr[best].seq) || h->seq > hdr[best].seq))) best = s;
  }
  if (best >= 0) { r.kind = PIMG_BOOT_NORMAL; r.slot = (uint8_t)best; return r; }
  for (int pass = 0; pass < 2 && best < 0; ++pass) {
    for (uint8_t s = 0; s < 2; ++s) {
      const pimg_header_t *h = &hdr[s];
      if (!valid[s] || (pass == 0 && (h->rejected != PIMG_ERASED || s == r.reject_slot))) continue;
      if (best < 0 || (pimg_seq_valid(h->seq) && (!pimg_seq_valid(hdr[best].seq) || h->seq > hdr[best].seq))) best = s;
    }
  }
  if (best >= 0) { r.kind = PIMG_BOOT_FALLBACK; r.slot = (uint8_t)best; }
  return r;
}

/* ---- Station update bundle ----------------------------------------------------------- */
/* Built by tools/mkimage.py, uploaded through the station's service page and stored raw
   in its "spiffs" partition. Layout: 64-byte bundle header, then image A, then image B,
   each starting on a 16-byte boundary. Each image is header + body exactly as it is
   written to the slot (state words 0xFF). */
#define PBUNDLE_MAGIC          0x4250484Du /* "MHPB" */
#define PBUNDLE_VERSION        1u
#define PBUNDLE_HEADER_SIZE    64u
#define PBUNDLE_OFF_MAGIC      0x00u /* u32 */
#define PBUNDLE_OFF_VERSION    0x04u /* u16 */
#define PBUNDLE_OFF_COUNT      0x06u /* u16 = 2 */
#define PBUNDLE_OFF_FW_VERSION 0x08u /* u32, same in both images */
#define PBUNDLE_OFF_IMG_OFFSET 0x0Cu /* u32[2] from the bundle start, slot A then slot B */
#define PBUNDLE_OFF_IMG_SIZE   0x14u /* u32[2] = PIMG_HEADER_SIZE + body_size */
#define PBUNDLE_OFF_IMG_CRC    0x1Cu /* u32[2] CRC-32 of each whole image */
#define PBUNDLE_OFF_HEADER_CRC 0x3Cu /* u32 CRC-32 of bytes 0x00..0x3B */
/* Bytes 0x24..0x3B and the padding before image B are reserved: written 0xFF (covered by
   the header CRC), ignored by readers. */
#define PBUNDLE_MAX_SIZE       (PBUNDLE_HEADER_SIZE + 2u * PIMG_SLOT_SIZE)

typedef struct {
  uint32_t fw_version;
  uint32_t offset[2], size[2], crc32[2];
} pbundle_info_t;

/* Checks the bundle header and both image headers (slot, link address, body size,
   image size); image CRCs are checked by pbundle_images_ok. */
static inline bool pbundle_parse(const uint8_t *b, size_t n, pbundle_info_t *o) {
  if (n < PBUNDLE_HEADER_SIZE || pimg_rd32(b + PBUNDLE_OFF_MAGIC) != PBUNDLE_MAGIC ||
      pimg_rd16(b + PBUNDLE_OFF_VERSION) != PBUNDLE_VERSION || pimg_rd16(b + PBUNDLE_OFF_COUNT) != 2u ||
      pimg_crc32(0, b, PBUNDLE_OFF_HEADER_CRC) != pimg_rd32(b + PBUNDLE_OFF_HEADER_CRC)) return false;
  o->fw_version = pimg_rd32(b + PBUNDLE_OFF_FW_VERSION);
  for (uint8_t s = 0; s < 2; ++s) {
    o->offset[s] = pimg_rd32(b + PBUNDLE_OFF_IMG_OFFSET + 4u * s);
    o->size[s] = pimg_rd32(b + PBUNDLE_OFF_IMG_SIZE + 4u * s);
    o->crc32[s] = pimg_rd32(b + PBUNDLE_OFF_IMG_CRC + 4u * s);
    if (o->offset[s] < PBUNDLE_HEADER_SIZE || (o->offset[s] & 15u) || o->size[s] < PIMG_HEADER_SIZE + 8u ||
        o->size[s] > PIMG_SLOT_SIZE || o->offset[s] > n || o->size[s] > n - o->offset[s]) return false;
    const uint8_t *h = b + o->offset[s];
    if (!pimg_header_ok(h, s) || pimg_rd32(h + PIMG_OFF_BODY_SIZE) + PIMG_HEADER_SIZE != o->size[s] ||
        pimg_rd32(h + PIMG_OFF_FW_VERSION) != o->fw_version) return false;
  }
  return true;
}
static inline bool pbundle_images_ok(const uint8_t *b, const pbundle_info_t *o) {
  for (uint8_t s = 0; s < 2; ++s) {
    if (pimg_crc32(0, b + o->offset[s], o->size[s]) != o->crc32[s]) return false;
    if (!pimg_image_ok(b + o->offset[s], s)) return false;
  }
  return true;
}

#ifdef __cplusplus
}
#endif
#endif /* PROBE_IMAGE_FORMAT_H */

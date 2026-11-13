// Host harness for firmware/station/ProbeImageFormat.h (boot selection, image and header
// checks, station update bundle) and the link CRC, driven by tests/verify_probe_image.py.
// Python writes headers, images and bundles into buf through the exported memory.
#include "LinkProtocol.h"
#include "ProbeImageFormat.h"

extern "C" {
void *memset(void *d, int v, size_t n) { unsigned char *p = (unsigned char *)d; while (n--) *p++ = (unsigned char)v; return d; }
void *memcpy(void *d, const void *s, size_t n) {
  unsigned char *p = (unsigned char *)d; const unsigned char *q = (const unsigned char *)s;
  while (n--) *p++ = *q++;
  return d;
}
}

static uint8_t buf[PBUNDLE_MAX_SIZE + 4096];
static pbundle_info_t info;
static pimg_header_t parsed;

extern "C" {
unsigned buf_ptr() { return (unsigned)(uintptr_t)buf; }
unsigned buf_size() { return sizeof buf; }
unsigned crc32(unsigned crc, unsigned off, unsigned n) { return pimg_crc32(crc, buf + off, n); }
unsigned crc16(unsigned off, unsigned n) { return link_crc16(buf + off, n); }
unsigned header_ok(unsigned off, unsigned slot) { return pimg_header_ok(buf + off, (uint8_t)slot); }
unsigned image_ok(unsigned off, unsigned slot) { return pimg_image_ok(buf + off, (uint8_t)slot); }
// pimg_parse of the header at buf + off; field i in pimg_header_t order (build_id as 4 words).
unsigned parse_field(unsigned off, unsigned i) {
  pimg_parse(buf + off, &parsed);
  const pimg_header_t &h = parsed;
  const uint8_t *id = h.build_id;
  const unsigned v[] = {h.magic, h.hdr_version, h.slot, h.flags, h.fw_version, h.body_size, h.body_crc32,
                        h.link_address, h.build_time, pimg_rd32(id), pimg_rd32(id + 4), pimg_rd32(id + 8),
                        pimg_rd32(id + 12), h.header_crc32, h.seq, h.pending, h.trial, h.confirmed, h.rejected};
  return i < sizeof v / sizeof v[0] ? v[i] : 0xDEADBEEFu;
}
// Headers for slot A at buf[0] and slot B at buf[256]; valid flags from the caller.
// Returns kind | slot << 8 | reject_slot << 16.
unsigned select(unsigned valid_a, unsigned valid_b) {
  pimg_header_t h[2];
  pimg_parse(buf, &h[0]);
  pimg_parse(buf + PIMG_HEADER_SIZE, &h[1]);
  const bool valid[2] = {valid_a != 0, valid_b != 0};
  const pimg_boot_t r = pimg_select_boot(valid, h);
  return (unsigned)r.kind | (unsigned)r.slot << 8 | (unsigned)r.reject_slot << 16;
}
unsigned trials_used(unsigned w) { return pimg_trials_used(w); }
unsigned seq_valid(unsigned w) { return pimg_seq_valid(w); }
unsigned is_set(unsigned w) { return pimg_is_set(w); }
unsigned other_slot(unsigned s) { return pimg_other_slot((uint8_t)s); }
unsigned slot_base(unsigned s) { return pimg_slot_base((uint8_t)s); }
unsigned bundle_parse(unsigned n) { return pbundle_parse(buf, n, &info); }
unsigned bundle_field(unsigned i) {
  const unsigned v[] = {info.fw_version, info.offset[0], info.offset[1], info.size[0], info.size[1], info.crc32[0], info.crc32[1]};
  return i < 7 ? v[i] : 0;
}
unsigned bundle_images_ok() { return pbundle_images_ok(buf, &info); }
}

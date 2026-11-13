// C validators from firmware/station/ProbeImageFormat.h, exported for tests/verify_mkimage.py.
// The test writes a file into buf() and calls the same functions the station (bundle upload)
// and the bootloader (slot check, boot selection) use.
#define pbundle_parse impl_pbundle_parse
#define pbundle_images_ok impl_pbundle_images_ok
#define pimg_image_ok impl_pimg_image_ok
#define pimg_header_ok impl_pimg_header_ok
#include "ProbeImageFormat.h"
#undef pbundle_parse
#undef pbundle_images_ok
#undef pimg_image_ok
#undef pimg_header_ok

static uint8_t data[PIMG_FLASH_SIZE];  // large enough for a bundle and a whole flash image
static pbundle_info_t info;
static bool info_ok;

extern "C" {
unsigned buf() { return (unsigned)(uintptr_t)data; }
unsigned buf_size() { return sizeof data; }
unsigned pbundle_parse(unsigned n) { info_ok = impl_pbundle_parse(data, n, &info); return info_ok; }
// 0 fw_version, 1/2 offset A/B, 3/4 size A/B, 5/6 crc A/B (after a successful parse)
unsigned bundle_info(unsigned i) {
  const uint32_t v[7] = {info.fw_version, info.offset[0], info.offset[1], info.size[0], info.size[1], info.crc32[0], info.crc32[1]};
  return i < 7 ? v[i] : 0;
}
unsigned pbundle_images_ok() { return info_ok && impl_pbundle_images_ok(data, &info); }
unsigned pimg_header_ok(unsigned off, unsigned slot) { return impl_pimg_header_ok(data + off, (uint8_t)slot); }
unsigned pimg_image_ok(unsigned off, unsigned slot) { return impl_pimg_image_ok(data + off, (uint8_t)slot); }
unsigned crc32(unsigned off, unsigned n) { return pimg_crc32(0, data + off, n); }
// buf() holds a whole flash image (address 0 = offset 0): validate both slots like the
// bootloader and return kind | slot << 8 | reject_slot << 16.
unsigned select_boot() {
  bool valid[2];
  pimg_header_t hdr[2];
  for (uint8_t s = 0; s < 2; ++s) {
    const uint8_t *m = data + pimg_slot_base(s);
    pimg_parse(m, &hdr[s]);
    valid[s] = impl_pimg_image_ok(m, s);
  }
  const pimg_boot_t r = pimg_select_boot(valid, hdr);
  return (unsigned)r.kind | (unsigned)r.slot << 8 | (unsigned)r.reject_slot << 16;
}
}

// Station link logic (firmware/station/StationLink.h, also its pairing save order), output
// mapping, probe bundle storage and the web upload's request state (ProbeBundleStore.h),
// driven by tests/verify_station_link.py with frames built in Python.
#include "StationLink.h"
#include "MachineOutputs.h"
#include "ProbeBundleStore.h"

// Exports added after the list in scripts/test.py are named here.
#ifdef __wasm__
#define EXPORT(name) __attribute__((export_name(#name)))
#else
#define EXPORT(name)
#endif

extern "C" {
void *memset(void *dst, int value, size_t n) {
  auto *p = static_cast<unsigned char *>(dst);
  for (size_t i = 0; i < n; ++i) p[i] = (unsigned char)value;
  return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
  auto *d = static_cast<unsigned char *>(dst);
  auto *s = static_cast<const unsigned char *>(src);
  for (size_t i = 0; i < n; ++i) d[i] = s[i];
  return dst;
}
}

// NOR flash model of the 192 KiB bundle partition: erase sets 0xFF, programming can only
// clear bits; programming a bit that is not erased is counted as an error.
struct FakeFlash {
  static constexpr uint32_t SIZE = 0x30000;
  uint8_t mem[SIZE];
  uint32_t erases = 0, badWrites = 0, badErases = 0;
  bool mapped = false;
  size_t size() const { return SIZE; }
  bool erase(uint32_t off, uint32_t len) {
    if (off % 4096 || len % 4096 || off + len > SIZE) { ++badErases; return false; }
    for (uint32_t i = 0; i < len; ++i) mem[off + i] = 0xFF;
    ++erases;
    return true;
  }
  bool write(uint32_t off, const uint8_t *d, size_t n) {
    if (off + n > SIZE) return false;
    for (size_t i = 0; i < n; ++i) {
      if ((mem[off + i] & d[i]) != d[i]) ++badWrites;
      mem[off + i] &= d[i];
    }
    return true;
  }
  const uint8_t *map() { mapped = true; return mem; }
  void unmap() { mapped = false; }
};

static StationLink::Link link;
static uint8_t rxBuf[256], txBuf[LINK_FRAME_MAX], lineBuf[256];
static uint8_t bundleBuf[PBUNDLE_MAX_SIZE + 8192];
static FakeFlash flash;
static ProbeBundleStore<FakeFlash> store(flash);
static uint32_t parsedArg = 0, lastReplyBy = 0;

static unsigned copyAction(const StationLink::Action &a) {
  if (a.kind != StationLink::TRANSMIT) return 0;
  for (unsigned i = 0; i < a.len; ++i) txBuf[i] = a.frame[i];
  lastReplyBy = a.replyBy;
  return a.len;
}

extern "C" {
unsigned rx() { return unsigned(reinterpret_cast<uintptr_t>(rxBuf)); }
unsigned tx() { return unsigned(reinterpret_cast<uintptr_t>(txBuf)); }
unsigned line() { return unsigned(reinterpret_cast<uintptr_t>(lineBuf)); }
unsigned bundle() { return unsigned(reinterpret_cast<uintptr_t>(bundleBuf)); }
unsigned flashMem() { return unsigned(reinterpret_cast<uintptr_t>(flash.mem)); }

void init() { link.begin(); }
void pair(unsigned paired, unsigned id) { link.setPairing(paired, id); }
void suspend(unsigned on) { link.setSuspended(on); }
EXPORT(service) void service(unsigned on) { link.setService(on != 0); }
void latency(unsigned on, unsigned budget) { link.setLatency(on, budget); }
unsigned feed(unsigned n, unsigned endUs, int rssi) { return copyAction(link.feed(n ? rxBuf : nullptr, n, endUs, int8_t(rssi))); }
unsigned poll(unsigned now) { return copyAction(link.poll(now)); }
void sync(unsigned now) { link.sync(now); }
void txDone(unsigned now) { link.txDone(now); }
unsigned ready(unsigned now) { return link.ready(now); }
unsigned linked(unsigned now) { return link.linked(now); }
unsigned contact(unsigned now) { return link.contact(now); }
// Bit 0 READY; bit 1 probe loop closed; bit 2 logical trip.
unsigned outputs(unsigned now) {
  const auto out = MachineOutputs::levels(link.ready(now), link.contact(now));
  return out.ready | (out.loopClosed << 1) | (out.trip << 2);
}
unsigned deadline(unsigned now) { return link.nextDeadline(now); }
EXPORT(state) unsigned state(unsigned now) { return link.state(now); }
EXPORT(lateLeft) unsigned lateLeft(unsigned now) { return link.lateLeftUs(now); }
// Late-trip error limits (Config::lateUs, 0 = off; Config::lateHoldUs).
EXPORT(lateCfg) void lateCfg(unsigned us, unsigned holdUs) { link.cfg.lateUs = us; link.cfg.lateHoldUs = holdUs; }
EXPORT(replyBy) unsigned replyBy() { return lastReplyBy; }
unsigned command(unsigned code, unsigned arg) { return link.apply(StationLink::Command(code), arg); }
unsigned parse() { return StationLink::parseCommand(reinterpret_cast<const char *>(lineBuf), parsedArg); }
unsigned arg() { return parsedArg; }
unsigned setBundle(unsigned n) {
  pbundle_info_t info;
  if (!StationLink::validateBundle(bundleBuf, n, info)) return 0;
  link.setBundle(bundleBuf, info);
  return 1;
}
void clearBundle() { link.clearBundle(); }

unsigned storeBegin() { return store.begin(); }
unsigned storeWrite(unsigned offset, unsigned n) { return store.write(bundleBuf + offset, n); }
unsigned storeFinish() {
  pbundle_info_t info;
  const uint8_t *b = store.finish(info);
  return b == flash.mem ? info.fw_version : 0;
}
unsigned storeLoad() {
  pbundle_info_t info;
  const uint8_t *b = store.load(info);
  return b == flash.mem ? info.fw_version : 0;
}
void storeAbort() { store.abort(); }
unsigned flashStat(unsigned k) {
  switch (k) {
    case 0: return flash.erases;
    case 1: return flash.badWrites;
    case 2: return flash.badErases;
    case 3: return flash.mapped;
    case 4: return store.busy();
    default: return 0xDEAD;
  }
}
void flashReset() { flash.erases = flash.badWrites = flash.badErases = 0; }

// ---- Pairing save (StationLink::savePairing) over an NVS model --------------------------------
// Keys "id" (u32) and "paired" (bool). From write number failAt on (1 = the first) every write
// fails: power lost in the middle of the save.
static struct { bool paired; uint32_t id; unsigned writes, failAt, badKeys; } nvs;
static StationLink::Link restored;
EXPORT(nvsInit) void nvsInit(unsigned paired, unsigned id, unsigned failAt) { nvs = {paired != 0, id, 0, failAt, 0}; }
EXPORT(nvsSave) unsigned nvsSave(unsigned paired, unsigned id) {
  return StationLink::savePairing([](const char *key, uint32_t v, bool isBool) {
    ++nvs.writes;
    if (nvs.failAt && nvs.writes >= nvs.failAt) return false;
    if (isBool && StationLink::sameText(key, "paired")) nvs.paired = v != 0;
    else if (!isBool && StationLink::sameText(key, "id")) nvs.id = v;
    else { ++nvs.badKeys; return false; }
    return true;
  }, paired != 0, id);
}
// 0 stored paired, 1 stored id, 2 writes tried, 3 bad keys, 4 / 5 the pairing the station
// restores from it at boot (loadLinkSettings: Link::setPairing).
EXPORT(nvsStat) unsigned nvsStat(unsigned k) {
  restored.begin();
  restored.setPairing(nvs.paired, nvs.id);
  switch (k) {
    case 0: return nvs.paired; case 1: return nvs.id; case 2: return nvs.writes; case 3: return nvs.badKeys;
    case 4: return restored.paired; case 5: return restored.pairedId;
    default: return 0xDEAD;
  }
}

// ---- Web upload request state (BundleUpload, used by ServiceWeb.h /probe-bundle) ----------------
static BundleUpload upload;
// op: 0 clear, 1 start(arg = allowed), 2 begun(arg = ok), 3 writing, 4 wrote(arg = ok),
// 5 ended(arg = total bytes), 6 aborted, 7 complete, 8 state bits (started, uploaded, failed,
// touched), 9 failure text into lineBuf (returns its length).
EXPORT(upl) unsigned upl(unsigned op, unsigned arg) {
  switch (op) {
    case 0: upload.clear(); return 0;
    case 1: return upload.start(arg != 0);
    case 2: upload.begun(arg != 0); return 0;
    case 3: return upload.writing();
    case 4: upload.wrote(arg != 0); return 0;
    case 5: upload.ended(arg); return 0;
    case 6: return upload.aborted();
    case 7: return upload.complete();
    case 8: return unsigned(upload.started) | unsigned(upload.uploaded) << 1 | unsigned(upload.failed) << 2 |
                   unsigned(upload.touched) << 3;
    case 9: {
      const char *t = upload.failureText();
      unsigned n = 0;
      while (t[n] && n + 1 < sizeof(lineBuf)) { lineBuf[n] = uint8_t(t[n]); ++n; }
      lineBuf[n] = 0;
      return n;
    }
    default: return 0xDEAD;
  }
}

// Touch statistics (StationLink::TouchStats): 0-4 bins, 5 shortest, 6 total, 7 generation.
EXPORT(touch) unsigned touch(unsigned k) {
  const auto &t = link.touches;
  if (k < StationLink::TouchStats::BINS) return t.bins[k];
  switch (k) {
    case 5: return t.shortestMs; case 6: return t.total(); case 7: return link.touchGeneration;
    default: return 0xDEAD;
  }
}
// As loaded from NVS at boot (Link::setTouchStats): bins[0] = n, the other bins 1 each.
EXPORT(touchRestore) void touchRestore(unsigned n, unsigned shortest, unsigned magic) {
  StationLink::TouchStats t;
  t.magic = magic; t.bins[0] = n; t.shortestMs = uint16_t(shortest);
  for (unsigned i = 1; i < StationLink::TouchStats::BINS; ++i) t.bins[i] = 1;
  link.setTouchStats(t);
}

// Indices mirrored in verify_station_link.py (STAT).
unsigned stat(unsigned k) {
  const auto &s = link.stats;
  const auto &p = link.probe;
  switch (k) {
    case 0: return s.framesOk; case 1: return s.framesBad; case 2: return s.foreign; case 3: return s.wakes;
    case 4: return s.acks; case 5: return s.sleeps; case 6: return s.offers; case 7: return s.otaData;
    case 8: return s.aborts; case 9: return s.closures; case 10: return s.losses; case 11: return s.txTimeouts;
    case 12: return s.lateTrips; case 13: return s.updatesOk; case 14: return s.updatesFailed;
    case 15: return s.serviceHolds; case 16: return s.lateErrors; case 17: return s.firstLost;
    case 53: return link.lastTripBurst;
    case 20: return link.paired; case 21: return link.pairedId; case 22: return link.pairGeneration;
    case 23: return link.waking(); case 24: return link.sleepMode; case 25: return link.hold;
    case 26: return link.suspended; case 27: return link.armed; case 28: return link.otaState;
    case 29: return link.otaStatus; case 30: return link.otaOffset; case 31: return link.otaSize;
    case 32: return link.otaSlot; case 33: return link.lastLatencyUs; case 34: return link.lastReplyQuiet;
    case 35: return link.txBusy(); case 36: return link.hasBundle(); case 37: return link.bundleVersion();
    case 38: return link.cfg.fixedLatency; case 39: return link.cfg.latencyBudgetUs;
    case 40: return p.versionKnown; case 41: return p.fwVersion; case 42: return p.flags; case 43: return p.trigCount;
    case 44: return p.batteryMv; case 45: return unsigned(int(p.rssi)); case 46: return unsigned(int(p.probeRssi));
    case 47: return p.proto; case 48: return p.resetReason;
    case 49: return link.service; case 50: return link.serviceHeldUs();
    case 51: return link.lateError; case 52: return link.lateTripUs;
    default: return 0xDEADBEEFu;
  }
}
}

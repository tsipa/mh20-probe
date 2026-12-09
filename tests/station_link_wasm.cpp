// Station link logic (firmware/station/StationLink.h, also its pairing save order), output
// mapping, probe bundle storage, the web upload's request state (ProbeBundleStore.h) and the
// operator text of the probe parameters (ProbeParamText.h: `probe config`, command replies,
// event lines, the /status JSON), driven by tests/verify_station_link.py with frames built in
// Python.
#include "StationLink.h"
#include "MachineOutputs.h"
#include "ProbeBundleStore.h"
#include "ProbeParamText.h"
#include "LinkStatsText.h"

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
// The formatting ProbeParamText.h uses (tests/wasm_libc/stdio.h): flags '-' and '0', a width
// (digits or '*'), a string precision ('.' digits or '*'), the length 'l' and the conversions
// d i u x X s c %. Like C99 it returns the length the whole output would have and always
// terminates the buffer (n > 0); an unknown conversion returns -1.
int vsnprintf(char *buf, size_t n, const char *fmt, va_list ap) {
  size_t len = 0;
  auto put = [&](char c) { if (len + 1 < n) buf[len] = c; ++len; };
  for (; *fmt; ++fmt) {
    if (*fmt != '%') { put(*fmt); continue; }
    ++fmt;
    bool left = false, zero = false;
    for (;; ++fmt) {
      if (*fmt == '-') left = true;
      else if (*fmt == '0') zero = true;
      else break;
    }
    int width = 0;
    if (*fmt == '*') { width = va_arg(ap, int); ++fmt; if (width < 0) { left = true; width = -width; } }
    else while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (*fmt++ - '0');
    int prec = -1;
    if (*fmt == '.') {
      ++fmt; prec = 0;
      if (*fmt == '*') { prec = va_arg(ap, int); ++fmt; }
      else while (*fmt >= '0' && *fmt <= '9') prec = prec * 10 + (*fmt++ - '0');
    }
    bool lng = false;
    while (*fmt == 'l') { lng = true; ++fmt; }
    char digits[24];
    const char *s = digits;
    int sl = 0;
    bool neg = false, num = true;
    switch (*fmt) {
      case 'd': case 'i': case 'u': case 'x': case 'X': {
        unsigned long v;
        if (*fmt == 'd' || *fmt == 'i') {
          const long sv = lng ? va_arg(ap, long) : va_arg(ap, int);
          neg = sv < 0;
          v = neg ? 0ul - static_cast<unsigned long>(sv) : static_cast<unsigned long>(sv);
        } else {
          v = lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned);
        }
        const unsigned base = *fmt == 'x' || *fmt == 'X' ? 16u : 10u;
        const char *set = *fmt == 'x' ? "0123456789abcdef" : "0123456789ABCDEF";
        char rev[24];
        int k = 0;
        do { rev[k++] = set[v % base]; v /= base; } while (v);
        while (k) digits[sl++] = rev[--k];
        break;
      }
      case 's': {
        s = va_arg(ap, const char *);
        if (!s) s = "(null)";
        while (s[sl] && (prec < 0 || sl < prec)) ++sl;
        num = false;
        break;
      }
      case 'c': digits[0] = char(va_arg(ap, int)); sl = 1; num = false; break;
      case '%': digits[0] = '%'; sl = 1; num = false; break;
      default:
        if (n) buf[len < n ? len : n - 1] = 0;
        return -1;
    }
    const int body = sl + (neg ? 1 : 0);
    const int pad = width > body ? width - body : 0;
    if (!left && !(zero && num)) for (int i = 0; i < pad; ++i) put(' ');
    if (neg) put('-');
    if (!left && zero && num) for (int i = 0; i < pad; ++i) put('0');
    for (int i = 0; i < sl; ++i) put(s[i]);
    if (left) for (int i = 0; i < pad; ++i) put(' ');
  }
  if (n) buf[len < n ? len : n - 1] = 0;
  return int(len);
}
int snprintf(char *buf, size_t n, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  const int r = vsnprintf(buf, n, fmt, ap);
  va_end(ap);
  return r;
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

// ---- Remote parameters and directives (protocol 4) ----------------------------------------------
EXPORT(directives) void directives(unsigned on) { link.cfg.directives = on != 0; }
EXPORT(cfgSet) unsigned cfgSet(unsigned field, unsigned v) {
  return link.apply(StationLink::CMD_CONFIG_SET, field << 16 | (v & 0xFFFFu));
}
EXPORT(cfgDefault) unsigned cfgDefault(unsigned field) { return link.apply(StationLink::CMD_CONFIG_DEFAULT, field); }
EXPORT(cfgRetry) unsigned cfgRetry() { return link.apply(StationLink::CMD_CONFIG_RETRY, 0); }
// 0 paramState, 1 target, 2 mark, 3 markField, 4 sends, 5 desiredId, 6 restartStrikes, 7 watchId,
// 8 overrideStrikes, 9 suspect, 10 cfgGeneration, 11 eventGeneration, 12 matched, 13 tailKnown,
// 14 oldKnown, 15 queries, 16 nextId, 17 inflight.on, 18 inflight.id, 19 inflight.op, 20 lastSentId,
// 21 lastEvent.kind, 22 lastEvent.state, 23 lastEvent.op, 24 setupHold, 25 paramMatch,
// 26 desired gen (block[1]), 27 idSeeded, 28 lastEvent.result.
EXPORT(paramInfo) unsigned paramInfo(unsigned k) {
  const auto &p = link.ps;
  switch (k) {
    case 0: return link.paramState(); case 1: return link.target(); case 2: return p.mark; case 3: return p.markField;
    case 4: return p.sends; case 5: return link.desiredId; case 6: return p.restartStrikes; case 7: return p.watchId;
    case 8: return p.overrideStrikes; case 9: return p.suspect; case 10: return link.cfgGeneration;
    case 11: return link.eventGeneration; case 12: return p.matched; case 13: return link.probe.tailKnown;
    case 14: return link.probe.oldKnown; case 15: return link.probe.queries; case 16: return link.nextId;
    case 17: return link.inflight.on; case 18: return link.inflight.id; case 19: return link.inflight.op;
    case 20: return p.lastSentId; case 21: return link.lastEvent.kind; case 22: return link.lastEvent.state;
    case 23: return link.lastEvent.op; case 24: return link.setupHold(); case 25: return link.paramMatch();
    case 26: return link.desired.block[1]; case 27: return link.idSeeded; case 28: return link.lastEvent.result;
    case 29: return link.lastEvent.value; case 30: return link.lastEvent.det; case 31: return link.lastEvent.id;
    default: return 0xDEADBEEFu;
  }
}
// ---- DC/DC on the probe (protocol 6) -------------------------------------------------------------------
EXPORT(dcdcCfg) void dcdcCfg(unsigned on) { link.cfg.dcdc = on != 0; }
EXPORT(dcdcBoot) void dcdcBoot(unsigned n) { link.setDcdcBoot(n); }
// Indices mirrored in verify_station_link.py (DC).
EXPORT(dcdcInfo) unsigned dcdcInfo(unsigned k) {
  const auto &d = link.dcdc;
  const auto &r = d.rec;
  const auto &b = link.probe.dcdc;
  const unsigned v[] = {d.phase, d.id, d.lease, d.keep, d.slept, d.offWanted, d.leaseOff, d.sessionPushed, d.autoTries,
                        d.retryTimer, d.restartCheck, d.recInvalid, d.failKind, d.failReason, d.recGeneration, r.probeId, r.id,
                        r.mode, r.lease, r.outcome, r.reason, r.flags, r.startBoot, r.onS, r.startS, link.probe.dcdcKnown,
                        b.state, b.wait, b.close, b.refusal, b.attempt, b.flags, b.src, b.left, b.dry, b.on_s, d.autoSlot,
                        unsigned(link.upUs / 1000000u), link.dcdcFailed(), link.dcdcAuto(), link.dcdcSendable(), d.failSrc,
                        d.failId, d.failOnS, d.onS, d.wasOnInWindow, d.evidenceKey, d.boot};
  return k < sizeof v / sizeof v[0] ? v[k] : 0xDEADBEEFu;
}
// The record as the sketch stores it (24 bytes into lineBuf), and restored from it at boot (setDcdcRecord: valid?).
EXPORT(dcdcBlob) unsigned dcdcBlob() {
  const uint8_t *p = reinterpret_cast<const uint8_t *>(&link.dcdc.rec);
  for (unsigned i = 0; i < sizeof(StationLink::DcdcRecord); ++i) lineBuf[i] = p[i];
  return sizeof(StationLink::DcdcRecord);
}
EXPORT(dcdcLoad) unsigned dcdcLoad(unsigned n) {
  if (n != sizeof(StationLink::DcdcRecord)) return 2;  // station.ino checks getBytesLength() the same way
  StationLink::DcdcRecord r;
  uint8_t *p = reinterpret_cast<uint8_t *>(&r);
  for (unsigned i = 0; i < n; ++i) p[i] = lineBuf[i];
  return link.setDcdcRecord(r);
}
// link_append_dcdc() on the frame in rxBuf; returns the new size.
EXPORT(appendDcdc) unsigned appendDcdc(unsigned state, unsigned wait, unsigned close, unsigned refusal, unsigned attempt,
                                       unsigned flags, unsigned src, unsigned left, unsigned dry, unsigned onS) {
  link_dcdc_t d;
  d.state = uint8_t(state); d.wait = uint8_t(wait); d.close = uint8_t(close); d.refusal = uint8_t(refusal);
  d.attempt = uint8_t(attempt); d.flags = uint8_t(flags); d.src = uint8_t(src); d.left = uint8_t(left); d.dry = dry != 0;
  d.on_s = uint16_t(onS);
  return unsigned(link_append_dcdc(rxBuf, &d));
}
// link_decode() of rxBuf[0..n): k 0 ok | has_tail << 1 | has_rxq << 2 | has_dcdc << 3; 1..10 the DC/DC block (state,
// wait, close, refusal, attempt, flags, src, left, dry, on_s); 11 the RX quality block's layout, 12 its win.
static link_msg_t dec6;
static bool dec6Ok;
EXPORT(decodeDcdc) unsigned decodeDcdc(unsigned n, unsigned k) {
  if (k == 0) {
    dec6Ok = link_decode(rxBuf, n, &dec6);
    return unsigned(dec6Ok) | unsigned(dec6Ok && dec6.has_tail) << 1 | unsigned(dec6Ok && dec6.has_rxq) << 2 |
           unsigned(dec6Ok && dec6.has_dcdc) << 3;
  }
  const auto &d = dec6.dcdc;
  const unsigned v[] = {0, d.state, d.wait, d.close, d.refusal, d.attempt, d.flags, d.src, d.left, d.dry, d.on_s, dec6.rxq.layout,
                        dec6.rxq.win};
  return k < sizeof v / sizeof v[0] ? v[k] : 0xDEADBEEFu;
}
// The desired set as the sketch stores it (28 bytes into lineBuf), and restored from it at boot.
EXPORT(desiredBlob) unsigned desiredBlob() {
  const uint8_t *p = reinterpret_cast<const uint8_t *>(&link.desired);
  for (unsigned i = 0; i < sizeof(StationLink::DesiredConfig); ++i) lineBuf[i] = p[i];
  return sizeof(StationLink::DesiredConfig);
}
EXPORT(desiredLoad) unsigned desiredLoad(unsigned n) {
  if (n != sizeof(StationLink::DesiredConfig)) return 0;  // station.ino checks getBytesLength() the same way
  StationLink::DesiredConfig d;
  uint8_t *p = reinterpret_cast<uint8_t *>(&d);
  for (unsigned i = 0; i < n; ++i) p[i] = lineBuf[i];
  link.setDesired(d);
  return d.valid();
}
EXPORT(desiredValue) unsigned desiredValue(unsigned i) { return link.desired.value(i); }
// op 3 RESET, 4 AWAKE, 5 SIM, 6 DCDC. k: 0 state, 1 id, 2 tries, 3 result, 4 det, 5 arg, 6 untilUs, 7 issuedUs, 8 stamped,
// 9 args (LE), 10 nargs.
EXPORT(slotInfo) unsigned slotInfo(unsigned op, unsigned k) {
  if (op < LINK_D_RESET || op > LINK_D_DCDC) return 0xDEADBEEFu;
  const auto &s = link.slot[op - LINK_D_RESET];
  const unsigned v[] = {s.state, s.id, s.tries, s.result, s.det, s.arg, s.untilUs, s.issuedUs, s.stamped,
                        unsigned(s.args[0] | s.args[1] << 8 | s.args[2] << 16 | unsigned(s.args[3]) << 24), s.nargs};
  return k < sizeof v / sizeof v[0] ? v[k] : 0xDEADBEEFu;
}
EXPORT(setupReason) unsigned setupReason() { return link.setupReason(); }
EXPORT(awakeLeft) unsigned awakeLeft(unsigned now) { return link.awakeLeftUs(now); }
// The last parse(): 0 error, 1 field, 2 value, 3 token offset in lineBuf (0xFFFF: none).
static StationLink::ParsedCommand parsed2;
EXPORT(parse2) unsigned parse2(unsigned k) {
  if (k == 9) { parsed2 = StationLink::parse(reinterpret_cast<const char *>(lineBuf)); return parsed2.cmd; }
  switch (k) {
    case 0: return parsed2.error; case 1: return parsed2.field; case 2: return parsed2.value;
    case 3: return parsed2.token ? unsigned(reinterpret_cast<const uint8_t *>(parsed2.token) - lineBuf) : 0xFFFFu;
    case 4: return parsed2.arg;
    default: return 0xDEADBEEFu;
  }
}
// The shared header's tail helpers: appends tail fields to the frame in rxBuf (link_append_tail),
// returns the new size; decodes the frame in rxBuf: 0 ok, 1 has_tail, 2 layout, 3 cfg_id,
// 4 cfg_state, 5 pflags, 6 dir_id, 7 dir_res, 8 dir_det, 9 type, 10 directive dir_id, 11 op,
// 12 len, 13 data offset in the frame.
EXPORT(appendTail) unsigned appendTail(unsigned layout, unsigned cfgId, unsigned state, unsigned pflags, unsigned dirWord) {
  const link_tail_t t = {uint8_t(layout), uint16_t(cfgId), uint8_t(state), uint8_t(pflags), uint8_t(dirWord),
                         uint8_t(dirWord >> 8), uint8_t(dirWord >> 16)};
  return unsigned(link_append_tail(rxBuf, &t));
}
static link_msg_t decoded;
static bool decodedOk;
EXPORT(decode) unsigned decode(unsigned n, unsigned k) {
  if (k == 0) decodedOk = link_decode(rxBuf, n, &decoded);
  if (!decodedOk) return 0;
  const auto &t = decoded.tail;
  switch (k) {
    case 0: return 1; case 1: return decoded.has_tail; case 2: return t.layout; case 3: return t.cfg_id;
    case 4: return t.cfg_state; case 5: return t.pflags; case 6: return t.dir_id; case 7: return t.dir_res;
    case 8: return t.dir_det; case 9: return decoded.type; case 10: return decoded.u.directive.dir_id;
    case 11: return decoded.u.directive.op; case 12: return decoded.u.directive.len;
    case 13: return unsigned(decoded.u.directive.data - rxBuf);
    default: return 0xDEADBEEFu;
  }
}

// ---- Operator text (ProbeParamText.h) -------------------------------------------------------------
static char textBuf[4096];
EXPORT(text) unsigned text() { return unsigned(reinterpret_cast<uintptr_t>(textBuf)); }
// Formats into textBuf, at most size bytes like the sketch's buffers (0 = all of textBuf), and
// returns the length. kind: 0 json() (the /status fragment), 1 table() (`probe config`), 2
// eventLine(), 3 statusLine(), 4 configReply() to the line of the last parse2(9) after
// Link::apply() returned a (b = saved), 5 directiveReply() to it (result a), 6 configError() of it,
// 7 the formatter alone: snprintf("[%5u|%-4s|%04X|%.*s|%ld|%c%%]", a, "ab", b, 2, "xyz", -7, 'q'),
// 8 dcdcShow() (`probe dcdc`), 9 dcdcReply() to the last parse2(9) (result a, b = saved), 10 dcdcStatusLine().
EXPORT(paramText) unsigned paramText(unsigned kind, unsigned now, unsigned a, unsigned b, unsigned size) {
  ProbeParamText::Out o(textBuf, size && size <= sizeof textBuf ? size : sizeof textBuf);
  const auto r = StationLink::Result(a);
  switch (kind) {
    case 0: ProbeParamText::json(o, link, now); break;
    case 1: ProbeParamText::table(o, link, now); break;
    case 2: ProbeParamText::eventLine(o, link); break;
    case 3: ProbeParamText::statusLine(o, link, now); break;
    case 4: ProbeParamText::configReply(o, link, now, parsed2, r, b != 0); break;
    case 5: ProbeParamText::directiveReply(o, link, parsed2.cmd, parsed2.arg, r); break;
    case 6: ProbeParamText::configError(o, parsed2); break;
    case 7: return unsigned(snprintf(textBuf, size ? size : sizeof textBuf, "[%5u|%-4s|%04X|%.*s|%ld|%c%%]", a, "ab", b, 2,
                                     "xyz", -7l, 'q'));
    case 8: ProbeParamText::dcdcShow(o, link); break;
    case 9: ProbeParamText::dcdcReply(o, link, parsed2.cmd, parsed2.arg, r, b != 0); break;
    case 10: ProbeParamText::dcdcStatusLine(o, link); break;
    default: return 0xDEADBEEFu;
  }
  return unsigned(o.len);
}

// ---- Link metrics (protocol 5, LinkStatsText.h) ---------------------------------------------------
EXPORT(feedq) unsigned feedq(unsigned n, unsigned endUs, int rssi, unsigned lqi) {
  return copyAction(link.feed(n ? rxBuf : nullptr, n, endUs, int8_t(rssi), uint8_t(lqi)));
}
EXPORT(closeWindow) void closeWindow(unsigned now) { link.closeWindow(now); }
EXPORT(replyDropped) void replyDropped() { link.replyDropped(); }
EXPORT(rxqPeriod) void rxqPeriod(unsigned us) { link.cfg.rxqPeriodUs = us; }
// Indices mirrored in verify_station_link.py (MET).
EXPORT(metric) int metric(unsigned k) {
  const auto &s = link.stats;
  const auto &x = link.lastLoss;
  const auto &y = link.lastRelink;
  const auto &p = link.prx;
  const int v[] = {link.lastFeed, int(s.discarded), int(s.seqLost), int(s.seqJumps), int(s.relinks), int(s.windowsHeard),
                   int(s.replies), int(s.repliesDropped), int(s.rxqPolls), int(s.rxqReports), int(s.gapMaxUs),
                   int(s.probeWin), int(s.probeHeard), int(s.probeSent), int(s.probeOk), int(s.probeBad), int(s.probeSilent),
                   int(s.upLost), int(s.notSent), int(s.downLost), link.rxqWant, p.known, p.baseline, int(p.atUs), int(p.heard),
                   int(p.sent), p.last.rseq, link.probe.lqi, x.known, x.cause, int(x.atUs), x.lastType, x.seq, int(x.frames),
                   int(x.seqLost), int(x.bad), int(x.wakes), y.known, y.type, y.restarted, y.resetReason, int(y.wakes), y.rssi,
                   y.lqi, int(y.atUs), int(link.windowStartUs), x.lqi, x.rssi, int(x.pOk), int(x.pWin)};
  return k < sizeof v / sizeof v[0] ? v[k] : int(0xDEADBEEF);
}
// A window's field: which 0 cur, 1 last. Indices mirrored in verify_station_link.py (WIN).
EXPORT(win) int win(unsigned which, unsigned k) {
  const auto &w = which ? link.last : link.cur;
  const int v[] = {int(w.startUs), int(w.durUs), int(w.frames), int(w.foreign), int(w.bad), int(w.discarded), int(w.seqLost),
                   w.rssiMin, w.rssiMax, int(w.rssiSum), int(w.rssiN), w.lqiBest, w.lqiWorst, int(w.lqiSum), int(w.lqiN),
                   w.badRssiMax, int(w.gapMaxUs), int(w.losses), int(w.relinks), int(w.polls), int(w.reports), int(w.pWin),
                   int(w.pHeard), int(w.pSent), int(w.pOk), int(w.pBad), int(w.pSilent), int(w.pUpLost), int(w.pNotSent),
                   int(w.pDownLost), w.pRssiMin, w.pRssiMax, int(w.pRssiSumW), int(w.pRssiW), w.pBadRssi, w.pGapMax,
                   int(w.pLosses), int(w.pCheckins), int(w.pLinks)};
  return k < sizeof v / sizeof v[0] ? v[k] : int(0xDEADBEEF);
}
// The radio window the text is formatted with (k 99: a fresh one).
static StationLink::RadioWindow rwin;
EXPORT(radioSet) void radioSet(unsigned k, int v) {
  switch (k) {
    case 0: rwin.syncs = uint32_t(v); break; case 1: rwin.txFrames = uint32_t(v); break; case 2: rwin.pkts = uint32_t(v); break;
    case 3: rwin.skips = uint32_t(v); break; case 4: rwin.rxErrors = uint32_t(v); break; case 5: rwin.badId = uint32_t(v); break;
    case 6: rwin.freqMin = int8_t(v); break; case 7: rwin.freqMax = int8_t(v); break; case 8: rwin.freqLast = int8_t(v); break;
    case 9: rwin.freqAny = v != 0; break; case 10: rwin.noiseMin = int8_t(v); break; case 11: rwin.noiseMax = int8_t(v); break;
    case 12: rwin.noiseSum = v; break; case 13: rwin.noiseN = uint32_t(v); break;
    default: rwin = StationLink::RadioWindow(); break;
  }
}
// A bad frame for badFrameLine: rxBuf[0..n), its time, RSSI, LQI and whether it carries the paired id.
static StationLink::BadFrame badf;
EXPORT(badSet) void badSet(unsigned n, unsigned at, int rssi, unsigned lqi, unsigned idMatch) {
  badf = StationLink::BadFrame();
  badf.n = uint8_t(n); badf.atUs = at; badf.rssi = int8_t(rssi); badf.lqi = uint8_t(lqi); badf.idMatch = idMatch != 0;
  for (unsigned i = 0; i < n && i < LINK_FRAME_MAX; ++i) badf.f[i] = rxBuf[i];
}
// LinkStatsText into textBuf (size 0: all of it), returns the length. kind: 0 minuteLine, 1 probeRxLine,
// 2 lossLine (a = the radio's last FREQEST, 1000 = none), 3 relinkLine (a = down ms, < 0 none),
// 4 badFrameLine, 5 statusLines, 6 json.
EXPORT(linkText) unsigned linkText(unsigned kind, unsigned now, unsigned tS, int a, unsigned size) {
  ProbeParamText::Out o(textBuf, size && size <= sizeof textBuf ? size : sizeof textBuf);
  switch (kind) {
    case 0: LinkStatsText::minuteLine(o, link, rwin, tS); break;
    case 1: LinkStatsText::probeRxLine(o, link, rwin, now, tS); break;
    case 2: LinkStatsText::lossLine(o, link, now, tS, a != 1000, int8_t(a)); break;
    case 3: LinkStatsText::relinkLine(o, link, tS, int32_t(a)); break;
    case 4: LinkStatsText::badFrameLine(o, badf, tS); break;
    case 5: LinkStatsText::statusLines(o, link, rwin, now); break;
    case 6: LinkStatsText::json(o, link, rwin, now); break;
    default: return 0xDEADBEEFu;
  }
  return unsigned(o.len);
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
    case 54: return s.directives; case 55: return s.configs; case 56: return s.checkins; case 57: return s.oneWay;
    case 58: return s.queries;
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

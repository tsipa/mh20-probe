// Two service policies, driven by tests/verify_service.py:
//  1. the legacy receiver (firmware/probe_rx/ServicePolicy.h with its pulse decoder, found
//     through the -I firmware/probe_rx of the legacy build): exports reset .. recovery;
//  2. the CC1310 station (firmware/station/ServicePolicy.h, StationService::Policy) together
//     with the real StationLink: the boot window, the service gesture, the idle timer, the
//     service flag in the ACKs and the outputs, exactly as station.ino combines them in
//     loop() and driveLocked(). Exports svc*, named here (the list in scripts/test.py covers
//     only the legacy part).
#include "ServicePolicy.h"
#include "ProbeDecoder.h"
#include "MachineOutputs.h"  // probe_rx copy; levels() is the same in firmware/station
#include "../firmware/station/ServicePolicy.h"
#include "../firmware/station/StationLink.h"

#ifdef __wasm__
#define EXPORT(name) __attribute__((export_name(#name)))
#else
#define EXPORT(name)
#endif

static ServicePolicy policy;
static ProbeDecoder decoder;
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

void reset() { policy=ServicePolicy(); decoder=ProbeDecoder(); }
// Like loop(): edges and poll() are ignored in maintenance; an accepted frame latches the probe.
void edge(unsigned active,unsigned now) {
  if (!policy.maintenance && decoder.edge(active,now)) policy.observeProbe();
}
void poll(unsigned now) {
  if (!policy.maintenance && decoder.poll(now)) policy.observeProbe();
}
unsigned recovery(unsigned ap,unsigned now,unsigned last) { return policy.recoveryAllowed(ap,now,last); }
unsigned network() { return policy.networkAllowed(); }
unsigned update() { return policy.beginUpdate(); }
unsigned outputs(unsigned now) {
  poll(now);
  const auto out=MachineOutputs::levels(decoder.link(now) && policy.outputsAllowed(), decoder.state==ProbeDecoder::Contact);
  return out.ready | (out.loopClosed<<1) | (out.trip<<2);
}
}

// ---- CC1310 station: StationService::Policy + StationLink --------------------------------------
namespace {
constexpr uint32_t PID = 0x1A2B3C4Du;
StationService::Policy svc;
StationLink::Link link;
uint8_t seq = 0;
uint8_t frame[LINK_FRAME_MAX];
}

extern "C" {
// Restart of the station: a fresh policy (boot window) and link, paired with PID.
EXPORT(svcInit) void svcInit() {
  svc = StationService::Policy();
  link.begin();
  link.setPairing(true, PID);
  seq = 0;
}
// A probe frame from PID ending at endUs (type: LINK_T_HELLO / HEARTBEAT / TRIGGERED /
// RELEASED; flags as sent, LINK_F_ACKWIN asks for a reply). A reply is "sent" at once.
// Returns 0 (no reply) or type | body length << 8 | rflags << 16 of the reply (ACK).
EXPORT(svcFrame) unsigned svcFrame(unsigned type, unsigned flags, unsigned trig, unsigned endUs) {
  size_t n = 0;
  const uint8_t f = uint8_t(flags), t = uint8_t(trig);
  switch (type) {
    case LINK_T_HELLO: n = link_encode_hello(frame, PID, seq++, f, t, 3000, 0x01000002u, 0, -60); break;
    case LINK_T_HEARTBEAT: n = link_encode_heartbeat(frame, PID, seq++, f, t, 3000, -60); break;
    case LINK_T_TRIGGERED: n = link_encode_triggered(frame, PID, seq++, f, t, 900, 0); break;
    case LINK_T_RELEASED: n = link_encode_released(frame, PID, seq++, f, t, 40, 0, 0xFFFFu); break;
    default: return 0xDEADu;
  }
  const StationLink::Action &a = link.feed(frame, n, endUs, -55);
  if (a.kind != StationLink::TRANSMIT) return 0;
  link_msg_t m;
  if (!link_decode(a.frame, a.len, &m)) return 0xBADu;
  const unsigned body = unsigned(a.frame[0]) - LINK_HEADER_LEN - LINK_CRC_LEN;
  link.txDone(endUs + 1500);
  return m.type | body << 8 | (m.type == LINK_T_ACK ? unsigned(m.u.ack.rflags) << 16 : 0u);
}
EXPORT(svcPoll) void svcPoll(unsigned nowUs) { link.poll(nowUs); }
// One loop() pass (station.ino): the link gets the service flag of the previous pass for its
// ACKs, then the policy sees the link counters, so a phase change reaches the ACKs one pass
// later. busy: an upload or a restart runs. Returns the EV_* bits.
EXPORT(svcLoop) unsigned svcLoop(unsigned nowMs, unsigned busy) {
  link.setService(svc.serviceMode());
  return svc.update(link.stats.framesOk, link.stats.serviceHolds, nowMs, busy != 0);
}
EXPORT(svcRequest) void svcRequest(unsigned nowMs) { svc.request(nowMs); }
EXPORT(svcBeginUpdate) unsigned svcBeginUpdate() { return svc.beginUpdate(); }
EXPORT(svcMaintenance) void svcMaintenance() { svc.maintenance = true; }  // configurationMode()
EXPORT(svcRecovery) unsigned svcRecovery(unsigned ap, unsigned nowMs, unsigned lastMs) {
  return svc.recoveryAllowed(ap != 0, nowMs, lastMs);
}
// Outputs as driveLocked() writes them, with the radio task alive and the guard running.
// Bit 0 READY, bit 1 probe loop closed, bit 2 logical trip.
EXPORT(svcOutputs) unsigned svcOutputs(unsigned nowUs, unsigned flashBusy) {
  const auto out = MachineOutputs::levels(svc.outputsEnabled(link.ready(nowUs), true, true, flashBusy != 0),
                                          link.contact(nowUs));
  return out.ready | (out.loopClosed << 1) | (out.trip << 2);
}
// 0 phase, 1 network wanted, 2 service mode, 3 maintenance, 4 idle left (ms, at arg),
// 5 Stats::serviceHolds, 6 Link::service (flag in the ACKs), 7 serviceHeldUs, 8 framesOk,
// 9 outputsAllowed, 10 loopWatchdogWanted(online = arg).
EXPORT(svcStat) unsigned svcStat(unsigned k, unsigned arg) {
  switch (k) {
    case 0: return svc.phase; case 1: return svc.networkWanted(); case 2: return svc.serviceMode();
    case 3: return svc.maintenance; case 4: return svc.idleLeftMs(arg); case 5: return link.stats.serviceHolds;
    case 6: return link.service; case 7: return link.serviceHeldUs(); case 8: return link.stats.framesOk;
    case 9: return svc.outputsAllowed();
    case 10: return svc.loopWatchdogWanted(arg != 0);
    default: return 0xDEADBEEFu;
  }
}
}

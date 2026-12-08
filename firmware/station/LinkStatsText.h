// Operator text of the link metrics (docs/probe-link.md, "Link metrics"): the two lines a minute,
// the loss / relink / bad-frame event lines, the `probe status` lines and the /status JSON. Reads a
// Link snapshot and a radio window only (no lock, no Arduino): the sketch calls it outside the link
// lock, the host test compiles it (tests/station_link_wasm.cpp). Unknown values print "-" in text
// and null in JSON.
#pragma once
#include "ProbeParamText.h"

namespace LinkStatsText {
using ProbeParamText::Out;

// Warnings (warnFlags). A window counts as suspicious when:
enum : uint8_t {
  W_DOWNLINK = 0x01,  // the probe missed at least WARN_LOST_MIN and WARN_LOST_PCT % of our replies
  W_UPLINK = 0x02,    // we missed at least WARN_LOST_MIN and WARN_LOST_PCT % of its reply windows
  W_FRAMES = 0x04,    // at least WARN_SEQ_MIN frames missing from its sequence, WARN_SEQ_PCT % of them
  W_CORRUPT = 0x08,   // at least WARN_CORRUPT_MIN bad frames carried its id (corrupted probe frames)
  W_NOISE = 0x10,     // the noise floor reached WARN_NOISE_DBM
  W_GAP = 0x20        // the probe went WARN_GAP_US without a valid reply (a third of its link timeout)
};
constexpr uint32_t WARN_LOST_MIN = 2, WARN_LOST_PCT = 5;
constexpr uint32_t WARN_SEQ_MIN = 3, WARN_SEQ_PCT = 2;
constexpr uint32_t WARN_CORRUPT_MIN = 3;
constexpr int WARN_NOISE_DBM = -90;
constexpr uint32_t WARN_GAP_US = 10000000u;
constexpr uint8_t WARN_PROBE = W_DOWNLINK | W_UPLINK | W_GAP;  // the flags of the probe's reports
inline const char *warnName(unsigned bit) {
  static const char *const names[] = {"downlink", "uplink", "frames", "corrupt", "noise", "gap"};
  return bit < 6 ? names[bit] : "?";
}
inline bool share(uint32_t part, uint32_t whole, uint32_t pct) { return uint64_t(part) * 100u >= uint64_t(whole) * pct; }
inline uint8_t warnFlags(const StationLink::LinkWindow &w, const StationLink::RadioWindow &r) {
  uint8_t f = 0;
  if (w.pDownLost >= WARN_LOST_MIN && share(w.pDownLost, w.pSent, WARN_LOST_PCT)) f |= W_DOWNLINK;
  if (w.pUpLost >= WARN_LOST_MIN && share(w.pUpLost, w.pWin, WARN_LOST_PCT)) f |= W_UPLINK;
  if (w.seqLost >= WARN_SEQ_MIN && share(w.seqLost, w.frames + w.seqLost, WARN_SEQ_PCT)) f |= W_FRAMES;
  if (r.badId >= WARN_CORRUPT_MIN) f |= W_CORRUPT;
  if (r.noiseN && r.noiseMax >= WARN_NOISE_DBM) f |= W_NOISE;
  if (uint32_t(w.pGapMax) * LINK_RXQ_GAP_UNIT_US >= WARN_GAP_US) f |= W_GAP;
  return f;
}
// " warn=a,b" (nothing without a flag).
inline void warnText(Out &o, uint8_t f) {
  if (!f) return;
  o.add(" warn=");
  bool first = true;
  for (unsigned b = 0; b < 6; ++b) {
    if (!(f & (1u << b))) continue;
    o.add("%s%s", first ? "" : ",", warnName(b));
    first = false;
  }
}

inline const char *typeName(uint8_t t) {
  switch (t) {
    case LINK_T_HELLO: return "HELLO";
    case LINK_T_HEARTBEAT: return "HEARTBEAT";
    case LINK_T_TRIGGERED: return "TRIGGERED";
    case LINK_T_RELEASED: return "RELEASED";
    case LINK_T_OTA_REQ: return "OTA_REQ";
    case LINK_T_OTA_RESULT: return "OTA_RESULT";
    default: return "-";
  }
}
inline const char *causeName(uint8_t c) {
  static const char *const names[] = {"silent", "checkin", "sleep", "restart"};
  return c < 4 ? names[c] : "?";
}
// FREQEST steps (F_XTAL / 2^14 = 1.587 kHz at 26 MHz) in kHz, rounded.
inline int khz(int8_t v) { return (int(v) * 1587 + (v >= 0 ? 500 : -500)) / 1000; }
inline long sdiv(int32_t sum, uint32_t n) { return long(sum / int32_t(n)); }
inline void dbm(Out &o, int8_t v) {
  if (v == LINK_RSSI_NONE) o.add("-");
  else o.add("%d", int(v));
}
inline void lqi(Out &o, uint8_t v) {
  if (v == StationLink::LQI_NONE) o.add("-");
  else o.add("%u", unsigned(v));
}
// "<s>.<mmm>"
inline void sms(Out &o, uint32_t ms) { o.add("%lu.%03lu", static_cast<unsigned long>(ms / 1000u), static_cast<unsigned long>(ms % 1000u)); }
// A gap in LINK_RXQ_GAP_UNIT_US units as "<s>.<tenths>".
inline void gap10(Out &o, uint32_t g) { o.add("%lu.%lu", static_cast<unsigned long>(g / 100u), static_cast<unsigned long>(g / 10u % 10u)); }
inline uint32_t rxSyncs(const StationLink::RadioWindow &r) { return r.syncs > r.txFrames ? r.syncs - r.txFrames : 0u; }
inline uint32_t falseSyncs(const StationLink::LinkWindow &w, const StationLink::RadioWindow &r) {
  const uint32_t s = rxSyncs(r), heard = w.frames + w.foreign;
  return s > heard ? s - heard : 0u;
}

// The fields of a station window (LINKSTATS without t=).
inline void windowFields(Out &o, const StationLink::LinkWindow &w, const StationLink::RadioWindow &r, uint32_t gapBootUs) {
  o.add("frames=%lu lost=%lu bad=%lu bad_id=%lu disc=%lu skip=%lu rxerr=%lu syncs=%lu false_sync=%lu rssi=",
        static_cast<unsigned long>(w.frames), static_cast<unsigned long>(w.seqLost), static_cast<unsigned long>(w.bad),
        static_cast<unsigned long>(r.badId), static_cast<unsigned long>(w.discarded), static_cast<unsigned long>(r.skips),
        static_cast<unsigned long>(r.rxErrors), static_cast<unsigned long>(rxSyncs(r)),
        static_cast<unsigned long>(falseSyncs(w, r)));
  if (w.rssiN) o.add("%d/%ld/%d", int(w.rssiMin), sdiv(w.rssiSum, w.rssiN), int(w.rssiMax));
  else o.add("-");
  o.add(" lqi=");
  if (w.lqiN) o.add("%u/%lu/%u", unsigned(w.lqiBest), static_cast<unsigned long>(w.lqiSum / w.lqiN), unsigned(w.lqiWorst));
  else o.add("-");
  o.add(" bad_rssi="); dbm(o, w.badRssiMax);
  if (r.freqAny) o.add(" freq=%d..%dkHz", khz(r.freqMin), khz(r.freqMax));
  else o.add(" freq=-");
  if (r.noiseN) o.add(" noise=%d/%ld/%d(%lu)", int(r.noiseMin), sdiv(r.noiseSum, r.noiseN), int(r.noiseMax), static_cast<unsigned long>(r.noiseN));
  else o.add(" noise=-");
  o.add(" gap=%lu gap_boot=%lu losses=%lu relinks=%lu polls=%lu reports=%lu", static_cast<unsigned long>(w.gapMaxUs / 1000u),
        static_cast<unsigned long>(gapBootUs / 1000u), static_cast<unsigned long>(w.losses), static_cast<unsigned long>(w.relinks),
        static_cast<unsigned long>(w.polls), static_cast<unsigned long>(w.reports));
}

// "LINKSTATS t=<s> frames=... reports=<n>[ warn=<flags>]": the last closed window (l.last) and the
// radio's (r); t = the station's uptime in seconds.
inline void minuteLine(Out &o, const StationLink::Link &l, const StationLink::RadioWindow &r, uint32_t tS) {
  o.add("LINKSTATS t=%lu ", static_cast<unsigned long>(tS));
  windowFields(o, l.last, r, l.stats.gapMaxUs);
  warnText(o, warnFlags(l.last, r));
}

// The probe's view in the last window. Printed when the window has a report or one is known.
inline bool hasProbeRx(const StationLink::Link &l) { return l.last.reports || l.prx.known; }
inline void probeRxFields(Out &o, const StationLink::Link &l, const StationLink::LinkWindow &w, uint32_t now) {
  o.add("win=%lu heard=%lu sent=%lu ok=%lu bad=%lu silent=%lu up_lost=%lu not_sent=%lu down_lost=%lu rssi=",
        static_cast<unsigned long>(w.pWin), static_cast<unsigned long>(w.pHeard), static_cast<unsigned long>(w.pSent),
        static_cast<unsigned long>(w.pOk), static_cast<unsigned long>(w.pBad), static_cast<unsigned long>(w.pSilent),
        static_cast<unsigned long>(w.pUpLost), static_cast<unsigned long>(w.pNotSent), static_cast<unsigned long>(w.pDownLost));
  if (w.pRssiMin == LINK_RSSI_NONE) o.add("-");
  else if (w.pRssiW) o.add("%d/%ld/%d", int(w.pRssiMin), sdiv(w.pRssiSumW, w.pRssiW), int(w.pRssiMax));
  else o.add("%d/-/%d", int(w.pRssiMin), int(w.pRssiMax));
  o.add(" bad_rssi="); dbm(o, w.pBadRssi);
  o.add(" gap="); gap10(o, w.pGapMax); o.add("s gap_boot=");
  if (l.prx.known) { gap10(o, l.prx.last.gap_boot); o.add("s"); }
  else o.add("-");
  o.add(" losses=%lu checkins=%lu links=%lu", static_cast<unsigned long>(w.pLosses), static_cast<unsigned long>(w.pCheckins),
        static_cast<unsigned long>(w.pLinks));
  if (l.prx.known)
    o.add(" sniff=%u/%u report=#%u %lus", unsigned(l.prx.last.snf), unsigned(l.prx.last.snf_bad), unsigned(l.prx.last.rseq),
          static_cast<unsigned long>(l.reportAgeUs(now) / 1000000u));
  else o.add(" sniff=- report=-");
}
// "PROBERX t=<s> win=... report=#<rseq> <age>s[ warn=...]"; nothing (o.len 0) without a report.
inline void probeRxLine(Out &o, const StationLink::Link &l, const StationLink::RadioWindow &r, uint32_t now, uint32_t tS) {
  if (!hasProbeRx(l)) return;
  o.add("PROBERX t=%lu ", static_cast<unsigned long>(tS));
  probeRxFields(o, l, l.last, now);
  warnText(o, uint8_t(warnFlags(l.last, r) & WARN_PROBE));
}

// "LINK LOST t=<s> cause=... | minute: ... | probe: ..." for l.lastLoss (freq: the radio's last
// FREQEST, freqKnown false: none yet).
inline void lossLine(Out &o, const StationLink::Link &l, uint32_t now, uint32_t tS, bool freqKnown, int8_t freq) {
  const StationLink::LossRecord &x = l.lastLoss;
  o.add("LINK LOST t=%lu cause=%s last=%s flags=0x%02X seq=%u rssi=", static_cast<unsigned long>(tS), causeName(x.cause),
        typeName(x.lastType), unsigned(x.flags), unsigned(x.seq));
  dbm(o, x.rssi); o.add(" lqi="); lqi(o, x.lqi);
  if (freqKnown) o.add(" freq=%d", khz(freq));
  else o.add(" freq=-");
  o.add(" | minute: frames=%lu lost=%lu bad=%lu | probe: ok=%lu/%lu bad=%lu silent=%lu", static_cast<unsigned long>(x.frames),
        static_cast<unsigned long>(x.seqLost), static_cast<unsigned long>(x.bad), static_cast<unsigned long>(x.pOk),
        static_cast<unsigned long>(x.pWin), static_cast<unsigned long>(x.pBad), static_cast<unsigned long>(x.pSilent));
  if (l.prx.known)
    o.add(" gap=%lus (report %lus old)", static_cast<unsigned long>(l.prx.last.gap / 100u),
          static_cast<unsigned long>(l.reportAgeUs(now) / 1000000u));
  else o.add(" gap=- (report none)");
}
// "LINK UP t=<s> down=<s.mmm>s|- first=<TYPE> restarted=<0|1> reset=<n> wakes=<n> rssi=<dBm> lqi=<n>"
// for l.lastRelink; downMs < 0: no loss seen since start.
inline void relinkLine(Out &o, const StationLink::Link &l, uint32_t tS, int32_t downMs) {
  const StationLink::RelinkRecord &x = l.lastRelink;
  o.add("LINK UP t=%lu down=", static_cast<unsigned long>(tS));
  if (downMs >= 0) { sms(o, uint32_t(downMs)); o.add("s"); }
  else o.add("-");
  o.add(" first=%s restarted=%u reset=%u wakes=%lu rssi=", typeName(x.type), unsigned(x.restarted), unsigned(x.resetReason),
        static_cast<unsigned long>(x.wakes));
  dbm(o, x.rssi); o.add(" lqi="); lqi(o, x.lqi);
}
// "BADFRAME t=<s> len=<L> rssi=<dBm> lqi=<n> id=<paired|other> fix=<byte>.<bit>|none|ok: <hex bytes>"
inline void badFrameLine(Out &o, const StationLink::BadFrame &b, uint32_t tS) {
  const unsigned n = b.n <= LINK_FRAME_MAX ? b.n : LINK_FRAME_MAX;
  o.add("BADFRAME t=%lu len=%u rssi=", static_cast<unsigned long>(tS), n ? unsigned(b.f[0]) : 0u);
  dbm(o, b.rssi); o.add(" lqi="); lqi(o, b.lqi);
  o.add(" id=%s fix=", b.idMatch ? "paired" : "other");
  const int fx = link_crc_fix(b.f, n);
  if (fx == LINK_FIX_OK) o.add("ok");
  else if (fx == LINK_FIX_NONE) o.add("none");
  else o.add("%d.%d", fx >> 3, fx & 7);
  o.add(":");
  for (unsigned i = 0; i < n; ++i) o.add(" %02x", unsigned(b.f[i]));
}

// `probe status`: the last window (station and probe), the totals, the last report, the last loss
// and relink, one line each ('\n' between them).
inline void statusLines(Out &o, const StationLink::Link &l, const StationLink::RadioWindow &r, uint32_t now) {
  using namespace StationLink;
  const Stats &c = l.stats;
  o.add("Link last minute (%lu s): ", static_cast<unsigned long>(l.last.durUs / 1000000u));
  windowFields(o, l.last, r, c.gapMaxUs);
  warnText(o, warnFlags(l.last, r));
  o.add("\nLink totals frames=%lu bad=%lu disc=%lu foreign=%lu seq_lost=%lu seq_jumps=%lu losses=%lu relinks=%lu gap_max=%lu ms"
        " replies=%lu dropped=%lu heard=%lu polls=%lu reports=%lu",
        static_cast<unsigned long>(c.framesOk), static_cast<unsigned long>(c.framesBad - c.discarded),
        static_cast<unsigned long>(c.discarded), static_cast<unsigned long>(c.foreign), static_cast<unsigned long>(c.seqLost),
        static_cast<unsigned long>(c.seqJumps), static_cast<unsigned long>(c.losses), static_cast<unsigned long>(c.relinks),
        static_cast<unsigned long>(c.gapMaxUs / 1000u), static_cast<unsigned long>(c.replies),
        static_cast<unsigned long>(c.repliesDropped), static_cast<unsigned long>(c.windowsHeard),
        static_cast<unsigned long>(c.rxqPolls), static_cast<unsigned long>(c.rxqReports));
  if (l.prx.known) {
    const link_rxq_t &q = l.prx.last;
    o.add("\nProbe report #%u (%lu s old): win=%u ok=%u bad=%u silent=%u rssi=", unsigned(q.rseq),
          static_cast<unsigned long>(l.reportAgeUs(now) / 1000000u), unsigned(q.win), unsigned(q.ok), unsigned(q.bad),
          unsigned(q.silent));
    if (q.rssi_min == LINK_RSSI_NONE) o.add("-");
    else o.add("%d/%d/%d", int(q.rssi_min), int(q.rssi_avg), int(q.rssi_max));
    o.add(" bad_rssi="); dbm(o, q.bad_rssi);
    o.add(" gap="); gap10(o, q.gap); o.add("s gap_boot="); gap10(o, q.gap_boot);
    o.add("s losses=%u checkins=%u links=%u sniff=%u/%u", unsigned(q.losses), unsigned(q.checkins), unsigned(q.links),
          unsigned(q.snf), unsigned(q.snf_bad));
    o.add(" | totals win=%lu heard=%lu sent=%lu ok=%lu up_lost=%lu not_sent=%lu down_lost=%lu",
          static_cast<unsigned long>(c.probeWin), static_cast<unsigned long>(c.probeHeard), static_cast<unsigned long>(c.probeSent),
          static_cast<unsigned long>(c.probeOk), static_cast<unsigned long>(c.upLost), static_cast<unsigned long>(c.notSent),
          static_cast<unsigned long>(c.downLost));
  } else {
    o.add("\nProbe report none");
  }
  // Link::rxqWanted: a fixed-latency station asks only when the operator does.
  if (l.cfg.fixedLatency && l.cfg.rxqPeriodUs) o.add(" (not polled in fixed-latency mode: probe rxq asks once)");
  if (l.lastLoss.known) {
    const LossRecord &x = l.lastLoss;
    o.add("\nLast loss %lu s ago: cause=%s last=%s seq=%u rssi=", static_cast<unsigned long>(Link::ageOf(now, x.atUs) / 1000000u),
          causeName(x.cause), typeName(x.lastType), unsigned(x.seq));
    dbm(o, x.rssi); o.add(" lqi="); lqi(o, x.lqi);
  } else {
    o.add("\nLast loss none");
  }
  if (l.lastRelink.known) {
    const RelinkRecord &x = l.lastRelink;
    o.add("\nLast relink %lu s ago: first=%s restarted=%u reset=%u wakes=%lu rssi=",
          static_cast<unsigned long>(Link::ageOf(now, x.atUs) / 1000000u), typeName(x.type), unsigned(x.restarted),
          unsigned(x.resetReason), static_cast<unsigned long>(x.wakes));
    dbm(o, x.rssi); o.add(" lqi="); lqi(o, x.lqi);
  } else {
    o.add("\nLast relink none");
  }
}

// ---- JSON (/status): fields appended after a leading comma -------------------------------------
inline void jsonDbm(Out &o, int8_t v) {
  if (v == LINK_RSSI_NONE) o.add("null");
  else o.add("%d", int(v));
}
inline void json(Out &o, const StationLink::Link &l, const StationLink::RadioWindow &r, uint32_t now) {
  using namespace StationLink;
  const LinkWindow &w = l.last;
  const Stats &c = l.stats;
  o.add(",\"linkMin\":{\"frames\":%lu,\"lost\":%lu,\"bad\":%lu,\"badId\":%lu,\"discarded\":%lu,\"skips\":%lu,\"rxErrors\":%lu,"
        "\"syncs\":%lu,\"falseSyncs\":%lu,\"rssi\":",
        static_cast<unsigned long>(w.frames), static_cast<unsigned long>(w.seqLost), static_cast<unsigned long>(w.bad),
        static_cast<unsigned long>(r.badId), static_cast<unsigned long>(w.discarded), static_cast<unsigned long>(r.skips),
        static_cast<unsigned long>(r.rxErrors), static_cast<unsigned long>(rxSyncs(r)), static_cast<unsigned long>(falseSyncs(w, r)));
  if (w.rssiN) o.add("[%d,%ld,%d]", int(w.rssiMin), sdiv(w.rssiSum, w.rssiN), int(w.rssiMax));
  else o.add("null");
  o.add(",\"lqi\":");
  if (w.lqiN) o.add("[%u,%lu,%u]", unsigned(w.lqiBest), static_cast<unsigned long>(w.lqiSum / w.lqiN), unsigned(w.lqiWorst));
  else o.add("null");
  o.add(",\"badRssi\":"); jsonDbm(o, w.badRssiMax);
  o.add(",\"freqKhz\":");
  if (r.freqAny) o.add("[%d,%d]", khz(r.freqMin), khz(r.freqMax));
  else o.add("null");
  o.add(",\"noise\":");
  if (r.noiseN) o.add("[%d,%ld,%d]", int(r.noiseMin), sdiv(r.noiseSum, r.noiseN), int(r.noiseMax));
  else o.add("null");
  o.add(",\"gapMs\":%lu,\"losses\":%lu,\"relinks\":%lu,\"polls\":%lu,\"reports\":%lu,\"warn\":[",
        static_cast<unsigned long>(w.gapMaxUs / 1000u), static_cast<unsigned long>(w.losses), static_cast<unsigned long>(w.relinks),
        static_cast<unsigned long>(w.polls), static_cast<unsigned long>(w.reports));
  const uint8_t f = warnFlags(w, r);
  bool first = true;
  for (unsigned b = 0; b < 6; ++b) {
    if (!(f & (1u << b))) continue;
    o.add("%s\"%s\"", first ? "" : ",", warnName(b));
    first = false;
  }
  o.add("]},\"linkTotal\":{\"frames\":%lu,\"lost\":%lu,\"bad\":%lu,\"discarded\":%lu,\"losses\":%lu,\"relinks\":%lu,"
        "\"gapMaxMs\":%lu,\"polls\":%lu,\"reports\":%lu}",
        static_cast<unsigned long>(c.framesOk), static_cast<unsigned long>(c.seqLost),
        static_cast<unsigned long>(c.framesBad - c.discarded), static_cast<unsigned long>(c.discarded),
        static_cast<unsigned long>(c.losses), static_cast<unsigned long>(c.relinks), static_cast<unsigned long>(c.gapMaxUs / 1000u),
        static_cast<unsigned long>(c.rxqPolls), static_cast<unsigned long>(c.rxqReports));
  o.add(",\"probeRx\":");
  if (l.prx.known) {
    const link_rxq_t &q = l.prx.last;
    o.add("{\"rseq\":%u,\"ageS\":%lu,\"win\":%u,\"ok\":%u,\"bad\":%u,\"silent\":%u,\"rssi\":", unsigned(q.rseq),
          static_cast<unsigned long>(l.reportAgeUs(now) / 1000000u), unsigned(q.win), unsigned(q.ok), unsigned(q.bad),
          unsigned(q.silent));
    if (q.rssi_min == LINK_RSSI_NONE) o.add("null");
    else o.add("[%d,%d,%d]", int(q.rssi_min), int(q.rssi_avg), int(q.rssi_max));
    o.add(",\"badRssi\":"); jsonDbm(o, q.bad_rssi);
    o.add(",\"gapMs\":%lu,\"gapBootMs\":%lu,\"losses\":%u,\"checkins\":%u,\"links\":%u,\"sniff\":%u,\"sniffBad\":%u,",
          static_cast<unsigned long>(uint32_t(q.gap) * (LINK_RXQ_GAP_UNIT_US / 1000u)),
          static_cast<unsigned long>(uint32_t(q.gap_boot) * (LINK_RXQ_GAP_UNIT_US / 1000u)), unsigned(q.losses),
          unsigned(q.checkins), unsigned(q.links), unsigned(q.snf), unsigned(q.snf_bad));
    o.add("\"min\":{\"win\":%lu,\"heard\":%lu,\"sent\":%lu,\"ok\":%lu,\"bad\":%lu,\"silent\":%lu,\"upLost\":%lu,\"notSent\":%lu,"
          "\"downLost\":%lu}}",
          static_cast<unsigned long>(w.pWin), static_cast<unsigned long>(w.pHeard), static_cast<unsigned long>(w.pSent),
          static_cast<unsigned long>(w.pOk), static_cast<unsigned long>(w.pBad), static_cast<unsigned long>(w.pSilent),
          static_cast<unsigned long>(w.pUpLost), static_cast<unsigned long>(w.pNotSent), static_cast<unsigned long>(w.pDownLost));
  } else {
    o.add("null");
  }
  o.add(",\"lastLoss\":");
  if (l.lastLoss.known) {
    const LossRecord &x = l.lastLoss;
    o.add("{\"ageS\":%lu,\"cause\":\"%s\",\"lastType\":\"%s\",\"rssi\":", static_cast<unsigned long>(Link::ageOf(now, x.atUs) / 1000000u),
          causeName(x.cause), typeName(x.lastType));
    jsonDbm(o, x.rssi);
    o.add(",\"lqi\":");
    if (x.lqi == LQI_NONE) o.add("null");
    else o.add("%u", unsigned(x.lqi));
    o.add("}");
  } else {
    o.add("null");
  }
}

}  // namespace LinkStatsText

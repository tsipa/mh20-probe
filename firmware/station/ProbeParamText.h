// Operator text for the probe's remote parameters and directives (protocol 4, docs/probe-link.md):
// the `probe config` table, the replies to `probe config ...`, `probe reset|awake|sim`, the event
// lines loop() prints, the status line and the JSON for the service page. Formats into a caller's
// buffer with snprintf and reads a Link snapshot only, so the sketch can call it outside the link
// lock and the host can compile it without Arduino.
#pragma once
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "StationLink.h"

namespace ProbeParamText {

// printf-style appending into a fixed buffer; what does not fit is cut (always terminated).
struct Out {
  char *buf;
  size_t size, len = 0;
  Out(char *b, size_t n) : buf(b), size(n) { if (n) b[0] = 0; }
  void add(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
    if (len + 1 >= size) return;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf + len, size - len, fmt, ap);
    va_end(ap);
    if (n > 0) len = len + size_t(n) < size ? len + size_t(n) : size - 1;
  }
};

inline const char *slotName(uint8_t i) {
  return i == StationLink::SLOT_RESET ? "reset" : i == StationLink::SLOT_AWAKE ? "awake" : i == StationLink::SLOT_SIM ? "sim" : "dcdc";
}
inline const char *slotStateName(uint8_t s) {
  static const char *const names[] = {"none", "pending", "sent", "accepted", "running", "done", "ended", "failed",
                                      "rejected", "unsupported", "expired", "cancelled"};
  return s < sizeof names / sizeof names[0] ? names[s] : "?";
}
inline const char *sourceName(uint8_t s) {
  return s == LINK_SRC_DEFAULTS ? "defaults" : s == LINK_SRC_PROBATION ? "probation" : s == LINK_SRC_CONFIRMED ? "confirmed" : "?";
}
inline const char *revertName(uint8_t r) {
  static const char *const names[] = {"none", "link lost", "link timeout", "sleep", "defaults"};
  return r < sizeof names / sizeof names[0] ? names[r] : "?";
}
inline const char *setupName(uint8_t s) {
  static const char *const names[] = {nullptr, "reading probe parameters", "sending probe parameters", "probe parameters conflict",
                                      "probe reset pending", "probe runs unknown parameters"};
  return s < sizeof names / sizeof names[0] ? names[s] : nullptr;
}
// One value in its unit, or the meaning of 0 where it has one ("0 (no service blink)").
inline void value(Out &o, unsigned i, uint32_t v) {
  const char *note = link_cfg_note(i);
  if (v == 0 && note) o.add("0 (%s)", note);
  else o.add("%lu %s", static_cast<unsigned long>(v), link_cfg_unit(i));
}
inline void range(Out &o, unsigned i, bool withUnit) {
  link_cfg_range_t r;
  link_cfg_field(i, &r);
  if (r.zero_ok) o.add("0 (%s) or ", link_cfg_note(i));
  o.add("%u-%u", unsigned(r.min), unsigned(r.max));
  if (withUnit) o.add(" %s", link_cfg_unit(i));
}
inline unsigned changed(const StationLink::DesiredConfig &d) {
  unsigned n = 0;
  for (unsigned i = 0; i < LINK_CFG_N; ++i) n += d.value(i) != LINK_CFG_DEFAULT;
  return n;
}
// The value the probe runs for field i, when the station can tell: its own default on the
// defaults, the desired value when it reports the desired set; else false.
inline bool probeValue(const StationLink::Link &l, unsigned i, uint16_t &v) {
  link_cfg_range_t r;
  link_cfg_field(i, &r);
  if (!l.probe.tailKnown || l.probe.tail.layout != LINK_CFG_LAYOUT) return false;
  if (l.probeSource() == LINK_SRC_DEFAULTS) { v = r.def; return true; }
  if (!l.desiredId || l.probe.tail.cfg_id != l.desiredId) return false;
  v = l.desired.value(i) == LINK_CFG_DEFAULT ? r.def : l.desired.value(i);
  return true;
}

// The parameter state (StationLink::ParamState) for the operator.
inline void state(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  switch (l.paramState()) {
    case PS_DISABLED: o.add("disabled"); break;
    case PS_UNKNOWN: o.add("unknown (reading the probe's status)"); break;
    case PS_OLD_PROTO: o.add("not supported (probe protocol %u)", unsigned(l.probe.proto)); break;
    case PS_OLD_LAYOUT: o.add("not supported (probe parameter layout %u)", unsigned(l.probe.tail.layout)); break;
    case PS_DEFAULTS: o.add("defaults (%s)", l.desiredId ? "probe on its defaults" : "nothing set, probe on its defaults"); break;
    case PS_PENDING: o.add("pending"); break;
    case PS_SENT: o.add("sent %u/%u", unsigned(l.ps.sends), unsigned(SENDS_MAX)); break;
    case PS_PROBATION: o.add("probation"); break;
    case PS_IN_SYNC: o.add("in sync"); break;
    case PS_FAILED_NO_ANSWER: o.add("FAILED: no answer after %u tries", unsigned(SENDS_MAX)); break;
    case PS_FAILED_LINK: o.add("FAILED: link lost within %lu s of applying them", static_cast<unsigned long>(LINK_CFG_PROBATION_US / 1000000u)); break;
    case PS_FAILED_RESTART: o.add("FAILED: the probe restarted twice after taking them"); break;
    case PS_REJECTED: o.add("REJECTED: %s out of the probe's range", link_cfg_name(l.ps.markField)); break;
    case PS_LAYOUT: o.add("not supported (layout)"); break;
    case PS_CONFLICT: o.add("CONFLICT"); break;
    case PS_UNKNOWN_SET: o.add("probe keeps unknown parameters"); break;
    default: o.add("?"); break;
  }
}
inline void probeSet(Out &o, const StationLink::Link &l) {
  if (l.probe.oldKnown) o.add("protocol %u (no remote parameters)", unsigned(l.probe.proto));
  else if (!l.probe.tailKnown) o.add("unknown");
  else if (l.probeSource() == LINK_SRC_DEFAULTS) o.add("defaults");
  else o.add("%04X %s", unsigned(l.probe.tail.cfg_id), sourceName(l.probeSource()));
}
// Seconds on of the probe's running DC/DC attempt, as its last block said.
inline unsigned dcdcOnS(const StationLink::Link &l) { return l.probe.dcdcKnown ? unsigned(l.probe.dcdc.on_s) : 0u; }
inline void slotText(Out &o, const StationLink::Link &l, uint8_t i, uint32_t now) {
  const StationLink::Slot &s = l.slot[i];
  if (s.state == StationLink::SL_NONE) { o.add("-"); return; }
  o.add("%s", slotStateName(s.state));
  if (i == StationLink::SLOT_DCDC) o.add(s.arg ? " on" : " off");
  if (s.state == StationLink::SL_RUNNING && i == StationLink::SLOT_DCDC) o.add(" (%u s)", dcdcOnS(l));
  else if (s.state == StationLink::SL_RUNNING) o.add(" (~%lu s left)", static_cast<unsigned long>((l.awakeLeftUs(now) + 999999u) / 1000000u));
  else if (s.state == StationLink::SL_SENT) o.add(" %u/%u", unsigned(s.tries), unsigned(StationLink::SENDS_MAX));
}

// `probe config`.
inline void table(Out &o, const StationLink::Link &l, uint32_t now) {
  o.add("Probe parameters (layout %u): desired ", unsigned(LINK_CFG_LAYOUT));
  if (l.desiredId) o.add("%04X (%u changed)", unsigned(l.desiredId), changed(l.desired));
  else o.add("defaults");
  o.add(", probe ");
  probeSet(o, l);
  o.add(", state ");
  state(o, l);
  o.add(", sends %u/%u.\n", unsigned(l.ps.sends), unsigned(StationLink::SENDS_MAX));
  o.add("%-21s %-7s %-9s %-7s %-8s %s\n", "name", "unit", "desired", "probe", "default", "range");
  for (unsigned i = 0; i < LINK_CFG_N; ++i) {
    link_cfg_range_t r;
    link_cfg_field(i, &r);
    char want[16], have[12];
    const uint16_t d = l.desired.value(i);
    if (d == LINK_CFG_DEFAULT) snprintf(want, sizeof want, "default");
    else snprintf(want, sizeof want, "%u *", unsigned(d));
    uint16_t pv = 0;
    if (probeValue(l, i, pv)) snprintf(have, sizeof have, "%u", unsigned(pv));
    else snprintf(have, sizeof have, "?");
    o.add("%-21s %-7s %-9s %-7s %-8u ", link_cfg_name(i), link_cfg_unit(i), want, have, unsigned(r.def));
    range(o, i, false);
    o.add("\n");
  }
  o.add("* = set by you; default = the probe's built-in value; probe ? = not known.\nDirectives: reset ");
  slotText(o, l, StationLink::SLOT_RESET, now);
  o.add(", awake ");
  slotText(o, l, StationLink::SLOT_AWAKE, now);
  o.add(", sim ");
  slotText(o, l, StationLink::SLOT_SIM, now);
  o.add(", dcdc ");
  slotText(o, l, StationLink::SLOT_DCDC, now);
  o.add(".");
}

// The word at s (up to a space or the end).
inline void word(Out &o, const char *s) {
  int n = 0;
  while (s && s[n] && s[n] != ' ' && n < 24) ++n;
  o.add("%.*s", n, s ? s : "");
}
inline void names(Out &o) {
  for (unsigned i = 0; i < LINK_CFG_N; ++i) o.add(i ? " %s" : "%s", link_cfg_name(i));
}
// A `probe config set|default` line the parser refused (ParsedCommand::error).
inline void configError(Out &o, const StationLink::ParsedCommand &p) {
  using namespace StationLink;
  switch (p.error) {
    case CE_UNKNOWN_NAME:
      o.add("Unknown parameter '");
      word(o, p.token);
      o.add("'. Parameters: ");
      names(o);
      o.add(".");
      break;
    case CE_NOT_A_NUMBER:
      o.add("%s: '%s' is not a whole number of %s.", link_cfg_name(p.field), p.token ? p.token : "", link_cfg_unit(p.field));
      break;
    case CE_OUT_OF_RANGE:
      o.add("%s: %s %s is outside ", link_cfg_name(p.field), p.token ? p.token : "?", link_cfg_unit(p.field));
      range(o, p.field, true);
      o.add(". Nothing changed.");
      break;
    default:
      if (p.field < LINK_CFG_N) {
        o.add("%s needs a value in %s (", link_cfg_name(p.field), link_cfg_unit(p.field));
        range(o, p.field, false);
        o.add("): probe config set %s <value>", link_cfg_name(p.field));
      } else {
        o.add("probe config set <name> <value>. Parameters: ");
        names(o);
        o.add(".");
      }
      break;
  }
}
// What happens next with a saved change, for the paired probe as last seen.
inline void whenSent(Out &o, const StationLink::Link &l, uint32_t now) {
  if (l.probe.oldKnown) {
    o.add(" Saved, but the paired probe (protocol %u) has no remote parameters: it runs its built-in values.", unsigned(l.probe.proto));
  } else if (l.linked(now)) {
    o.add(" Saved (READY is held low for the write); the probe takes it in its next reply window and READY returns when it "
          "reports it. Change parameters while the machine is not probing.");
  } else {
    o.add(" Saved; sent when the station next hears the probe (it wakes a sleeping probe within a minute).");
  }
}
// Reply to `probe config set|default|retry` after Link::apply() returned r (l: the state after it).
inline void configReply(Out &o, const StationLink::Link &l, uint32_t now, const StationLink::ParsedCommand &p,
                        StationLink::Result r, bool saved) {
  using namespace StationLink;
  if (p.cmd == CMD_CONFIG_RETRY) {
    if (r == RES_OK) o.add("Probe parameters: failure mark cleared, sending again in the next reply window.");
    else { o.add("Nothing to retry (state: "); state(o, l); o.add(")."); }
    return;
  }
  if (p.cmd == CMD_CONFIG_DEFAULT && p.arg == 0xFF) {
    if (r == RES_UNCHANGED) o.add("All probe parameters are already the probe defaults. Nothing changed.");
    else o.add("All probe parameters = probe defaults. Saved; the probe returns to its built-in values in its next reply window.");
    if (r == RES_OK && !saved) o.add(" Could not save the probe parameters; the new value applies until the station restarts.");
    return;
  }
  const unsigned i = p.cmd == CMD_CONFIG_SET ? p.arg >> 16 : p.arg;
  link_cfg_range_t rg;
  link_cfg_field(i, &rg);
  const uint16_t v = l.desired.value(i);
  if (r == RES_UNCHANGED) {
    o.add("%s is already ", link_cfg_name(i));
    if (v == LINK_CFG_DEFAULT) { o.add("the probe default ("); value(o, i, rg.def); o.add(")"); }
    else value(o, i, v);
    o.add(". Nothing changed.");
    return;
  }
  if (r != RES_OK) { o.add("Not changed."); return; }
  o.add("%s = ", link_cfg_name(i));
  if (v == LINK_CFG_DEFAULT) { o.add("probe default ("); value(o, i, rg.def); o.add(")."); }
  else {
    value(o, i, v);
    o.add(" (default %u, range ", unsigned(rg.def));
    range(o, i, false);
    o.add(").");
  }
  if (saved) whenSent(o, l, now);
  else o.add(" Could not save the probe parameters; the new value applies until the station restarts.");
}
// Reply to `probe reset|awake|sim` (r from Link::apply(); arg as parsed).
inline void directiveReply(Out &o, const StationLink::Link &l, StationLink::Command c, uint32_t arg, StationLink::Result r) {
  using namespace StationLink;
  if (r == RES_INVALID) {
    if (!l.cfg.directives) o.add("Directives are off on this station.");
    else if (c == CMD_RESET) o.add("The paired probe (protocol %u) does not support this; remove its battery to restart it.", unsigned(l.probe.proto));
    else o.add("The paired probe (protocol %u) does not support this.", unsigned(l.probe.proto));
    return;
  }
  if (c == CMD_RESET) {
    o.add("Probe reset: READY drops now; the probe restarts in its next reply window with the contact open and comes back with its defaults.");
  } else if (c == CMD_AWAKE) {
    if (!arg) o.add("Probe awake off: sent in the next reply window; the probe may sleep again.");
    else o.add("Probe awake %lu s: sent in the next reply window. The probe stays out of sniff and standby (a debugger can connect "
               "without RST) until then, probe awake off or probe sleep.", static_cast<unsigned long>(arg * LINK_AWAKE_UNIT_S));
    if (arg && l.sleepMode) o.add(" probe sleep stays on: the station wakes the probe for this and lets it sleep again afterwards.");
  } else {
    if (arg == LINK_SIM_STOP) o.add("Probe sim off");
    else if (arg == LINK_SIM_RESUME) o.add("Probe sim on");
    else o.add("Probe sim %lu", static_cast<unsigned long>(arg));
    o.add(": sent in the next reply window (rig images only; others answer unsupported).");
  }
}
inline void directiveName(Out &o, const StationLink::Link &l, uint8_t op) {
  const uint8_t i = uint8_t(op - LINK_D_RESET);
  if (i >= StationLink::SLOTS) { o.add("?"); return; }
  const StationLink::Slot &s = l.slot[i];
  o.add("%s", slotName(i));
  if (i == StationLink::SLOT_AWAKE) {
    if (s.arg) o.add(" %u s", unsigned(s.arg) * LINK_AWAKE_UNIT_S);
    else o.add(" off");
  } else if (i == StationLink::SLOT_SIM) {
    if (s.arg == LINK_SIM_STOP) o.add(" off");
    else if (s.arg == LINK_SIM_RESUME) o.add(" on");
    else o.add(" %u", unsigned(s.arg));
  } else if (i == StationLink::SLOT_DCDC) {
    if (!s.arg) { o.add(" off"); return; }
    o.add(" on");
    const unsigned lease = link_get16(s.args + 1);
    if (lease) o.add(" lease %u s", lease);
  }
}
// ---- DC/DC on the probe (protocol 6) ---------------------------------------------------------------------
inline const char *orDash(const char *s) { return s ? s : "-"; }
inline const char *resetSrcName(unsigned r) {
  static const char *const names[] = {"power-on", "pin or watchdog", "VDDS loss", "VDD loss", "VDDR loss", "clock loss",
                                      "system reset", "warm reset", "wake-up from shutdown"};
  return r < sizeof names / sizeof names[0] ? names[r] : "?";
}
inline void dcdcLease(Out &o, unsigned s) { if (s) o.add("%u s", s); else o.add("none"); }
// Why the probe refuses (block refusal, its reset source, the open-attempt flag).
inline void dcdcRefusal(Out &o, uint8_t r, uint8_t src, bool openAtBoot) {
  switch (r) {
    case LINK_DCR_SRC: o.add("reset src %u %s", unsigned(src), resetSrcName(src)); src = 0; break;
    case LINK_DCR_LOST: o.add("journal lost"); break;
    case LINK_DCR_OPEN: o.add("open attempt at boot: reset while on"); openAtBoot = false; break;
    case LINK_DCR_PWRCTL: o.add("DC/DC bits set at start"); break;
    default: o.add("failure record: %s", orDash(link_dcdc_ref_name(r))); break;
  }
  if (openAtBoot) o.add("; open attempt at boot");
  if (src) o.add("; reset src %u %s", unsigned(src), resetSrcName(src));
}
// The failure mark (Link::dcdcFailed()): its kind and reason, from the record (RAM details while known). The
// record keeps 4 bits of the reason: after a station restart an F5 count reads as the threshold.
inline void dcdcFailText(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  const DcdcSync &d = l.dcdc;
  const uint8_t kind = uint8_t(d.rec.reason >> 4);
  const bool ram = d.failKind == kind;
  const unsigned reason = ram ? d.failReason : (d.rec.reason & 15u), id = ram ? d.failId : d.rec.id;
  const unsigned onS = ram ? d.failOnS : d.rec.onS;
  switch (kind) {
    case DF_REBOOT: o.add("probe restarted during attempt %u (reset src %u)", id, reason); break;
    case DF_LINK: o.add("link lost during attempt %u (on %u s)", id, onS); break;
    case DF_REVERT: o.add("the probe ended attempt %u with %s (on %u s)", id, orDash(link_dcdc_close_name(reason)), onS); break;
    case DF_PROBE: o.add("the probe reports a DC/DC failure ("); dcdcRefusal(o, uint8_t(reason), ram ? d.failSrc : 0u, false); o.add(")"); break;
    case DF_QUALITY:
      if (ram) o.add("%u uplink frames lost in a minute during attempt %u", reason, id);
      else o.add("%u or more uplink frames lost in a minute during attempt %u", unsigned(DCDC_SEQ_LOST_MAX), id);
      break;
    default: o.add("?"); break;
  }
}
inline const char *dcdcOutcomeName(uint8_t v) {
  static const char *const names[] = {"none", "open", "ok", "interrupted", "not run", "failed"};
  return v < sizeof names / sizeof names[0] ? names[v] : "?";
}
// `probe dcdc` (and the first part of its replies): the probe's side, the station's side, the usage.
inline void dcdcProbe(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  if (!l.cfg.directives || !l.cfg.dcdc) { o.add("DC/DC: off on this station (protocol 5 behaviour)."); return; }
  if (l.probe.oldKnown) { o.add("DC/DC: not supported (probe protocol %u).", unsigned(l.probe.proto)); return; }
  if (!l.probe.tailKnown) { o.add("DC/DC: probe unknown (reading the probe's status)."); return; }
  if (!l.dcdcSupported()) { o.add("DC/DC: not supported (no remote DC/DC controller in this probe image)."); return; }
  if (!l.probe.dcdcKnown) { o.add("DC/DC: probe image remote; state unknown."); return; }
  const link_dcdc_t &b = l.probe.dcdc;
  o.add("DC/DC: probe image remote (%s); state %s", b.dry ? "dry run" : "real", orDash(link_dcdc_state_name(b.state)));
  if (b.state == LINK_DCS_REFUSED) {
    o.add(" (");
    dcdcRefusal(o, b.refusal, b.src, (b.flags & LINK_DCB_OPEN_AT_BOOT) != 0);
    o.add(").");
    return;
  }
  if (b.state == LINK_DCS_WAIT) {
    o.add(" (%s", orDash(link_dcdc_wait_name(b.wait)));
    if (b.wait == LINK_DCW_UPTIME) o.add(", %u s to go", unsigned(b.left));
    o.add(")");
  } else if (b.state == LINK_DCS_PENDING) {
    o.add(", request %u", unsigned(b.attempt));
  } else if (b.state == LINK_DCS_ON) {
    o.add(", attempt %u, on %u s, lease ", unsigned(b.attempt), unsigned(b.on_s));
    if (!(b.flags & LINK_DCB_LEASE)) o.add("none");
    else if (l.dcdc.phase != DP_NONE && l.dcdc.id == b.attempt && l.dcdc.lease) o.add("%u s", unsigned(l.dcdc.lease));
    else o.add("yes");
    o.add(", keep_in_sniff %s", b.flags & LINK_DCB_KEEP ? "on" : "off");
  }
  o.add("; last close %s; refused -.", orDash(link_dcdc_close_name(b.close)));
}
inline void dcdcStation(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  const DcdcRecord &r = l.dcdc.rec;
  o.add("Station: auto %s, ", l.dcdcAuto() ? "on" : "off");
  if (l.dcdcFailed()) {
    o.add("FAILED: ");
    dcdcFailText(o, l);
    o.add(". DC/DC stays off until probe dcdc rearm.");
  } else {
    o.add("failure mark none.");
  }
  if (!r.id) { o.add(" No attempt yet."); return; }
  o.add(" Last attempt %u: %s, lease ", unsigned(r.id), r.mode ? "on" : "off");
  dcdcLease(o, r.lease);
  o.add(", started at station boot %u +%lu s, outcome %s", unsigned(r.startBoot), static_cast<unsigned long>(r.startS),
        dcdcOutcomeName(r.outcome));
  if (r.outcome == DO_OPEN) o.add(" (on %u s)", unsigned(l.dcdc.onS));
  else if (r.outcome == DO_OK) o.add(" (%s, on %u s)", orDash(link_dcdc_close_name(r.reason)), unsigned(r.onS));
  else if (r.outcome != DO_NOT_RUN) o.add(" (on %u s)", unsigned(r.onS));
  o.add(".");
}
inline const char *dcdcUsage() { return "probe dcdc | probe dcdc on [1-2000 s] | probe dcdc off | probe dcdc rearm | probe dcdc auto on|off"; }
inline void dcdcShow(Out &o, const StationLink::Link &l) {
  dcdcProbe(o, l);
  o.add("\n");
  dcdcStation(o, l);
  o.add("\n%s", dcdcUsage());
}
// Reply to `probe dcdc on|off|rearm|auto ...` after Link::apply() returned r (saved: its NVS write succeeded).
inline void dcdcReply(Out &o, const StationLink::Link &l, StationLink::Command c, uint32_t arg, StationLink::Result r, bool saved) {
  using namespace StationLink;
  switch (c) {
    case CMD_DCDC_ON:
      if (r == RES_BLOCKED) { o.add("DC/DC failure mark set: probe dcdc rearm first ("); dcdcFailText(o, l); o.add(")."); return; }
      if (r == RES_INVALID) {
        if (!l.cfg.directives) o.add("Directives are off on this station.");
        else if (!l.cfg.dcdc) o.add("DC/DC is off on this station.");
        else if (l.probe.oldKnown) o.add("The paired probe (protocol %u) does not support this.", unsigned(l.probe.proto));
        else o.add("The paired probe image has no remote DC/DC controller.");
        return;
      }
      o.add("Probe DC/DC on (lease ");
      dcdcLease(o, unsigned(arg));
      o.add("): sent when the probe reports ready (at most %lu s from now); auto stays %s.",
            static_cast<unsigned long>(DCDC_PENDING_MAX_US / 1000000u), l.dcdcAuto() ? "on" : "off");
      break;
    case CMD_DCDC_OFF: {
      const Slot &s = l.slot[SLOT_DCDC];
      const bool queued = s.nargs && !s.arg && (s.state == SL_PENDING || s.state == SL_SENT);
      o.add(queued ? "Probe DC/DC off: auto off; off sent in the next reply window." : "Probe DC/DC off: auto off; the probe is not on.");
      break;
    }
    case CMD_DCDC_REARM:
      if (r == RES_UNCHANGED) o.add("No DC/DC failure mark.");
      else o.add("DC/DC failure mark cleared. The probe switches on again only by probe dcdc on or auto.");
      break;
    case CMD_DCDC_AUTO:
      if (r == RES_UNCHANGED) o.add("DC/DC auto is already %s.", arg ? "on" : "off");
      else if (arg) o.add("DC/DC auto on: the station switches the probe's DC/DC on once per probe session when the probe reports ready.");
      else o.add("DC/DC auto off.");
      break;
    default: return;
  }
  if (!saved) o.add(" Could not save the DC/DC setting; it applies until the station restarts.");
}
// The DC/DC line of `probe status`.
inline void dcdcStatusLine(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  const link_dcdc_t &b = l.probe.dcdc;
  o.add("DC/DC probe=");
  if (!l.probe.dcdcKnown) o.add(l.dcdcLacking() ? "none" : "?");
  else {
    o.add("%s", orDash(link_dcdc_state_name(b.state)));
    if (b.state == LINK_DCS_WAIT) o.add("/%s", orDash(link_dcdc_wait_name(b.wait)));
    o.add(" id=%u on_s=%u lease=%s close=%s refused=%s", unsigned(b.attempt), unsigned(b.on_s), b.flags & LINK_DCB_LEASE ? "yes" : "none",
          orDash(link_dcdc_close_name(b.close)), b.state == LINK_DCS_REFUSED ? orDash(link_dcdc_ref_name(b.refusal)) : "-");
  }
  const Slot &s = l.slot[SLOT_DCDC];
  o.add(" | auto=%u failed=%u slot=%s", unsigned(l.dcdcAuto()), unsigned(l.dcdcFailed()), slotStateName(s.state));
  if (l.dcdc.rec.id) o.add(" last=%u/%s", unsigned(l.dcdc.rec.id), dcdcOutcomeName(l.dcdc.rec.outcome));
  else o.add(" last=-");
}
// Event lines of the DC/DC (EV_DCDC, and EV_SLOT of the DCDC slot).
inline void dcdcEventLine(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  const LastEvent &e = l.lastEvent;
  if (e.kind == EV_SLOT) {
    const Slot &s = l.slot[SLOT_DCDC];
    o.add("Probe DC/DC %s (id %u): ", s.arg ? "on" : "off", unsigned(e.id));
    switch (e.state) {
      case SL_RUNNING: o.add("on."); break;
      case SL_ACCEPTED: o.add("accepted, the probe switches at its next quiet reply."); break;
      case SL_DONE: o.add("done."); break;
      case SL_ENDED: o.add("ended."); break;
      case SL_FAILED:
        o.add(e.result == LINK_DR_BUSY ? "failed (the probe stayed busy for %u tries)." : "failed (no answer after %u tries).",
              unsigned(SENDS_MAX));
        break;
      case SL_REJECTED:
        if (e.result == LINK_DR_REFUSED) o.add("refused by the probe for its boot (%s).", orDash(link_dcdc_ref_name(e.det)));
        else o.add("rejected (out of the probe's range).");
        break;
      case SL_UNSUPPORTED:
        o.add(e.det == LINK_DU_BUILD ? "unsupported (no remote DC/DC controller in this probe image)."
                                     : "unsupported by the probe (protocol 5 or older).");
        break;
      case SL_EXPIRED:
        o.add("expired (not delivered within %lu s).", static_cast<unsigned long>((s.tries ? EXPIRE_US : DCDC_PENDING_MAX_US) / 1000000u));
        break;
      case SL_CANCELLED: o.add("cancelled."); break;
      default: o.add("%s.", slotStateName(e.state)); break;
    }
    return;
  }
  switch (e.state) {
    case DE_FAILED: o.add("Probe DC/DC FAILED: "); dcdcFailText(o, l); o.add(". DC/DC stays off until probe dcdc rearm."); break;
    case DE_BENIGN:
      o.add("Probe DC/DC refused by the probe this boot: ");
      dcdcRefusal(o, e.result, e.det, false);
      o.add(" (not counted as a DC/DC failure).");
      break;
    case DE_AUTO: o.add("Probe DC/DC: auto push (probe ready)."); break;
    case DE_ADOPTED:
      o.add("Probe DC/DC: attempt %u found %s (not started in this station session): kept (auto on).", unsigned(e.id),
            orDash(link_dcdc_state_name(e.result)));
      break;
    case DE_RECONCILE_OFF:
      o.add("Probe DC/DC: attempt %u found %s (not started in this station session): off sent.", unsigned(e.id),
            orDash(link_dcdc_state_name(e.result)));
      break;
    case DE_ENDED: o.add("Probe DC/DC ended (id %u): %s, on %u s.", unsigned(e.id), orDash(link_dcdc_close_name(e.result)), unsigned(e.value)); break;
    case DE_REARM: o.add("Probe DC/DC: failure mark cleared; on again only by probe dcdc on or auto."); break;
    default: break;
  }
}
// The "dcdc" object statusJson() appends (see json()).
inline void dcdcJson(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  auto str = [&](const char *k, const char *v) { if (v) o.add(",\"%s\":\"%s\"", k, v); else o.add(",\"%s\":null", k); };
  const link_dcdc_t &b = l.probe.dcdc;
  const bool known = l.probe.dcdcKnown;
  o.add(",\"dcdc\":{\"support\":");
  if (l.dcdcSupported()) o.add("\"remote\""); else if (l.dcdcLacking()) o.add("\"none\""); else o.add("null");
  if (known) o.add(",\"dry\":%s", b.dry ? "true" : "false"); else o.add(",\"dry\":null");
  str("state", known ? link_dcdc_state_name(b.state) : nullptr);
  str("wait", known && b.state == LINK_DCS_WAIT ? link_dcdc_wait_name(b.wait) : nullptr);
  if (known) o.add(",\"left\":%u,\"attempt\":", unsigned(b.left)); else o.add(",\"left\":null,\"attempt\":");
  if (known && b.attempt) o.add("%u", unsigned(b.attempt)); else o.add("null");
  if (known) o.add(",\"onS\":%u,\"keep\":%s,\"lease\":%s", unsigned(b.on_s), b.flags & LINK_DCB_KEEP ? "true" : "false",
                   b.flags & LINK_DCB_LEASE ? "true" : "false");
  else o.add(",\"onS\":null,\"keep\":null,\"lease\":null");
  str("close", known ? link_dcdc_close_name(b.close) : nullptr);
  const bool refused = known && b.state == LINK_DCS_REFUSED;
  str("refused", refused ? link_dcdc_ref_name(b.refusal) : nullptr);
  if (refused && b.src) o.add(",\"src\":%u", unsigned(b.src)); else o.add(",\"src\":null");
  if (known) o.add(",\"openAtBoot\":%s", b.flags & LINK_DCB_OPEN_AT_BOOT ? "true" : "false"); else o.add(",\"openAtBoot\":null");
  o.add(",\"auto\":%s,\"failed\":%s,\"fail\":", l.dcdcAuto() ? "true" : "false", l.dcdcFailed() ? "true" : "false");
  if (!l.dcdcFailed()) o.add("null");
  else {
    const uint8_t kind = uint8_t(l.dcdc.rec.reason >> 4), reason = uint8_t(l.dcdc.rec.reason & 15u);
    switch (kind) {
      case DF_REBOOT: o.add("\"reboot\""); break;
      case DF_LINK: o.add("\"link\""); break;
      case DF_REVERT: o.add("\"revert %s\"", orDash(link_dcdc_close_name(reason))); break;
      case DF_PROBE: o.add("\"probe %s\"", orDash(link_dcdc_ref_name(reason))); break;
      case DF_QUALITY: o.add("\"quality\""); break;
      default: o.add("\"?\""); break;
    }
  }
  const DcdcRecord &r = l.dcdc.rec;
  o.add(",\"last\":");
  if (!r.id) { o.add("null}"); return; }
  o.add("{\"id\":%u,\"mode\":\"%s\",\"lease\":%u,\"outcome\":\"%s\",\"reason\":", unsigned(r.id), r.mode ? "on" : "off",
        unsigned(r.lease), dcdcOutcomeName(r.outcome));
  if (r.outcome == DO_OK) o.add("\"%s\"", orDash(link_dcdc_close_name(r.reason))); else o.add("null");
  o.add(",\"boot\":%u,\"startS\":%lu,\"onS\":%u}}", unsigned(r.startBoot), static_cast<unsigned long>(r.startS),
        unsigned(r.outcome == DO_OPEN ? l.dcdc.onS : r.onS));
}

// The line loop() prints when Link::eventGeneration changes (Link::lastEvent).
inline void eventLine(Out &o, const StationLink::Link &l) {
  using namespace StationLink;
  const LastEvent &e = l.lastEvent;
  if (e.kind == EV_DCDC || (e.kind == EV_SLOT && e.op == LINK_D_DCDC)) { dcdcEventLine(o, l); return; }
  if (e.kind == EV_PARAM) {
    switch (e.state) {
      case PS_IN_SYNC:
        o.add("Probe parameters %04X confirmed (%u changed from the defaults).", unsigned(l.desiredId), changed(l.desired));
        break;
      case PS_DEFAULTS: o.add("Probe parameters: the probe runs its built-in values."); break;
      case PS_FAILED_LINK:
        o.add("Probe parameters FAILED: the link was lost within %lu s of applying them; the probe runs its defaults. Change a "
              "value or use probe config retry.", static_cast<unsigned long>(LINK_CFG_PROBATION_US / 1000000u));
        break;
      case PS_FAILED_RESTART:
        o.add("Probe parameters FAILED: the probe restarted twice after taking them; it runs its defaults. Change a value or use "
              "probe config retry.");
        break;
      case PS_FAILED_NO_ANSWER:
        o.add("Probe parameters FAILED: no answer after %u tries; trying again at the probe's next wake.", unsigned(SENDS_MAX));
        break;
      case PS_REJECTED:
        o.add("Probe parameters REJECTED by the probe: %s out of its range; it runs its defaults.", link_cfg_name(e.det));
        break;
      case PS_LAYOUT: o.add("Probe parameters not supported by the probe (another parameter layout); it runs its defaults."); break;
      case PS_CONFLICT:
        o.add("Probe parameters CONFLICT: another station is paired to this probe (it answers it or changed its parameters). "
              "READY stays low. Pair only one station (probe pair).");
        break;
      case PS_UNKNOWN_SET:
        o.add("Probe keeps unknown parameters and does not take its defaults: READY stays low. Use probe reset or remove the "
              "battery.");
        break;
      default: o.add("Probe parameters: "); state(o, l); o.add("."); break;
    }
    return;
  }
  if (e.kind != EV_SLOT) return;
  if (e.id) o.add("Probe directive %u ", unsigned(e.id));
  else o.add("Probe directive ");  // never sent (expired, cancelled, unsupported before a send): no id yet
  directiveName(o, l, e.op);
  switch (e.state) {
    case SL_RUNNING: o.add(": running."); break;
    case SL_ACCEPTED: o.add(": accepted, the probe restarts once its contact is open."); break;
    case SL_DONE: o.add(e.op == LINK_D_RESET ? ": done (probe restarted)." : ": done."); break;
    case SL_ENDED: o.add(": ended."); break;
    case SL_FAILED:
      o.add(e.result == LINK_DR_BUSY ? ": failed (the probe stayed busy for %u tries)." : ": failed (no answer after %u tries).",
            unsigned(SENDS_MAX));
      break;
    case SL_REJECTED: o.add(": rejected (out of the probe's range)."); break;
    case SL_UNSUPPORTED:
      o.add(e.det == LINK_DU_BUILD ? ": unsupported (no simulator in this probe image)." : ": unsupported by the probe.");
      break;
    case SL_EXPIRED: o.add(": expired (not delivered within %lu s).", static_cast<unsigned long>(EXPIRE_US / 1000000u)); break;
    case SL_CANCELLED: o.add(": cancelled (probe sleep)."); break;
    default: o.add(": %s.", slotStateName(e.state)); break;
  }
}
// One line of `probe status`.
inline void statusLine(Out &o, const StationLink::Link &l, uint32_t now) {
  o.add("Parameters desired=");
  if (l.desiredId) o.add("%04X", unsigned(l.desiredId)); else o.add("defaults");
  o.add(" probe=");
  if (l.probe.tailKnown && l.probeSource() != LINK_SRC_DEFAULTS) o.add("%04X %s", unsigned(l.probe.tail.cfg_id), sourceName(l.probeSource()));
  else if (l.probe.tailKnown) o.add("defaults");
  else o.add("?");
  o.add(" revert=%s state=", l.probe.tailKnown ? revertName(l.probeRevert()) : "?");
  state(o, l);
  o.add(" sends=%u/%u |", unsigned(l.ps.sends), unsigned(StationLink::SENDS_MAX));
  for (uint8_t i = 0; i < StationLink::SLOTS; ++i) {
    const StationLink::Slot &s = l.slot[i];
    o.add(" %s=", slotName(i));
    if (s.state == StationLink::SL_NONE) o.add("-");
    else if (s.state == StationLink::SL_RUNNING && i == StationLink::SLOT_DCDC) o.add("on %u s", dcdcOnS(l));
    else if (s.state == StationLink::SL_RUNNING) o.add("running %lu s", static_cast<unsigned long>((l.awakeLeftUs(now) + 999999u) / 1000000u));
    else o.add("%s", slotStateName(s.state));
  }
  const StationLink::Stats &c = l.stats;
  o.add(" | checkins=%lu one_way=%lu directives=%lu queries=%lu", static_cast<unsigned long>(c.checkins),
        static_cast<unsigned long>(c.oneWay), static_cast<unsigned long>(c.directives), static_cast<unsigned long>(c.queries));
}
inline void jsonState(Out &o, const StationLink::Link &l) {
  char text[96];
  Out t(text, sizeof text);
  state(t, l);
  o.add("\"%s\"", text);  // fixed texts and parameter names: nothing to escape
}
// The fields statusJson() appends (starting with a comma): setup, params, directives, checkins, oneWay, dcdc.
inline void json(Out &o, const StationLink::Link &l, uint32_t now) {
  using namespace StationLink;
  const char *setup = setupName(l.setupReason());
  if (setup) o.add(",\"setup\":\"%s\"", setup); else o.add(",\"setup\":null");
  o.add(",\"params\":{\"state\":");
  jsonState(o, l);
  static const char *const marks[] = {nullptr, "no answer", "link lost on probation", "probe restarted", "rejected",
                                      "other layout", "conflict", "defaults refused"};
  const char *mark = l.ps.mark < sizeof marks / sizeof marks[0] ? marks[l.ps.mark] : nullptr;
  if (!mark) o.add(",\"reason\":null");
  else if (l.ps.mark == PM_REJECTED) o.add(",\"reason\":\"%s: %s\"", mark, link_cfg_name(l.ps.markField));
  else o.add(",\"reason\":\"%s\"", mark);
  if (l.desiredId) o.add(",\"desired\":\"%04X\"", unsigned(l.desiredId)); else o.add(",\"desired\":null");
  const bool known = l.probe.tailKnown;
  if (known && l.probeSource() != LINK_SRC_DEFAULTS) o.add(",\"probe\":\"%04X\"", unsigned(l.probe.tail.cfg_id));
  else o.add(",\"probe\":null");
  if (known) o.add(",\"source\":\"%s\",\"revert\":\"%s\",\"layout\":%u", sourceName(l.probeSource()), revertName(l.probeRevert()),
                   unsigned(l.probe.tail.layout));
  else o.add(",\"source\":null,\"revert\":null,\"layout\":null");
  o.add(",\"sends\":%u,\"rows\":[", unsigned(l.ps.sends));
  for (unsigned i = 0; i < LINK_CFG_N; ++i) {
    link_cfg_range_t r;
    link_cfg_field(i, &r);
    const uint16_t d = l.desired.value(i);
    uint16_t pv = 0;
    o.add("%s[\"%s\",\"%s\",", i ? "," : "", link_cfg_name(i), link_cfg_unit(i));
    if (d == LINK_CFG_DEFAULT) o.add("null"); else o.add("%u", unsigned(d));
    o.add(",%u,%u,%u,%s,", unsigned(r.def), unsigned(r.min), unsigned(r.max), r.zero_ok ? "true" : "false");
    if (probeValue(l, i, pv)) o.add("%u]", unsigned(pv)); else o.add("null]");
  }
  o.add("]},\"directives\":{");
  for (uint8_t i = 0; i < SLOTS; ++i) {
    const Slot &s = l.slot[i];
    o.add("%s\"%s\":{\"state\":\"%s\"", i ? "," : "", slotName(i), slotStateName(s.state));
    if (s.state != SL_NONE) o.add(",\"id\":%u,\"tries\":%u,\"arg\":%u,\"det\":%u", unsigned(s.id), unsigned(s.tries), unsigned(s.arg),
                                  unsigned(s.det));
    if (i == SLOT_AWAKE && s.state == SL_RUNNING)
      o.add(",\"units\":%u,\"left\":%lu", unsigned(s.arg), static_cast<unsigned long>((l.awakeLeftUs(now) + 999999u) / 1000000u));
    o.add("}");
  }
  o.add("},\"checkins\":%lu,\"oneWay\":%lu", static_cast<unsigned long>(l.stats.checkins), static_cast<unsigned long>(l.stats.oneWay));
  dcdcJson(o, l);
}

}  // namespace ProbeParamText

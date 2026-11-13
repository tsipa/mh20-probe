// Service Wi-Fi policy of the station (portable, host-tested by tests/service_wasm.cpp; the
// legacy receiver firmware/probe_rx keeps its own ServicePolicy.h).
//
// Phases of the service network (Wi-Fi + web page, ServiceWeb.h):
//   BOOT     from power-up (every restart) until the paired probe is first seen: Wi-Fi on.
//   OFF      Wi-Fi off.
//   SERVICE  service mode: Wi-Fi on until IDLE_MS pass without a web request. Entered from
//            any phase by the service gesture (the paired probe's contact held closed for
//            60 s, counted by StationLink in Stats::serviceHolds); every web request and
//            every further gesture restarts the timer. The station reports it to the probe
//            (LINK_R_SERVICE in its ACKs), which then blinks fast.
// The phase never decides the machine outputs or the probe link: the station keeps waking
// and serving the probe and READY follows the link rules whether Wi-Fi is on or off.
// Outputs are off only in maintenance (station firmware upload, settings saved, restart
// requested: until the restart) and while flash is written (outputsEnabled()).
// While an upload or a restart runs (busy), Wi-Fi is never switched off: the boot window
// stays open (it closes right after the upload if the probe was seen meanwhile) and the
// idle timer restarts; maintenance keeps Wi-Fi on until the restart.
//
// Time is millis(); differences are signed, so the counter may wrap.
#pragma once
#include <stdint.h>

namespace StationService {

constexpr uint32_t IDLE_MS = 600000;     // service Wi-Fi off after 10 minutes without a request
constexpr uint32_t RECOVERY_MS = 15000;  // client mode: recovery access point after 15 s offline

enum Phase : uint8_t { BOOT = 0, OFF = 1, SERVICE = 2 };
// update() results, a bit mask (for the serial messages).
enum : uint8_t {
  EV_BOOT_END = 1,      // the probe was seen: boot window over, Wi-Fi off
  EV_SERVICE_ON = 2,    // gesture: service mode entered, Wi-Fi on
  EV_SERVICE_AGAIN = 4, // gesture while in service mode: idle timer restarted
  EV_IDLE_OFF = 8       // IDLE_MS without a request: Wi-Fi off
};

inline const char *phaseName(Phase p) { return p == SERVICE ? "service" : p == BOOT ? "boot" : "off"; }

class Policy {
 public:
  Phase phase = BOOT;
  bool maintenance = false;
  uint32_t activityMs = 0;  // SERVICE: last request, gesture or busy moment
  uint32_t seenFrames = 0, seenHolds = 0;  // StationLink counters already handled

  bool networkWanted() const { return phase != OFF; }
  bool serviceMode() const { return phase == SERVICE; }
  bool outputsAllowed() const { return !maintenance; }
  // Loop-task watchdog (station.ino serviceWatchdog): only while the network is off and stays
  // off in this pass (online: it runs now), so startNetwork(), stopNetwork() and the web server
  // never run under it, and not in maintenance.
  bool loopWatchdogWanted(bool online) const { return outputsAllowed() && !networkWanted() && !online; }
  // The sketch's output enable (station.ino driveLocked): the link and the platform guards.
  // Wi-Fi is no input. flashBusy: an NVS write or a probe bundle upload stalls the radio
  // task (flash cache off), so READY must not promise the latency budget meanwhile.
  bool outputsEnabled(bool linkReady, bool radioAlive, bool guardRunning, bool flashBusy) const {
    return linkReady && radioAlive && guardRunning && outputsAllowed() && !flashBusy;
  }

  // One loop() pass: framesOk and serviceHolds from the StationLink snapshot, busy = an
  // upload or a restart is in progress. Returns EV_* bits.
  uint8_t update(uint32_t framesOk, uint32_t serviceHolds, uint32_t nowMs, bool busy) {
    uint8_t ev = 0;
    if (serviceHolds != seenHolds) {
      seenHolds = serviceHolds;
      ev |= phase == SERVICE ? EV_SERVICE_AGAIN : EV_SERVICE_ON;
      phase = SERVICE;
      activityMs = nowMs;
    }
    if (framesOk != seenFrames) {
      // Frames seen while the boot window is held open (busy, maintenance) still count: it
      // closes at the first pass after the upload ends.
      if (phase != BOOT || (!busy && !maintenance)) seenFrames = framesOk;
      if (phase == BOOT && !busy && !maintenance) { phase = OFF; ev |= EV_BOOT_END; }
    }
    if (phase == SERVICE) {
      if (busy || maintenance) activityMs = nowMs;
      else if (int32_t(nowMs - activityMs) >= int32_t(IDLE_MS)) { phase = OFF; ev |= EV_IDLE_OFF; }
    }
    return ev;
  }
  // An authenticated web request.
  void request(uint32_t nowMs) {
    if (phase == SERVICE) activityMs = nowMs;
  }
  // Milliseconds until the idle timeout (SERVICE only, else 0).
  uint32_t idleLeftMs(uint32_t nowMs) const {
    if (phase != SERVICE) return 0;
    const int32_t used = int32_t(nowMs - activityMs);
    return used <= 0 ? IDLE_MS : used >= int32_t(IDLE_MS) ? 0 : IDLE_MS - uint32_t(used);
  }
  // Station firmware upload or restart: outputs off until the restart. Only while the
  // network runs (requests arrive only then).
  bool beginUpdate() {
    if (!networkWanted()) return false;
    maintenance = true;
    return true;
  }
  bool recoveryAllowed(bool apActive, uint32_t nowMs, uint32_t lastConnectedMs) const {
    return networkWanted() && !apActive && uint32_t(nowMs - lastConnectedMs) >= RECOVERY_MS;
  }
};

}  // namespace StationService

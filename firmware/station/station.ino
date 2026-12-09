// Station for the CC1310 probe board: classic ESP32 DevKit + CC1101 (26 MHz crystal) in
// packet mode. Protocol: docs/probe-link.md. Link logic: StationLink.h (host-tested).
// Radio driver and reply timing: Cc1101Packet.h. Not yet compiled with arduino-cli or run
// on hardware.
//
// Tasks (both on core 1, where the Arduino loop and the output guard ISR run):
//   radio task (high priority)  owns the CC1101: Cc1101::StationRadio (Cc1101Packet.h,
//                               host-tested). Woken by GDO0 edges, by an esp_timer at the
//                               next link deadline, or every 10 ms. Drains received
//                               packets, answers reply windows, sends WAKE, recalibrates,
//                               recovers the radio, drives the outputs.
//   loop() (priority 1)         watchdog, outputs refresh, service Wi-Fi policy, web server
//                               and UART (ServiceWeb.h), NVS, display snapshot, status.
// The Wi-Fi driver, lwIP, esp_timer and the display task run on core 0. The service Wi-Fi
// (ServicePolicy.h) never pauses the probe link or the outputs: the radio task preempts
// loop() and its web server at once. What can still delay the radio task: the short
// linkLock sections of loop() and the web hooks (a copy or a few fields), and every flash
// write (NVS, probe bundle, station firmware), which stops all code running from flash;
// the outputs are held LOW for those (flashBusy, bundleWriting, maintenance).
// Every StationLink access and every output write happens under linkLock (a spinlock),
// so a stale state can never overwrite a fresh trip. The outputs are active only while
// the radio task runs (StationRadio::alive).
#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <esp_partition.h>
#include <driver/gpio.h>
#include <hal/gpio_ll.h>
#include "LinkProtocol.h"
#include "ProbeImageFormat.h"
#include "StationLink.h"
#include "Cc1101Packet.h"
#include "ProbeBundleStore.h"
#include "MachineOutputs.h"
#include "DisplayPanel.h"
#include "ServiceWeb.h"
#include "ProbeParamText.h"
#include "LinkStatsText.h"

constexpr int PIN_SCK = 18, PIN_MISO = 19, PIN_MOSI = 23, PIN_CS = 5;
constexpr int PIN_GDO0 = 26; // IOCFG0 = 0x06: high from sync word to end of packet
constexpr gpio_num_t GDO0_GPIO = gpio_num_t(PIN_GDO0);
static_assert(PIN_MISO < 32 && PIN_GDO0 < 32, "levels are read from GPIO.in");
constexpr uint32_t SPI_HZ = 4000000;     // burst access without gaps allows up to 6.5 MHz
constexpr uint32_t XTAL_HZ = Cc1101::LINK_PHY.xtalHz;
// Loop-task watchdog, armed only while the service Wi-Fi is off and not about to start, and
// the station is not in maintenance (StationService::Policy::loopWatchdogWanted). The longest
// legitimate loop pass is then an NVS write, far below this; the Wi-Fi start and stop never
// run under it.
constexpr uint32_t LOOP_WDT_TIMEOUT_MS = 2000;
// SO goes low within microseconds while the CC1101 crystal runs. Long waits only in
// setup() after SRES; later a stuck SO line fails an access within 1 ms.
constexpr uint32_t CHIP_READY_SETUP_US = 100000, CHIP_READY_RUN_US = 1000;
// Highest priority on core 1 (the loop runs at 1); Wi-Fi and esp_timer live on core 0.
// Recalibration policy and packet handling: Cc1101::StationRadio.
constexpr UBaseType_t RADIO_PRIORITY = 20;
constexpr uint32_t RADIO_IDLE_MS = 10;
constexpr uint32_t EV_EDGE = 1, EV_TIMER = 2, EV_KICK = 4;

// CC1101 SPI port for Cc1101Packet.h.
struct EspPort {
  uint32_t readyUs = CHIP_READY_SETUP_US;
  bool select() {
    SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_CS, LOW);
    // MISO belongs to the SPI peripheral, so its level comes from the input register.
    const uint32_t start = micros();
    while ((GPIO.in >> PIN_MISO) & 1) {
      if (uint32_t(micros() - start) > readyUs) { deselect(); return false; }
    }
    return true;
  }
  void deselect() { digitalWrite(PIN_CS, HIGH); SPI.endTransaction(); }
  uint8_t xfer(uint8_t b) { return SPI.transfer(b); }
  void block(const uint8_t *tx, uint8_t *rx, size_t n) { SPI.transferBytes(tx, rx, n); }
  void waitUs(uint32_t us) { delayMicroseconds(us); }
};

// Probe bundles live raw in the "spiffs" partition (no file system), memory-mapped for
// the OTA server.
struct PartitionFlash {
  const esp_partition_t *part = nullptr;
  esp_partition_mmap_handle_t handle = 0;
  const void *view = nullptr;
  bool begin() {
    part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, "spiffs");
    return part != nullptr;
  }
  size_t size() const { return part ? part->size : 0; }
  bool erase(uint32_t offset, uint32_t len) { return part && esp_partition_erase_range(part, offset, len) == ESP_OK; }
  bool write(uint32_t offset, const uint8_t *d, size_t n) { return part && esp_partition_write(part, offset, d, n) == ESP_OK; }
  const uint8_t *map() {
    if (!view && part && esp_partition_mmap(part, 0, part->size, ESP_PARTITION_MMAP_DATA, &view, &handle) != ESP_OK) view = nullptr;
    return static_cast<const uint8_t *>(view);
  }
  void unmap() {
    if (view) { esp_partition_munmap(handle); view = nullptr; }
  }
};

void driveLocked(uint32_t now);

PartitionFlash bundleFlash;
ProbeBundleStore<PartitionFlash> bundleStore(bundleFlash);
StationLink::Link probeLink;
portMUX_TYPE linkLock = portMUX_INITIALIZER_UNLOCKED; // probeLink + output writes
portMUX_TYPE isrLock = portMUX_INITIALIZER_UNLOCKED;  // gdoEdges
Cc1101::GdoEdges gdoEdges;                            // written by gdo0Edge()
TaskHandle_t radioTask = nullptr;
esp_timer_handle_t linkTimer = nullptr;

// Platform of Cc1101::StationRadio.
struct EspRadioHal {
  EspPort port;
  uint32_t now() { return micros(); }
  bool gdo0() { return (GPIO.in >> PIN_GDO0) & 1; }
  void edges(Cc1101::GdoEdges &e) {
    portENTER_CRITICAL(&isrLock);
    e = gdoEdges;
    portEXIT_CRITICAL(&isrLock);
  }
  void lock() { portENTER_CRITICAL(&linkLock); }
  void unlock() { portEXIT_CRITICAL(&linkLock); }
  void drive(uint32_t now) { driveLocked(now); }
  void edgeIrq(bool on) {
    if (!on) { gpio_intr_disable(GDO0_GPIO); return; }
    portENTER_CRITICAL(&isrLock);
    gdoEdges.rearm();
    portEXIT_CRITICAL(&isrLock);
    gpio_intr_enable(GDO0_GPIO);
  }
};
EspRadioHal radioHal;
Cc1101::StationRadio<EspRadioHal> radio(radioHal, probeLink);
// Outputs.
hw_timer_t *guardTimer = nullptr;
bool guardRunning = false; // The guard interrupt was seen counting; required for active outputs.
MachineOutputs::Guard outputGuardState; // Refreshed by driveLocked(), counted by outputGuard().
volatile bool flashBusy = false;        // outputs held LOW around NVS writes
volatile bool bundleWriting = false;    // and while a probe bundle upload writes flash
bool watchdogWanted = false, watchdogArmed = false;
bool radioOk = false;
// Loop only.
uint32_t savedPairGeneration = 0, seenFrames = 0, rateAt = 0, rateFrames = 0, lastTouchMs = 0, seenClosures = 0;
// Touch statistics in NVS (Link::touches): generation last written, millis() of the last try.
uint32_t savedTouchGeneration = 0, touchSavedAtMs = 0;
constexpr uint32_t TOUCH_SAVE_MS = 600000;  // automatic writes at most every 10 minutes
// The probe's desired parameter set in NVS (Link::desired, one 28-byte blob): generation last written,
// millis() of the last try (a failed write is retried by loop() while READY is low anyway).
uint32_t savedCfgGeneration = 0, cfgSavedAtMs = 0, seenEventGeneration = 0;
constexpr uint32_t CFG_RETRY_MS = 10000;
// The probe's DC/DC record in NVS (Link::dcdc.rec, one 24-byte blob "probe-dcdc"/"last"): generation last
// written, millis() of the last try. Operator commands write at once; attempts, outcomes and failure marks are
// written by loop() while READY is low anyway, at most every CFG_RETRY_MS.
uint32_t savedDcdcGeneration = 0, dcdcSavedAtMs = 0;
bool serviceShown = false;  // service mode reported to the probe (LINK_R_SERVICE)
uint16_t framesPerSecond = 0;
// Link metrics (LinkStatsText.h): loop() closes a window every LINK_WINDOW_MS (the link's and the
// radio task's) and prints two lines; lastRadio is the radio task's last closed window.
constexpr uint32_t LINK_WINDOW_MS = 60000;
StationLink::RadioWindow lastRadio;

// Reset note (unchanged from firmware/probe_rx). Power-on leaves the GPIOs high
// impedance. A panic or software restart is only a CPU reset: the GPIO output registers
// keep their last values until firmware writes them again. The task-watchdog path is
// safe because the output guard has already forced both outputs LOW; after an exception,
// abort, stack overflow or interrupt-watchdog reset, a closed loop and READY stay HIGH
// until the constructor below runs, a fraction of a second later. Closing that gap needs
// a refreshed enable signal in firmware together with a matching output driver.
struct EarlyOutputsLow {
  EarlyOutputsLow() { MachineOutputs::forceLow(); } // Global constructor: runs before app_main().
} earlyOutputsLow;

// Called by the task-watchdog interrupt before it panics (weak in ESP-IDF 5.x).
extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) { MachineOutputs::forceLow(); }

// Independent of the tasks: opens both outputs if they have not been re-evaluated recently.
void IRAM_ATTR outputGuard() {
  if (outputGuardState.tick()) MachineOutputs::forceLow();
}

// GDO0 rises at a sync word (RX: a packet starts; TX: ours is on air) and falls at the
// end of the packet. Stamp it and wake the radio task; it preempts loop() at once.
// Registered with the IRAM GPIO ISR service (attachGdo0), so it also runs while an NVS
// write has the flash cache disabled: everything it calls must be in IRAM or inlined
// (esp_timer_get_time() is, Arduino's micros() need not be; same counter).
void IRAM_ATTR gdo0Edge(void *) {
  const uint32_t now = uint32_t(esp_timer_get_time());
  const bool high = (GPIO.in >> PIN_GDO0) & 1;
  portENTER_CRITICAL_ISR(&isrLock);
  const bool storm = gdoEdges.record(high, now);
  portEXIT_CRITICAL_ISR(&isrLock);
  // GDO0 lost its configuration (135 kHz clock): stop the interrupt before it starves the
  // core; the radio task reconfigures the radio and enables it again.
  if (storm) gpio_ll_intr_disable(&GPIO, PIN_GDO0);
  BaseType_t woken = pdFALSE;
  if (radioTask) xTaskNotifyFromISR(radioTask, EV_EDGE, eSetBits, &woken);
  if (woken == pdTRUE) portYIELD_FROM_ISR();
}

// IRAM GPIO ISR service (Arduino's attachInterrupt dispatcher is not in IRAM by default,
// so its edges would wait out flash writes and collapse into one). Every handler on this
// service then runs with the flash cache off too: do not add attachInterrupt() handlers.
bool attachGdo0() {
  const esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;  // INVALID_STATE: already installed
  return gpio_set_intr_type(GDO0_GPIO, GPIO_INTR_ANYEDGE) == ESP_OK &&
         gpio_isr_handler_add(GDO0_GPIO, gdo0Edge, nullptr) == ESP_OK && gpio_intr_enable(GDO0_GPIO) == ESP_OK;
}

void deadlineFired(void *) {
  if (radioTask) xTaskNotify(radioTask, EV_TIMER, eSetBits);
}

void kickRadio() {
  if (radioTask) xTaskNotify(radioTask, EV_KICK, eSetBits);
}

void startOutputGuard() {
  guardTimer = timerBegin(1000000); // Called from setup(): the interrupt runs on core 1.
  if (guardTimer) {
    timerAttachInterrupt(guardTimer, outputGuard);
    timerAlarm(guardTimer, MachineOutputs::GUARD_PERIOD_US, true, 0);
    // Enable the outputs only after the interrupt has been seen counting (about 4 ticks).
    outputGuardState.refresh();
    delay((MachineOutputs::Guard::START_TICKS + 2) * MachineOutputs::GUARD_PERIOD_US / 1000);
    guardRunning = outputGuardState.running();
  }
  if (!guardRunning) Serial.println("Output guard timer unavailable; machine outputs stay LOW.");
}

void configureWatchdog() {
  // Only the loop task is watched (no idle-task checks), and a timeout resets the chip.
  esp_task_wdt_config_t config = {};
  config.timeout_ms = LOOP_WDT_TIMEOUT_MS;
  config.idle_core_mask = 0;
  config.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&config) != ESP_OK) esp_task_wdt_init(&config);
}

// Arm the watchdog only while the service Wi-Fi is off and not about to start, and the
// station is not in maintenance: the Wi-Fi start (WiFi.mode, softAP, WiFi.begin), the web
// server and an upload can block loop() for seconds. loop() calls this at the top of a pass and
// again after the policy update, so a pass that switches to SERVICE disarms it before
// ServiceWeb::poll() starts the network. The outputs do not depend on loop() meanwhile: the
// radio task drives and refreshes them on its own, and the output guard forces them LOW if
// neither does.
void serviceWatchdog() {
  const bool wanted = ServiceWeb::policy.loopWatchdogWanted(ServiceWeb::online);
  if (wanted != watchdogWanted) {
    watchdogWanted = wanted;
    if (wanted) {
      watchdogArmed = esp_task_wdt_add(nullptr) == ESP_OK;
      if (!watchdogArmed) Serial.println("Loop watchdog unavailable.");
    } else if (watchdogArmed) {
      esp_task_wdt_delete(nullptr);
      watchdogArmed = false;
    }
  }
  if (watchdogArmed) esp_task_wdt_reset();
}

// Caller holds linkLock. Evaluates both outputs from the link state at `now` and
// refreshes the output guard. A stalled radio task disables them (its link state is stale).
// The service Wi-Fi is no input (StationService::Policy::outputsEnabled, host-tested).
void driveLocked(uint32_t now) {
  outputGuardState.refresh(); // Before any output can go HIGH.
  const bool enabled = ServiceWeb::policy.outputsEnabled(probeLink.ready(now), radio.alive(now), guardRunning,
                                                         flashBusy || bundleWriting);
  MachineOutputs::write(MachineOutputs::levels(enabled, probeLink.contact(now)));
}

void driveMachine() {
  portENTER_CRITICAL(&linkLock);
  driveLocked(micros());
  portEXIT_CRITICAL(&linkLock);
}

void safeServiceOutputs() {
  portENTER_CRITICAL(&linkLock);
  MachineOutputs::write(MachineOutputs::levels(false, false));
  portEXIT_CRITICAL(&linkLock);
}

// NVS writes disable the flash cache and stall the radio task: hold both outputs LOW
// for the duration (READY drops briefly, e.g. when a new probe is paired).
void beginFlashWrite() { flashBusy = true; driveMachine(); }
void endFlashWrite() { flashBusy = false; driveMachine(); }

bool saveLinkSetting(const char *key, uint32_t value, bool isBool) {
  beginFlashWrite();
  Preferences prefs;
  bool ok = prefs.begin("probe-link", false);
  if (ok) {
    ok = isBool ? prefs.putBool(key, value != 0) == 1 : prefs.putUInt(key, value) == sizeof(uint32_t);
    prefs.end();
  }
  endFlashWrite();
  return ok;
}

void loadLinkSettings() {
  Preferences prefs;
  bool paired = false;
  uint32_t id = 0, latency = 0;
  if (prefs.begin("probe-link", true)) { // Fails harmlessly on the first boot.
    paired = prefs.getBool("paired", false); id = prefs.getUInt("id", 0); latency = prefs.getUInt("latency", 0);
    prefs.end();
  }
  probeLink.setPairing(paired, id);
  if (latency) probeLink.setLatency(true, latency);
  savedPairGeneration = probeLink.pairGeneration;
  StationLink::TouchStats touches;
  if (prefs.begin("probe-stats", true)) {
    if (prefs.getBytesLength("touch") == sizeof(touches)) prefs.getBytes("touch", &touches, sizeof(touches));
    prefs.end();
  }
  probeLink.setTouchStats(touches);  // a blob of another layout: counting starts from zero
  savedTouchGeneration = probeLink.touchGeneration;
  // The operator's desired probe parameters (StationLink::DesiredConfig). Invalid data (another blob
  // version, an interrupted write, a value out of range) gives the probe's defaults.
  StationLink::DesiredConfig desired;
  bool stored = false;
  if (prefs.begin("probe-cfg", true)) {
    stored = prefs.getBytesLength("desired") == sizeof(desired) && prefs.getBytes("desired", &desired, sizeof(desired)) == sizeof(desired);
    if (!stored && prefs.getBytesLength("desired")) Serial.println("Saved probe parameters invalid or from another version: the probe uses its defaults.");
    prefs.end();
  }
  if (stored && !desired.valid()) {
    Serial.println("Saved probe parameters invalid or from another version: the probe uses its defaults.");
    desired = StationLink::DesiredConfig();
  }
  probeLink.setDesired(desired);
  savedCfgGeneration = probeLink.cfgGeneration;
  // The probe's DC/DC record (StationLink::DcdcRecord) and the station's boot counter: counted once per boot,
  // here in setup() while the outputs are still LOW.
  StationLink::DcdcRecord rec;
  bool recStored = false, recPresent = false;
  uint32_t boots = 0;
  if (prefs.begin("probe-dcdc", true)) {
    boots = prefs.getUInt("boots", 0);
    recPresent = prefs.getBytesLength("last") != 0;
    recStored = prefs.getBytesLength("last") == sizeof(rec) && prefs.getBytes("last", &rec, sizeof(rec)) == sizeof(rec);
    prefs.end();
  }
  ++boots;
  beginFlashWrite();
  if (prefs.begin("probe-dcdc", false)) {
    prefs.putUInt("boots", boots);
    prefs.end();
  }
  endFlashWrite();
  probeLink.setDcdcBoot(boots);
  // setDcdcRecord() takes an invalid blob as a fresh record (auto off, no mark).
  if (!(recStored && probeLink.setDcdcRecord(rec)) && recPresent)
    Serial.println("Saved probe DC/DC record invalid or from another version: DC/DC auto off, no failure mark.");
  savedDcdcGeneration = probeLink.dcdc.recGeneration;
  seenEventGeneration = probeLink.eventGeneration;
}

// Writes the probe's DC/DC record (one fixed-size blob, rewritten in place) with the outputs held LOW
// (beginFlashWrite). Callers: `probe dcdc on|off|rearm|auto`, and loop() while READY is low anyway.
bool storeDcdc() {
  StationLink::DcdcRecord r;
  uint32_t generation;
  portENTER_CRITICAL(&linkLock);
  r = probeLink.dcdc.rec; generation = probeLink.dcdc.recGeneration;
  portEXIT_CRITICAL(&linkLock);
  dcdcSavedAtMs = millis();
  beginFlashWrite();
  Preferences prefs;
  bool ok = prefs.begin("probe-dcdc", false);
  if (ok) {
    ok = prefs.putBytes("last", &r, sizeof(r)) == sizeof(r);
    prefs.end();
  }
  endFlashWrite();
  if (ok) savedDcdcGeneration = generation;
  return ok;
}

// Writes the touch statistics (one fixed-size blob, rewritten in place) with the outputs held
// LOW (beginFlashWrite). Callers: `probe stats save|reset`, and loop() only while READY is low
// anyway, at most every TOUCH_SAVE_MS.
bool storeTouchStats() {
  StationLink::TouchStats t;
  uint32_t generation;
  portENTER_CRITICAL(&linkLock);
  t = probeLink.touches; generation = probeLink.touchGeneration;
  portEXIT_CRITICAL(&linkLock);
  touchSavedAtMs = millis();
  beginFlashWrite();
  Preferences prefs;
  bool ok = prefs.begin("probe-stats", false);
  if (ok) {
    ok = prefs.putBytes("touch", &t, sizeof(t)) == sizeof(t);
    prefs.end();
  }
  endFlashWrite();
  if (ok) savedTouchGeneration = generation;
  return ok;
}

// Writes the desired probe parameters (one fixed-size blob, rewritten in place) with the outputs
// held LOW (beginFlashWrite), like `probe latency`. Callers: `probe config set|default`, and loop()
// retrying a failed write while READY is low anyway.
bool storeDesired() {
  StationLink::DesiredConfig d;
  uint32_t generation;
  portENTER_CRITICAL(&linkLock);
  d = probeLink.desired; generation = probeLink.cfgGeneration;
  portEXIT_CRITICAL(&linkLock);
  cfgSavedAtMs = millis();
  beginFlashWrite();
  Preferences prefs;
  bool ok = prefs.begin("probe-cfg", false);
  if (ok) {
    ok = prefs.putBytes("desired", &d, sizeof(d)) == sizeof(d);
    prefs.end();
  }
  endFlashWrite();
  if (ok) savedCfgGeneration = generation;
  return ok;
}

// ---- Radio task --------------------------------------------------------------------------
void armDeadline(uint32_t us) {
  if (!linkTimer || us >= RADIO_IDLE_MS * 1000) return; // the idle wake-up covers it
  esp_timer_stop(linkTimer); // error if not running: harmless
  esp_timer_start_once(linkTimer, us < 20 ? 20 : us);
}

void radioMain(void *) {
  radio.begin();
  for (;;) {
    uint32_t bits = 0;
    xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(RADIO_IDLE_MS));
    armDeadline(radio.service());
  }
}

bool startRadio() {
  pinMode(PIN_CS, OUTPUT); digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_GDO0, INPUT);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  // Manual power-on reset: CS low/high pulse, then SRES once SO is low.
  delay(10); digitalWrite(PIN_CS, LOW); delayMicroseconds(10);
  digitalWrite(PIN_CS, HIGH); delayMicroseconds(40);
  Cc1101::strobe(radioHal.port, Cc1101::SRES); delay(2);
  uint8_t version = 0;
  if (!Cc1101::read(radioHal.port, Cc1101::VERSION, version) || version == 0 || version == 0xFF) {
    Serial.println("CC1101 not responding; check power/SPI wiring.");
    return false;
  }
  Serial.printf("CC1101 OK VERSION=0x%02X\n", version);
  if (!Cc1101::configure(radioHal.port, Cc1101::REGS, radio.pa)) {
    Serial.println("CC1101 register readback failed; check SPI wiring.");
    return false;
  }
  radioHal.port.readyUs = CHIP_READY_RUN_US;
  if (!Cc1101::restartRx(radioHal.port)) { Serial.println("CC1101 did not enter RX."); return false; }
  const Cc1101::Exp dr = Cc1101::drate(Cc1101::LINK_PHY), dev = Cc1101::deviation(Cc1101::LINK_PHY);
  Serial.printf("RX %lu Hz, %lu bps GFSK, deviation %lu Hz, filter %lu Hz\n",
                static_cast<unsigned long>(Cc1101::freqHz(Cc1101::freqWord(Cc1101::LINK_PHY), XTAL_HZ)),
                static_cast<unsigned long>(Cc1101::drateBps(dr, XTAL_HZ)),
                static_cast<unsigned long>(Cc1101::deviationHz(dev, XTAL_HZ)),
                static_cast<unsigned long>(Cc1101::chanbwHz(Cc1101::chanbw(Cc1101::LINK_PHY), XTAL_HZ)));
  return true;
}

// ---- Probe bundle and commands -------------------------------------------------------------
// A bundle upload erases and writes flash, which stalls the radio task: the outputs are LOW
// from bundleBegin() until bundleEnd() / bundleAbort().
void bundleWriteDone() { bundleWriting = false; driveMachine(); }
bool bundleBegin() {
  bundleWriting = true;
  portENTER_CRITICAL(&linkLock);
  probeLink.clearBundle(); // nothing reads the old mapping after this
  driveLocked(micros());
  portEXIT_CRITICAL(&linkLock);
  const bool ok = bundleStore.begin();
  if (!ok) bundleWriteDone();
  return ok;
}
bool bundleWrite(const uint8_t *data, size_t n) { return bundleStore.write(data, n); }
void bundleAbort() { bundleStore.abort(); bundleWriteDone(); }
const char *const ARMED_TEXT = "Update armed: it starts at the probe's next reply window while the probe is awake with "
                               "its contact open (the station wakes a sleeping probe within a minute; after probe sleep, "
                               "send probe wake first). READY stays low from the first transfer until the probe is back "
                               "with the result.";
bool bundleEnd(bool arm, String &message) {
  pbundle_info_t info;
  const uint8_t *b = bundleStore.finish(info);  // validation reads the mapped flash: no write
  bundleWriteDone();
  if (!b) { message = "Not a valid probe bundle (header, slot images or CRC). Nothing is armed."; return false; }
  StationLink::Result r = StationLink::RES_OK;
  portENTER_CRITICAL(&linkLock);
  probeLink.setBundle(b, info);
  if (arm) r = probeLink.arm();
  portEXIT_CRITICAL(&linkLock);
  kickRadio();
  char text[320];
  snprintf(text, sizeof(text), "Probe bundle %08lX stored (slot A image %lu bytes, slot B %lu bytes). %s",
           static_cast<unsigned long>(info.fw_version), static_cast<unsigned long>(info.size[0]),
           static_cast<unsigned long>(info.size[1]), arm && r == StationLink::RES_OK ? ARMED_TEXT : "Not armed.");
  message = text;
  Serial.println(text);
  return true;
}
bool armHook(bool on, String &message) {
  StationLink::Result r;
  portENTER_CRITICAL(&linkLock);
  r = probeLink.apply(on ? StationLink::CMD_UPDATE : StationLink::CMD_UPDATE_OFF, 0);
  portEXIT_CRITICAL(&linkLock);
  kickRadio();
  message = r == StationLink::RES_NO_BUNDLE ? "No valid probe bundle stored." : on ? ARMED_TEXT : "Update cancelled.";
  Serial.println(message);
  return r == StationLink::RES_OK;
}

const char *otaStateName(uint8_t s) {
  static const char *const names[] = {"idle", "offered", "transfer", "verify", "done", "failed"};
  return s < 6 ? names[s] : "?";
}
const char *otaStatusName(uint8_t s) {
  static const char *const names[] = {"OK", "CRC", "HEADER", "FLASH", "TIMEOUT", "SAME", "BUSY", "SLOT"};
  return s < 8 ? names[s] : s == StationLink::OTA_ST_RESTARTED ? "probe restarted" :
         s == StationLink::OTA_ST_OLD_VERSION ? "old version came back" : "none";
}

// Display/serial state code (DisplayPanel.h): the link state (StationLink::State) unless
// the platform has a fault. Without the output guard both outputs stay LOW, so a linked
// probe must not be shown as READY: report the fault instead (-4), except for a missing
// or stalled radio (-1) and maintenance (-3, outputs off until restart). The service Wi-Fi
// is shown separately (wifiStatus): it changes nothing here. radioAlive = radio.alive(now), taken with the
// snapshot under linkLock: checked later, the radio task's newer stamp would be compared with
// this old `now` and read as a stalled task.
int stationState(const StationLink::Link &st, uint32_t now, bool radioAlive) {
  int s;
  if (!radioOk || !radioAlive) s = -1;
  else if (ServiceWeb::policy.maintenance) s = -3;
  else s = st.state(now);
  return guardRunning || s == -1 || s == -3 ? s : -4;
}
const char *stateLabel(int s) {
  return s == 2 ? "TOUCH" : s == 1 ? "READY" : s == 3 ? "HOLD" : s == 4 ? "SLEEP" : s == 5 ? "WAKE_PAUSED" : s == 7 ? "LATE_TRIP" :
         s == 8 ? "PROBE_SETUP" :
         s == 6 ? "PROBE_UPDATE" : s == -1 ? "NO_RADIO" : s == -3 ? "MAINTENANCE" : s == -4 ? "OUTPUT_GUARD_FAULT" : "NO_LINK";
}

// The radio task runs on this core and cannot run under linkLock, so its liveness stamp is
// never newer than `now` here.
void snapshot(StationLink::Link &st, uint32_t &now, bool &radioAlive) {
  portENTER_CRITICAL(&linkLock);
  now = micros();
  st = probeLink;
  radioAlive = radio.alive(now);
  portEXIT_CRITICAL(&linkLock);
}

String jsonNumber(int value, bool valid) { return valid ? String(value) : String("null"); }
String jsonHex(uint32_t value, bool valid) {
  char text[16];
  snprintf(text, sizeof(text), "\"%08lX\"", static_cast<unsigned long>(value));
  return valid ? String(text) : String("null");
}
String statusJson() {
  static StationLink::Link st;  // static: about 1 KB, kept off the web task's stack
  uint32_t now;
  bool radioAlive;
  snapshot(st, now, radioAlive);
  const bool result = st.otaState >= StationLink::OTA_DONE && st.otaStatus != StationLink::OTA_ST_NONE;
  // Remote parameters and directives (setup, params, directives, checkins, oneWay, dcdc).
  static char params[2560];
  ProbeParamText::Out p(params, sizeof(params));
  ProbeParamText::json(p, st, now);
  // Link metrics of the last minute, totals, the probe's last RX quality report, the last loss.
  static char metrics[1536];
  ProbeParamText::Out m(metrics, sizeof(metrics));
  LinkStatsText::json(m, st, lastRadio, now);
  return String("{\"state\":\"") + stateLabel(stationState(st, now, radioAlive)) + "\",\"paired\":" + (st.paired ? "true" : "false") +
    ",\"wifi\":\"" + StationService::phaseName(ServiceWeb::policy.phase) + "\",\"serviceLeft\":" +
    String((ServiceWeb::policy.idleLeftMs(millis()) + 999) / 1000) +
    ",\"id\":" + jsonHex(st.pairedId, st.paired) + ",\"link\":" + (st.linked(now) ? "true" : "false") +
    ",\"contact\":" + (st.contact(now) ? "true" : "false") +
    ",\"rssi\":" + jsonNumber(st.probe.rssi, st.probe.rssi != LINK_RSSI_NONE) +
    ",\"probeRssi\":" + jsonNumber(st.probe.probeRssi, st.probe.probeRssi != LINK_RSSI_NONE) +
    ",\"battery\":" + String(st.probe.batteryMv) + ",\"fw\":" + jsonHex(st.probe.fwVersion, st.probe.versionKnown) +
    ",\"trig\":" + String(st.probe.trigCount) + ",\"frames\":" + String(st.stats.framesOk) +
    ",\"bad\":" + String(st.stats.framesBad) + ",\"losses\":" + String(st.stats.losses) +
    ",\"bundle\":" + jsonHex(st.bundleVersion(), st.hasBundle()) + ",\"armed\":" + (st.armed ? "true" : "false") +
    ",\"ota\":\"" + otaStateName(st.otaState) + "\",\"otaOffset\":" + String(st.otaOffset) + ",\"otaSize\":" + String(st.otaSize) +
    ",\"otaResult\":" + (result ? String("\"") + otaStatusName(st.otaStatus) + "\"" : String("null")) +
    ",\"lateError\":" + (st.lateError ? "true" : "false") + ",\"lateLeft\":" + String((st.lateLeftUs(now) + 999999u) / 1000000u) +
    ",\"touches\":[" + String(st.touches.bins[0]) + "," + String(st.touches.bins[1]) + "," + String(st.touches.bins[2]) + "," +
    String(st.touches.bins[3]) + "," + String(st.touches.bins[4]) + "],\"shortest\":" +
    jsonNumber(st.touches.shortestMs, st.touches.total() != 0) + params + metrics + "}";
}

void printProbeStatus() {
  static StationLink::Link st;  // static: about 1 KB, kept off the loop task's stack
  uint32_t now;
  bool radioAlive;
  snapshot(st, now, radioAlive);
  if (st.paired) Serial.printf("Probe %08lX", static_cast<unsigned long>(st.pairedId));
  else Serial.print("Probe not paired (broadcast WAKE, pairs with the first HELLO)");
  Serial.printf(" link=%d ready=%d contact=%d hold=%d sleep=%d waking=%d paused=%d service_flag=%d service_holds=%lu\n",
                st.linked(now), st.ready(now), st.contact(now), st.hold, st.sleepMode, st.waking(), st.suspended, st.service,
                (unsigned long)st.stats.serviceHolds);
  if (st.probe.versionKnown) Serial.printf("Firmware %08lX", static_cast<unsigned long>(st.probe.fwVersion));
  else Serial.print("Firmware unknown (no HELLO since start)");
  Serial.printf(" flags=0x%02X trig=%u battery=%umV rssi=%d dBm probe_rssi=%d dBm reset=%u\n",
                unsigned(st.probe.flags), unsigned(st.probe.trigCount), unsigned(st.probe.batteryMv),
                int(st.probe.rssi), int(st.probe.probeRssi), unsigned(st.probe.resetReason));
  const StationLink::Stats &c = st.stats;
  Serial.printf("Frames ok=%lu bad=%lu foreign=%lu lost=%lu closures=%lu wakes=%lu acks=%lu sleeps=%lu "
                "tx_timeouts=%lu first_lost=%lu\n",
                (unsigned long)c.framesOk, (unsigned long)c.framesBad, (unsigned long)c.foreign, (unsigned long)c.losses,
                (unsigned long)c.closures, (unsigned long)c.wakes, (unsigned long)c.acks, (unsigned long)c.sleeps,
                (unsigned long)c.txTimeouts, (unsigned long)c.firstLost);
  Serial.printf("Radio task=%s errors=%lu rx_errors=%lu overruns=%lu reconfigs=%lu late_replies=%lu calibrations=%lu",
                radioOk && radioAlive ? "running" : "stopped", (unsigned long)radio.radioErrors, (unsigned long)radio.rxErrors, (unsigned long)radio.overruns,
                (unsigned long)radio.reconfigs, (unsigned long)radio.lateReplies, (unsigned long)radio.calibrations);
  // Probe frequency offset seen by the receiver (FREQEST, 1.587 kHz per step at 26 MHz; the
  // probe's narrower filter loses the station first when it grows): the last value, and the
  // min/max of the last station minute (lastRadio, closed by loop()).
  int8_t fl;
  bool fknown;
  portENTER_CRITICAL(&linkLock);
  fl = radio.freqLast;
  fknown = radio.freqKnown;
  const uint32_t calAge = radio.secondsSinceCal();
  portEXIT_CRITICAL(&linkLock);
  Serial.printf(" last_cal=%lus", (unsigned long)calAge);
  if (STATION_PREAMBLE_BYTES != LINK_PREAMBLE_BYTES) Serial.printf(" preamble=%u", unsigned(STATION_PREAMBLE_BYTES));
  if (STATION_PA != Cc1101::PA_10DBM) Serial.printf(" pa=0x%02X", unsigned(STATION_PA));
  Serial.printf(" fsctrl0=%d", int(STATION_FREQOFF));
  if (!fknown) Serial.println(" freq_off=none");
  else if (lastRadio.freqAny)
    Serial.printf(" freq_off=%d kHz (last minute min %d max %d)\n", LinkStatsText::khz(fl), LinkStatsText::khz(lastRadio.freqMin),
                  LinkStatsText::khz(lastRadio.freqMax));
  else Serial.printf(" freq_off=%d kHz\n", LinkStatsText::khz(fl));
  if (st.hasBundle()) Serial.printf("Update bundle %08lX", static_cast<unsigned long>(st.bundleVersion()));
  else Serial.print("No update bundle");
  Serial.printf(" armed=%d state=%s progress=%lu/%lu last=%s offers=%lu data=%lu aborts=%lu ok=%lu failed=%lu\n",
                st.armed, otaStateName(st.otaState), (unsigned long)st.otaOffset, (unsigned long)st.otaSize,
                otaStatusName(st.otaStatus), (unsigned long)c.offers, (unsigned long)c.otaData, (unsigned long)c.aborts,
                (unsigned long)c.updatesOk, (unsigned long)c.updatesFailed);
  Serial.printf("Fixed latency %s budget=%lu us last=%lu us late=%lu burst=%u\n", st.cfg.fixedLatency ? "on" : "off",
                (unsigned long)st.cfg.latencyBudgetUs, (unsigned long)st.lastLatencyUs, (unsigned long)c.lateTrips,
                unsigned(st.lastTripBurst));
  // Late-trip error (StationLink::Link::lateError): READY low until the probe has been released for the hold time.
  Serial.printf("Late trip error=%d limit=%lu us hold=%lu s left=%lu s errors=%lu", st.lateError, (unsigned long)st.lateLimitUs(),
                (unsigned long)(st.cfg.lateHoldUs / 1000000u), (unsigned long)((st.lateLeftUs(now) + 999999u) / 1000000u),
                (unsigned long)c.lateErrors);
  if (!c.lateErrors) Serial.println();
  else if (st.lateTripUs) Serial.printf(" last=%lu us\n", (unsigned long)st.lateTripUs);
  else Serial.println(" last=edge unknown");
  // Contact closure lengths from the RELEASED frames (StationLink::TouchStats), kept in NVS.
  const StationLink::TouchStats &t = st.touches;
  Serial.printf("Touch lengths <1ms=%lu 1-4ms=%lu 5-19ms=%lu 20-99ms=%lu >=100ms=%lu", (unsigned long)t.bins[0],
                (unsigned long)t.bins[1], (unsigned long)t.bins[2], (unsigned long)t.bins[3], (unsigned long)t.bins[4]);
  if (!t.total()) Serial.print(" shortest=none");
  else if (!t.shortestMs) Serial.print(" shortest=<1ms");
  else Serial.printf(" shortest=%ums", unsigned(t.shortestMs));
  Serial.printf(" nvs=%s\n", st.touchGeneration == savedTouchGeneration ? "saved" : "pending");
  // Remote parameters and directives (protocol 4); `probe config` shows the full table.
  static char line[320];
  ProbeParamText::Out o(line, sizeof(line));
  ProbeParamText::statusLine(o, st, now);
  Serial.println(line);
  ProbeParamText::Out d(line, sizeof(line));  // the probe's DC/DC (protocol 6)
  ProbeParamText::dcdcStatusLine(d, st);
  Serial.println(line);
  // Link metrics (LinkStatsText.h): the last minute, totals, the probe's last report, loss, relink.
  static char metrics[1536];
  ProbeParamText::Out m(metrics, sizeof(metrics));
  LinkStatsText::statusLines(m, st, lastRadio, now);
  Serial.println(metrics);
}

// Probe parameter and directive commands (`probe config ...`, `probe reset`, `probe awake ...`,
// `probe sim ...`), from the UART and the service page (POST /probe-command): out is the reply.
// False for every other line (probeCommand() handles those).
bool probeExtraCommand(const char *line, String &out) {
  const StationLink::ParsedCommand p = StationLink::parse(line);
  static char text[2304];
  ProbeParamText::Out o(text, sizeof(text));
  static StationLink::Link st;  // static: about 1 KB, kept off the loop task's stack
  uint32_t now;
  bool radioAlive;
  switch (p.cmd) {
    case StationLink::CMD_CONFIG_SHOW:
      snapshot(st, now, radioAlive);
      ProbeParamText::table(o, st, now);
      break;
    case StationLink::CMD_CONFIG_ERROR:
      ProbeParamText::configError(o, p);
      break;
    case StationLink::CMD_CONFIG_SET: case StationLink::CMD_CONFIG_DEFAULT: case StationLink::CMD_CONFIG_RETRY: {
      StationLink::Result r;
      portENTER_CRITICAL(&linkLock);
      r = probeLink.apply(p.cmd, p.arg);
      portEXIT_CRITICAL(&linkLock);
      kickRadio();
      // A changed desired set is written at once (READY is low for the write, and until the probe
      // reports the new set anyway).
      const bool saved = r != StationLink::RES_OK || p.cmd == StationLink::CMD_CONFIG_RETRY || storeDesired();
      snapshot(st, now, radioAlive);
      ProbeParamText::configReply(o, st, now, p, r, saved);
      break;
    }
    case StationLink::CMD_RESET: case StationLink::CMD_AWAKE: case StationLink::CMD_SIM: {
      StationLink::Result r;
      portENTER_CRITICAL(&linkLock);
      r = probeLink.apply(p.cmd, p.arg);
      portEXIT_CRITICAL(&linkLock);
      kickRadio();
      snapshot(st, now, radioAlive);
      ProbeParamText::directiveReply(o, st, p.cmd, p.arg, r);
      break;
    }
    case StationLink::CMD_DCDC_SHOW:
      snapshot(st, now, radioAlive);
      ProbeParamText::dcdcShow(o, st);
      break;
    case StationLink::CMD_DCDC_ON: case StationLink::CMD_DCDC_OFF: case StationLink::CMD_DCDC_REARM:
    case StationLink::CMD_DCDC_AUTO: {
      StationLink::Result r;
      uint32_t generation;
      portENTER_CRITICAL(&linkLock);
      r = probeLink.apply(p.cmd, p.arg);
      generation = probeLink.dcdc.recGeneration;
      portEXIT_CRITICAL(&linkLock);
      kickRadio();
      // An operator change of the record (auto, the mark) is written at once (READY dips for the write).
      const bool saved = generation == savedDcdcGeneration || storeDcdc();
      snapshot(st, now, radioAlive);
      ProbeParamText::dcdcReply(o, st, p.cmd, p.arg, r, saved);
      break;
    }
    case StationLink::CMD_INVALID:
      if (!strncmp(line, "probe awake", 11)) o.add("probe awake <1-1800 s> (rounded up to 10 s) | probe awake off");
      else if (!strncmp(line, "probe sim", 9)) o.add("probe sim <0-253> | probe sim on | probe sim off");
      else if (!strncmp(line, "probe config", 12)) o.add("probe config | probe config set <name> <value> | probe config default [<name>] | probe config retry");
      else if (!strncmp(line, "probe dcdc", 10)) o.add("%s", ProbeParamText::dcdcUsage());
      else return false;
      break;
    default:
      return false;
  }
  out = text;
  return true;
}

// UART "probe ..." lines (ServiceWeb hook). Returns false for other lines.
bool probeCommand(const char *line) {
  String extra;
  if (probeExtraCommand(line, extra)) { Serial.println(extra); return true; }
  uint32_t arg = 0;
  const StationLink::Command c = StationLink::parseCommand(line, arg);
  if (c == StationLink::CMD_NONE) return false;
  if (c == StationLink::CMD_HELP) {
    Serial.println("probe status | probe sleep | probe wake | probe hold | probe pair");
    Serial.println("probe update | probe update off | probe latency <1000-60000 us> | probe latency off");
    Serial.println("probe stats save | probe stats reset | probe rxq");
    Serial.println("probe config | probe config set <name> <value> | probe config default [<name>] | probe config retry");
    Serial.println("probe reset | probe awake <1-1800 s>|off | probe sim <n>|on|off");
    Serial.println(ProbeParamText::dcdcUsage());
    return true;
  }
  if (c == StationLink::CMD_STATUS) { printProbeStatus(); return true; }
  if (c == StationLink::CMD_INVALID) { Serial.println("Invalid probe command. Use probe help."); return true; }
  StationLink::Result r;
  uint32_t budget, bundleVersion;
  portENTER_CRITICAL(&linkLock);
  r = probeLink.apply(c, arg);
  budget = probeLink.cfg.fixedLatency ? probeLink.cfg.latencyBudgetUs : 0;
  bundleVersion = probeLink.bundleVersion();
  portEXIT_CRITICAL(&linkLock);
  kickRadio();
  switch (c) {
    case StationLink::CMD_SLEEP: Serial.println("Probe sleep: READY drops now, SLEEP is sent in the next reply window; no WAKE until probe wake or probe hold "
                                                "(probe awake <s> wakes it for that time only)."); break;
    case StationLink::CMD_WAKE: Serial.println("Normal operation: the station wakes the probe and outputs follow it."); break;
    case StationLink::CMD_HOLD: Serial.println("Hold: the probe stays awake, READY stays low and the loop open. Use probe wake to resume."); break;
    case StationLink::CMD_PAIR: Serial.println("Pairing cleared. The first probe that answers a broadcast WAKE is paired: an active probe "
                                               "answers within about 90 s (30 s link timeout + one 60 s sniff period); re-inserting its "
                                               "battery pairs it at once."); break;
    case StationLink::CMD_UPDATE:
      if (r == StationLink::RES_NO_BUNDLE) Serial.println("No valid probe bundle stored. Upload probe_bundle.bin on the service page.");
      else Serial.printf("Update armed: bundle %08lX is offered in the probe's next reply window. READY stays low from "
                         "the first transfer until the probe is back with the result.\n", static_cast<unsigned long>(bundleVersion));
      break;
    case StationLink::CMD_UPDATE_OFF: Serial.println("Update cancelled (also stops waiting for the result of a finished transfer)."); break;
    case StationLink::CMD_LATENCY: case StationLink::CMD_LATENCY_OFF:
      if (budget) Serial.printf("Fixed-latency trip on: %lu us from contact edge to output.\n", static_cast<unsigned long>(budget));
      else Serial.println("Fixed-latency trip off: the output trips as soon as a frame arrives.");
      if (!saveLinkSetting("latency", budget, false)) Serial.println("Could not save the latency setting.");
      break;
    case StationLink::CMD_STATS_SAVE: case StationLink::CMD_STATS_RESET:
      if (c == StationLink::CMD_STATS_RESET) Serial.println("Touch statistics cleared.");
      Serial.println(storeTouchStats() ? "Touch statistics saved (READY is held low during the write)."
                                       : "Could not save the touch statistics.");
      break;
    case StationLink::CMD_RXQ:
      if (r == StationLink::RES_OK) Serial.println("RX quality report requested: the probe sends it with its next reply window (probe status shows it).");
      else Serial.println("RX quality report requested: the probe has not shown support for it (protocol 5) yet; asked when it does.");
      break;
    default: break;
  }
  return true;
}

// Link metrics on Serial (LinkStatsText.h), from loop() with its snapshot st taken at now: the loss
// and relink lines when they happen, the bad frames the radio task kept (at most BAD_DUMPS a
// window), and every LINK_WINDOW_MS the window closes (link and radio task, under the lock) and two
// lines follow (LINKSTATS, and PROBERX once the probe has sent a report). The 1 s state line stays
// as it is: bench tools parse it.
void printLinkMetrics(const StationLink::Link &st, uint32_t now) {
  static uint32_t windowAtMs = 0, badSeen = 0, seenLosses = 0, seenRelinks = 0, lossAtMs = 0;
  static bool lossSeen = false;
  static char text[640];
  const uint32_t tS = millis() / 1000u;
  if (st.stats.losses != seenLosses) {
    seenLosses = st.stats.losses;
    lossAtMs = millis() - st.cfg.readyTimeoutUs / 1000u;  // the last frame: READY dropped readyTimeoutUs later
    lossSeen = true;
    int8_t freq;
    bool freqKnown;
    portENTER_CRITICAL(&linkLock);
    freq = radio.freqLast;
    freqKnown = radio.freqKnown;
    portEXIT_CRITICAL(&linkLock);
    ProbeParamText::Out o(text, sizeof(text));
    LinkStatsText::lossLine(o, st, now, tS, freqKnown, freq);
    Serial.println(text);
  }
  if (st.stats.relinks != seenRelinks) {
    seenRelinks = st.stats.relinks;
    ProbeParamText::Out o(text, sizeof(text));
    LinkStatsText::relinkLine(o, st, tS, lossSeen ? int32_t(millis() - lossAtMs) : -1);
    Serial.println(text);
  }
  for (uint32_t i = 0; i < Cc1101::BAD_DUMPS; ++i) {
    StationLink::BadFrame b;
    portENTER_CRITICAL(&linkLock);
    const bool got = radio.takeBad(badSeen, b);
    portEXIT_CRITICAL(&linkLock);
    if (!got) break;
    ProbeParamText::Out o(text, sizeof(text));
    LinkStatsText::badFrameLine(o, b, tS);
    Serial.println(text);
  }
  if (millis() - windowAtMs < LINK_WINDOW_MS) return;
  windowAtMs = millis();
  static StationLink::Link w;  // a snapshot after the close (static: the loop task's stack stays small)
  uint32_t t;
  portENTER_CRITICAL(&linkLock);
  t = micros();
  probeLink.closeWindow(t);
  radio.closeWindow(lastRadio);
  w = probeLink;
  portEXIT_CRITICAL(&linkLock);
  if (!w.paired) return;
  ProbeParamText::Out o(text, sizeof(text));
  LinkStatsText::minuteLine(o, w, lastRadio, tS);
  Serial.println(text);
  ProbeParamText::Out p(text, sizeof(text));
  LinkStatsText::probeRxLine(p, w, lastRadio, t, tS);
  if (p.len) Serial.println(text);
}

void publishPanel(const StationLink::Link &st, int state, uint32_t now) {
  DisplayPanel::Snapshot s;
  snprintf(s.wifiStatus, sizeof(s.wifiStatus), "%s%s", ServiceWeb::policy.serviceMode() ? "SERVICE " : "",
           ServiceWeb::displayStatus());
  s.holdSeconds = uint16_t(st.serviceHeldUs() / 1000000u);
  s.lateSeconds = uint16_t((st.lateLeftUs(now) + 999999u) / 1000000u);
  s.state = state; s.paired = st.paired; s.probeId = st.pairedId; s.waking = st.waking();
  s.versionKnown = st.probe.versionKnown; s.fwVersion = st.probe.fwVersion; s.trigCount = st.probe.trigCount;
  s.batteryMv = st.probe.batteryMv; s.rssi = st.probe.rssi; s.probeRssi = st.probe.probeRssi;
  s.frames = st.stats.framesOk; s.closures = st.stats.closures; s.losses = st.stats.losses; s.bad = st.stats.framesBad;
  s.lastFrameAt = st.lastFrameUs(); s.lastTouchMs = lastTouchMs; s.framesPerSecond = framesPerSecond;
  s.armed = st.armed; s.bundleVersion = st.bundleVersion(); s.otaState = st.otaState;
  s.otaOffset = st.otaOffset; s.otaSize = st.otaSize;
  s.setup = st.setupReason(); s.paramsFailed = st.failMark();
  DisplayPanel::publish(s);
}

void setup() {
  // First: latch both outputs LOW, then enable the drivers (probe loop open, READY off).
  MachineOutputs::forceLow();
  pinMode(MachineOutputs::PROBE_LOOP_PIN, OUTPUT); pinMode(MachineOutputs::READY_PIN, OUTPUT);
  digitalWrite(MachineOutputs::PROBE_LOOP_PIN, LOW); digitalWrite(MachineOutputs::READY_PIN, LOW);
  Serial.begin(115200);
  Serial.println("MH PROBE STATION");
  startOutputGuard();
  configureWatchdog();
  probeLink.begin();
  loadLinkSettings();
  driveMachine();
  ServiceWeb::Hooks hooks;
  hooks.statusJson = statusJson; hooks.serialLine = probeCommand;
  hooks.bundleBegin = bundleBegin; hooks.bundleWrite = bundleWrite; hooks.bundleEnd = bundleEnd;
  hooks.bundleAbort = bundleAbort; hooks.arm = armHook; hooks.probeCommand = probeExtraCommand;
  ServiceWeb::begin(safeServiceOutputs, hooks);
  DisplayPanel::begin();
  pbundle_info_t info;
  const uint8_t *bundle = bundleFlash.begin() ? bundleStore.load(info) : nullptr;
  if (bundle) {
    probeLink.setBundle(bundle, info);
    Serial.printf("Probe bundle %08lX stored. Use probe update to arm it.\n", static_cast<unsigned long>(info.fw_version));
  } else Serial.println(bundleFlash.size() ? "No probe bundle stored." : "No 'spiffs' partition: probe updates unavailable.");
  if (probeLink.paired) Serial.printf("Paired probe %08lX\n", static_cast<unsigned long>(probeLink.pairedId));
  else Serial.println("No paired probe: pairing with the first probe that answers.");
  radioOk = startRadio();
  if (radioOk) {
    esp_timer_create_args_t args = {};
    args.callback = deadlineFired;
    args.name = "link";
    if (esp_timer_create(&args, &linkTimer) != ESP_OK) linkTimer = nullptr;
    if (xTaskCreatePinnedToCore(radioMain, "radio", 4096, nullptr, RADIO_PRIORITY, &radioTask, 1) != pdPASS) {
      radioOk = false;
      Serial.println("Radio task allocation failed.");
    } else if (!attachGdo0()) { // ISR service on this core (1)
      vTaskDelete(radioTask);   // never alive: the outputs stay LOW
      radioTask = nullptr;
      radioOk = false;
      Serial.println("GDO0 interrupt unavailable; machine outputs stay LOW.");
    }
  }
  rateAt = micros();
}

void loop() {
  serviceWatchdog();
  // Waking pauses only in maintenance (outputs off until restart); never for Wi-Fi.
  const bool suspend = ServiceWeb::policy.maintenance;
  const bool service = ServiceWeb::policy.serviceMode();
  static StationLink::Link st;  // static: about 1 KB, kept off the loop task's stack (loop() only)
  portENTER_CRITICAL(&linkLock);
  probeLink.setSuspended(suspend);
  probeLink.setService(service);  // LINK_R_SERVICE in the next ACKs: the probe blinks fast
  const uint32_t now = micros();
  driveLocked(now);
  st = probeLink;
  // With the snapshot: the NVS writes and the Wi-Fi shutdown below block while the radio
  // task keeps running, so a later check against this `now` would report it stalled.
  const bool radioAlive = radio.alive(now);
  portEXIT_CRITICAL(&linkLock);
  if (st.pairGeneration != savedPairGeneration) {
    // The outputs are held LOW while the NVS writes run (saveLinkSetting: flashBusy).
    savedPairGeneration = st.pairGeneration;
    if (st.paired) Serial.printf("Paired with probe %08lX\n", static_cast<unsigned long>(st.pairedId));
    else Serial.println("Pairing cleared.");
    // Two NVS writes in an order that survives an interruption (StationLink::savePairing).
    if (!StationLink::savePairing(saveLinkSetting, st.paired, st.pairedId)) Serial.println("Could not save the pairing.");
  }
  // Touch statistics: an NVS write holds READY low and stalls the radio task, so on its own the
  // station writes them only while READY is low anyway (no link, probe sleep or hold, update, late
  // trip), only when changed and at most every TOUCH_SAVE_MS; `probe stats save` writes at once.
  if (st.touchGeneration != savedTouchGeneration && !st.ready(now) && millis() - touchSavedAtMs >= TOUCH_SAVE_MS &&
      !storeTouchStats())
    Serial.println("Could not save the touch statistics.");
  // Desired probe parameters: written by the command itself; a failed write is retried here, only
  // while READY is low anyway and at most every CFG_RETRY_MS.
  if (st.cfgGeneration != savedCfgGeneration && !st.ready(now) && millis() - cfgSavedAtMs >= CFG_RETRY_MS && !storeDesired())
    Serial.println("Could not save the probe parameters; the new value applies until the station restarts.");
  // The probe's DC/DC record (attempt starts, outcomes, failure marks): on its own only while READY is low anyway,
  // at most every CFG_RETRY_MS; a mark that comes with READY high is held in RAM until then (no push meanwhile).
  if (st.dcdc.recGeneration != savedDcdcGeneration && !st.ready(now) && millis() - dcdcSavedAtMs >= CFG_RETRY_MS && !storeDcdc())
    Serial.println("Could not save the probe DC/DC record.");
  // Parameter and directive events (StationLink::Link::lastEvent; several in one pass: the last one).
  if (st.eventGeneration != seenEventGeneration) {
    seenEventGeneration = st.eventGeneration;
    static char event[256];
    ProbeParamText::Out o(event, sizeof(event));
    ProbeParamText::eventLine(o, st);
    if (event[0]) Serial.println(event);
  }
  if (st.stats.framesOk != seenFrames) {
    rateFrames += st.stats.framesOk - seenFrames;
    seenFrames = st.stats.framesOk;
  }
  // Boot window (the first probe frame ends it), service gesture, idle timeout.
  ServiceWeb::update(st.stats.framesOk, st.stats.serviceHolds);
  serviceWatchdog();  // a gesture in this pass: disarmed before poll() starts the network
  if (service != serviceShown) {
    serviceShown = service;
    Serial.println(service ? "Service flag set in the station's ACKs: the linked probe blinks fast."
                           : "Service flag cleared in the station's ACKs.");
  }
  if (st.stats.closures != seenClosures) { seenClosures = st.stats.closures; lastTouchMs = millis(); }
  static uint32_t seenLateErrors = 0;
  if (st.stats.lateErrors != seenLateErrors) {
    seenLateErrors = st.stats.lateErrors;
    if (st.lateTripUs) Serial.printf("LATE TRIP: reported %lu us after the contact edge (limit %lu us).", (unsigned long)st.lateTripUs,
                                     (unsigned long)st.lateLimitUs());
    else Serial.print("LATE TRIP: the contact edge time is unknown (closure missed, or found closed by the probe).");
    Serial.printf(" READY stays low until the probe has been released for %lu s.\n", (unsigned long)(st.cfg.lateHoldUs / 1000000u));
  }
  if (uint32_t(now - rateAt) >= 1000000) {
    framesPerSecond = uint16_t((uint64_t(rateFrames) * 1000000) / uint32_t(now - rateAt));
    rateFrames = 0; rateAt = now;
  }
  const int state = stationState(st, now, radioAlive);
  publishPanel(st, state, now);
  static int reported = -100;
  static uint32_t reportAt = 0;
  if (state != reported || uint32_t(now - reportAt) >= 1000000) {
    Serial.printf("%s", stateLabel(state));
    if (st.paired) Serial.printf(" ID=%08lX", static_cast<unsigned long>(st.pairedId));
    if (st.probe.rssi != LINK_RSSI_NONE) Serial.printf(" RSSI=%d dBm", int(st.probe.rssi));
    if (st.probe.batteryMv) Serial.printf(" BATT=%umV", unsigned(st.probe.batteryMv));
    if (st.probe.versionKnown) Serial.printf(" FW=%08lX", static_cast<unsigned long>(st.probe.fwVersion));
    Serial.printf(" TRIG=%u FPS=%u FRAMES=%lu BAD=%lu LOST=%lu WAKES=%lu", unsigned(st.probe.trigCount),
                  unsigned(framesPerSecond), (unsigned long)st.stats.framesOk, (unsigned long)st.stats.framesBad,
                  (unsigned long)st.stats.losses, (unsigned long)st.stats.wakes);
    const uint32_t held = st.serviceHeldUs() / 1000000u;
    if (held) Serial.printf(" HOLD=%lus/60s", static_cast<unsigned long>(held));
    Serial.printf(" WIFI=%s", StationService::phaseName(ServiceWeb::policy.phase));
    if (ServiceWeb::policy.serviceMode())
      Serial.printf("(%lus)", static_cast<unsigned long>((ServiceWeb::policy.idleLeftMs(millis()) + 999) / 1000));
    Serial.println();
    if (radioOk && !radioAlive) Serial.println("Radio task not running.");
    reported = state;
    reportAt = now;
  }
  printLinkMetrics(st, now);
  ServiceWeb::poll();
  if (ServiceWeb::policy.maintenance) driveMachine(); // outputs LOW from here on
  delay(1);
}

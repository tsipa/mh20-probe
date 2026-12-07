#pragma once
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <string.h>
#include "DisplayRaster.h"

// Seven-pin ST7789 without CS: own HSPI bus, SCK14 MOSI13 RES27 DC32.
namespace DisplayPanel {
constexpr int SCK_PIN=14, MOSI_PIN=13, RESET_PIN=27, DC_PIN=32;
constexpr uint32_t DRAW_HZ=20000000; // If long wires corrupt pixels, try 10000000.
constexpr uint32_t READY_TIMEOUT_US=350000; // LINK_STATION_READY_TIMEOUT_US
SPIClass bus(HSPI);
class SlowST7789 : public Adafruit_ST7789 {
 public:
  using Adafruit_ST7789::Adafruit_ST7789;
  void begin(uint32_t=0) override { Adafruit_ST77xx::begin(1000000); }  // init at 1 MHz
};
SlowST7789 screen(&bus,-1,DC_PIN,RESET_PIN);
portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
// States: 1 READY (free) and 2 TOUCH drive READY; everything else is red.
// 0 no link (waking), -1 radio missing or stalled, -2 starting, -3 maintenance (outputs off
// until restart), -4 output guard fault, 3 hold, 4 sleep commanded, 5 waking paused
// (maintenance), 6 probe update running or waiting for its result (READY low), 7 late trip
// (READY low until the probe has been released for 2 minutes; lateSeconds left, 0 = not yet
// released), 8 probe setup (READY low while the probe does not run the station's parameters or a
// probe reset is pending; setup = StationLink::SetupReason). paramsFailed: the last parameter push
// failed and the probe runs its defaults (READY may be high: shown with READY).
// The service Wi-Fi is shown in the first line only ("SERVICE " in front of the Wi-Fi state
// in service mode); it does not change the state. holdSeconds: the probe's contact has been
// held this long towards the 60 s service gesture (shown while TOUCH).
struct Snapshot {
  int state=-2;
  bool paired=false, versionKnown=false, armed=false, waking=false;
  uint32_t probeId=0, fwVersion=0, bundleVersion=0;
  uint32_t frames=0, closures=0, losses=0, bad=0;
  uint32_t lastFrameAt=0, lastTouchMs=0, otaOffset=0, otaSize=0;
  uint16_t framesPerSecond=0, batteryMv=0, holdSeconds=0, lateSeconds=0;
  uint8_t trigCount=0, otaState=0, setup=0;
  bool paramsFailed=false;
  int rssi=-128, probeRssi=-128; // dBm, -128 = unavailable
  char wifiStatus[DisplayRaster::CHARS]="WiFi OFF";
};
Snapshot latest;

void publish(const Snapshot &value) {
  portENTER_CRITICAL(&lock); latest=value; portEXIT_CRITICAL(&lock);
}
constexpr uint16_t background(int state) {
  return state==2 ? 0x12B8 : state==1 ? 0x0408 : 0xC906;
}
void task(void *) {
  bus.begin(SCK_PIN,-1,MOSI_PIN,-1);
  screen.init(240,240,SPI_MODE3); screen.setSPISpeed(DRAW_HZ); screen.setRotation(0);
  DisplayRaster::strip.setTextWrap(false);
  Serial.printf("DISPLAY READY MODE3 20MHz STATIC_STRIP=%u bytes\n",DisplayRaster::PIXEL_BYTES);
  constexpr uint8_t ROWS=DisplayRaster::ROWS;
  DisplayRaster::Lines previous={};
  uint16_t previousColor=0;
  uint32_t metricsAt=0;
  bool initialized=false;
  for (;;) {
    Snapshot s;
    portENTER_CRITICAL(&lock); s=latest; portEXIT_CRITICAL(&lock);
    // A stale snapshot (stalled loop) must never look like a valid link.
    if ((s.state==1||s.state==2) && uint32_t(micros()-s.lastFrameAt)>=READY_TIMEOUT_US) s.state=0;
    // Short blue indication is visual only. Red link loss always overrides it.
    const bool flash=s.state==1 && s.closures && uint32_t(millis()-s.lastTouchMs)<100;
    const int visual=flash ? 2 : s.state;
    const uint16_t color=background(visual);
    const bool repaint=!initialized || color!=previousColor;
    if (repaint || uint32_t(millis()-metricsAt)>=50) {
      metricsAt=millis();
      DisplayRaster::Lines lines={};
      strncpy(lines[0],s.wifiStatus,sizeof(lines[0])-1);
      strcpy(lines[1],visual==2?"TOUCH":visual==1?"READY":s.state==-4?"FAULT":s.state==3?"HOLD":
                      s.state==4?"SLEEP":s.state==6?"UPDATE":s.state==7?"LATE TRIP":s.state==8?"SETUP":"NO PROBE");
      const bool ota=s.otaState==2 && s.otaSize; // StationLink::OTA_TRANSFER
      char detail[32];
      if (ota) snprintf(detail,sizeof(detail),"PROBE UPDATE %lu%%",static_cast<unsigned long>(uint64_t(s.otaOffset)*100/s.otaSize));
      else if (s.state==2 && s.holdSeconds>=3) snprintf(detail,sizeof(detail),"HELD %us, SERVICE AT 60s",unsigned(s.holdSeconds));
      else if (s.state==7 && s.lateSeconds) snprintf(detail,sizeof(detail),"READY AGAIN IN %us",unsigned(s.lateSeconds));
      else if (s.state==7) strcpy(detail,"RELEASE THE PROBE");
      else if (s.state==8) strcpy(detail,s.setup==1?"READING PROBE SETTINGS":s.setup==2?"SENDING PROBE SETTINGS":
        s.setup==3?"SETTINGS CONFLICT":s.setup==4?"RESETTING PROBE":"UNKNOWN PROBE SETTINGS");
      else if (s.state==1 && !flash && s.paramsFailed) strcpy(detail,"SETTINGS FAILED: DEFAULTS");
      else strcpy(detail,flash?"SHORT TOUCH":s.state==2?"PROBE TRIGGERED":s.state==1?"PROBE LINKED":
        s.state==6?(s.otaState==3?"WAITING FOR PROBE RESTART":"PROBE IN UPDATE MODE"):
        s.state==-4?"OUTPUT GUARD FAULT":s.state==-3?"MAINTENANCE: RESTART":s.state==-1?"RADIO NOT CONNECTED":
        s.state==-2?"STARTING":s.state==3?"OUTPUTS HELD":s.state==4?"SLEEP COMMANDED":
        s.state==5?"WAKE PAUSED":!s.paired?"PAIRING: WAKING ALL":s.waking?"WAKING PROBE":"NO VALID FRAMES");
      strncpy(lines[2],detail,sizeof(lines[2])-1);
      if (s.paired) snprintf(lines[3],sizeof(lines[3]),"ID %08lX",static_cast<unsigned long>(s.probeId));
      else strcpy(lines[3],"ID --");
      if (s.rssi!=-128) snprintf(lines[4],sizeof(lines[4]),"RSSI %d dBm",s.rssi);
      else strcpy(lines[4],"RSSI --");
      char batt[12]="--";
      if (s.batteryMv) snprintf(batt,sizeof(batt),"%u.%02uV",unsigned(s.batteryMv/1000),unsigned(s.batteryMv%1000/10));
      if (s.probeRssi!=-128) snprintf(lines[5],sizeof(lines[5]),"Batt %s  Probe RSSI %d dBm",batt,s.probeRssi);
      else snprintf(lines[5],sizeof(lines[5]),"Batt %s  Probe RSSI --",batt);
      if (s.versionKnown) snprintf(lines[6],sizeof(lines[6]),"FW %08lX  Trig %u",static_cast<unsigned long>(s.fwVersion),unsigned(s.trigCount));
      else snprintf(lines[6],sizeof(lines[6]),"FW --  Trig %u",unsigned(s.trigCount));
      snprintf(lines[7],sizeof(lines[7]),"Frames %u/s  Lost %lu  Touch %lu",unsigned(s.framesPerSecond),
               static_cast<unsigned long>(s.losses),static_cast<unsigned long>(s.closures));
      if (s.bundleVersion) snprintf(lines[8],sizeof(lines[8]),"Bundle %08lX %s  Err %lu",static_cast<unsigned long>(s.bundleVersion),
                                    s.armed?"ARMED":"idle",static_cast<unsigned long>(s.bad));
      else snprintf(lines[8],sizeof(lines[8]),"No bundle  Err %lu",static_cast<unsigned long>(s.bad));
      snprintf(lines[9],sizeof(lines[9]),"READY:%d  LOOP:%s",s.state==1||s.state==2,s.state==1?"CLOSED":"OPEN");
      if (repaint) DisplayRaster::paintRegion(screen,0,240,color,visual,lines);
      for (uint8_t i=0;i<ROWS;++i) {
        if (!repaint && !strcmp(lines[i],previous[i])) continue;
        if (!repaint) DisplayRaster::paintRegion(screen,DisplayRaster::Y[i],DisplayRaster::H[i],color,visual,lines);
        strncpy(previous[i],lines[i],sizeof(previous[i])-1);
      }
      previousColor=color; initialized=true;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
void begin() {
  if (xTaskCreatePinnedToCore(task,"probe_display",4096,nullptr,1,nullptr,0)!=pdPASS)
    Serial.println("Display task allocation failed");
}
} // namespace DisplayPanel

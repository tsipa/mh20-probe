# Wi-Fi and firmware updates

Two sketches run on the same ESP32 + CC1101 board. The receiver (`firmware/probe_rx`) listens
to the original m&h probe; most of this page describes it. The station (`firmware/station`)
talks to the CC1310 probe. It has the same Wi-Fi settings, login, UART `wifi` commands and
recovery access point, but Wi-Fi runs at other times and never stops probing: see
[CC1310 station: service mode](#cc1310-station-service-mode).

By default, the receiver starts a password-protected Wi-Fi network named **MH-Probe-Service**. It can also join a 2.4 GHz router, or run both modes together. The password is generated on the first boot, saved on the receiver and printed to the serial console at 115200 baud. It stays the same after a restart.

Connect to this network and open **http://192.168.4.1/**. Log in as **admin** with the service password printed in the serial console. The page shows tuning frequency, RSSI and counters, and provides network settings, firmware upload and restart buttons. It works without a router or internet access.

## Connecting to a router

Open **Wi-Fi settings**, choose a mode and enter the router SSID and password:

| Mode | Behavior |
|---|---|
| Access point (`ap`) | Creates MH-Probe-Service |
| Connect to router (`sta`) | Joins the saved network; starts a recovery access point if disconnected for 15 seconds |
| Router + access point (`apsta`) | Joins the router and keeps MH-Probe-Service available |

Press **Save settings**, then **Restart receiver**. Settings are stored on the ESP32 and survive power loss. Saving settings disables probing until restart, so flash writes cannot interrupt a probing move.

In client mode, use the IP address assigned by the router. It is printed in the serial console and can also be found in the router's device list. **OTA works through this address**, using the same page and service login. Router, access-point and web login passwords are separate. The web login initially uses the generated access-point password. Change it with `wifi web-password <value>` over UART, then restart. This does not change the access-point password, which must meet WPA2 length requirements.

A blank password field keeps the saved password. To change it, tick **Replace saved password** and enter the new value. To use an open network, tick the same box and leave the field blank. SSIDs are limited to 32 bytes; passwords can be empty, 8–63 bytes, or a 64-digit hex key. The saved router password is never sent back to the browser.

The display shows **WiFi AP**, **WiFi CLIENT CONNECTED**, **WiFi CLIENT NOT CONNECTED**, or **WiFi OFF**. In combined or recovery mode it shows **AP+CLIENT** and the client connection state. No IP address is shown on the display.

## UART setup and recovery

Use the USB serial port at **115200 baud**, with LF or CRLF line endings. Commands do not echo the router password. For example:

```text
wifi mode sta
wifi ssid Workshop Network
wifi password replace-with-your-password
wifi save
wifi reboot
```

Everything after `wifi ssid ` or `wifi password ` is the value, including spaces; do not add quotes. Changes are staged until `wifi save` and take effect after restart.

| Command | Action |
|---|---|
| `wifi help` | List commands |
| `wifi status` | Show staged mode, SSID and whether a password is set |
| `wifi mode ap`, `wifi mode sta`, `wifi mode apsta` | Set the startup mode |
| `wifi ssid <name>` | Set the router SSID |
| `wifi password <value>` | Set the router password |
| `wifi password` | Clear the router password for an open network |
| `wifi save` | Validate and save settings; disable probing until restart |
| `wifi reset` | Save access-point defaults; disable probing until restart |
| `wifi access` | Print the web login and access-point password locally over UART |
| `wifi web-password <value>` | Save a separate web login password (1–64 bytes); restart to apply |
| `wifi reboot` | Restart and apply saved settings |

UART remains available after probe detection. It can save new settings but cannot turn Wi-Fi back on without a restart. If the router credentials are wrong, wait for the recovery access point or use `wifi reset` followed by `wifi reboot`. Resetting network settings keeps the existing service password.

## When the probe is detected

The first confirmed probe signal shuts down the web server, access point and client connection. Automatic reconnection and recovery are disabled too. Detection uses the decoder's two-frame check; noise or one matching pulse group will not shut the network down.

Wi-Fi stays off even if the probe disappears. Restart the receiver with the probe switched off to use the page again. The output GPIOs remain disabled until the receiver has found the probe and shut Wi-Fi down.

## First installation

Flash this version over USB first. It includes `firmware/probe_rx/partitions.csv`, a layout for **4 MB flash** with two application slots of 1920 KiB each. The build script uses this file automatically. A board flashed with a different layout needs the USB installation before it can accept these OTA images.

Keep the probe switched off while connecting to the service network. Read the Wi-Fi password in the serial console and save it.

## Updating through the browser

1. Build the sketch with `scripts/build.ps1`.
2. Restart the receiver with the probe switched off.
3. Open the receiver's IP address on your router, or connect to **MH-Probe-Service** and open **http://192.168.4.1/**. Log in as **admin** with the service password.
4. Select **build/esp32/probe_rx.ino.bin** and press **Upload firmware**.
5. Keep power connected until the page reports success and the receiver restarts.

Upload the application image only. Bootloader, partition and merged images are not suitable for this page.

Starting an upload puts the receiver into maintenance mode: READY is low and the probe loop is open. Probe processing is paused so an incoming signal cannot shut Wi-Fi down halfway through the upload. A failed or interrupted update leaves probing disabled; retry the upload or restart the receiver to leave maintenance mode. A completed update restarts automatically.

The page requires the service login in every network mode. Settings, uploads and restart also require a token supplied by the page. Use a trusted local network; the web server uses HTTP. Images are checked by the ESP32 updater but are not cryptographically signed.

## CC1310 station: service mode

The station switches its Wi-Fi on only when it is needed, and the probe and the machine
outputs keep working while it is on.

### When Wi-Fi is on

- **After power-up**, until the probe is first heard (usually within a second, so this
  window is short when the probe is awake).
- **In service mode**, which you switch on from the probe (below).
- Otherwise it is off. The display's first line shows the Wi-Fi state as on the receiver,
  with **SERVICE** in front of it in service mode.

READY and the probe output behave the same with Wi-Fi on or off. READY goes low only under the
UART commands `probe hold` and `probe sleep` (until `probe wake`; `probe hold` also ends
`probe sleep`), during a station firmware update or after a restart is requested (page
Restart button or UART `wifi reboot`, until the restart), after Wi-Fi or web settings are
saved (until the restart), while the station writes flash (briefly for the NVS write of a
pairing change, of `probe latency` / `probe latency off`, of `probe stats save` /
`probe stats reset` and of a probe parameter change, and while a probe bundle is written), during a probe update, after a late trip (until the probe has been released for
2 minutes), while the probe does not run the station's probe parameters (state PROBE_SETUP, display
SETUP: normally a fraction of a second after a wake or a parameter change; also during a parameter
conflict and while a `probe reset` is pending), when the probe link is lost, when the station's radio task has not run for 100 ms,
or when the output guard timer is not running (see
[Link and outputs](probe-link.md#link-and-outputs)).

### Switching service mode on

1. Make sure the probe is awake: the station shows **READY** (green) and the probe LED flashes
   once per second. A sleeping probe is woken by the station within a minute, unless
   `probe sleep` was given (then send `probe wake` over UART first).
2. With the machine idle, close the probe contact (deflect the stylus) and **hold it closed for
   1 minute**. The machine sees a trip the whole time. From 3 s on the display counts:
   `HELD 12s, SERVICE AT 60s`.
3. After 60 s the station switches service mode on: the display shows **SERVICE**, the serial
   console prints `Service mode: probe contact held closed for 60 s...`, and once the Wi-Fi has
   started (up to a few seconds) the **probe LED changes from short flickers to an even fast
   blink** (0.1 s on, 0.1 s off) for 2 minutes. Release the contact.

Releasing the contact earlier, or losing the link, starts the minute again.

### What the probe LED shows

| LED | Meaning |
|---|---|
| One short flash per second | Awake, contact open |
| Short flickers, about 5 per second | Contact closed |
| Even fast blink, 0.1 s on / 0.1 s off | The station has just entered service mode, or the probe re-linked or restarted while it is on (also while the contact is closed). It stops after 2 minutes to save the battery; service mode goes on (the display still shows SERVICE). |
| One flash per second, a little longer | Probe update running (also in service mode) |
| Off | Asleep |
| SOS (`... --- ...`) three times, then off | No valid probe firmware: reprogram it over cJTAG |

Probe firmware older than protocol 2 does not blink fast, but service mode, probing and probe
updates work with it all the same.

### Opening the page

| Wi-Fi mode (as saved) | Where |
|---|---|
| Access point (`ap`, the default) | Connect to **MH-Probe-Service** with the access-point password and open **http://192.168.4.1/**. |
| Connect to router (`sta`) | The station joins the router when service mode starts. Open the address the router gave it: the serial console prints `Service client URL: http://.../`, and the router's device list shows it. If the router is not reachable within 15 s, the recovery access point MH-Probe-Service starts (http://192.168.4.1/). |
| Router + access point (`apsta`) | Either of the two. |

Log in as **admin** with the web password (`wifi access` prints it over UART). The page shows
the probe status (link, firmware, battery, RSSI, counters), the Service Wi-Fi state with the
time left, probe update, the probe parameters, Wi-Fi settings, station firmware update and
restart.

### Probe parameters from the page

The **Probe parameters** section shows every remote setting of the probe (name, unit, the value
you set, the value the probe runs, its default and the allowed range) and the state (in sync,
sending, probation, failed, ...). Type a value and press **Set**, or **Default** for one
parameter; **All defaults** returns the probe to its built-in values, **Retry** pushes again after
a failure, **Reset probe** restarts it (READY drops until it is back) and **Stay awake** keeps it
out of sleep and standby for that many seconds (up to 30 minutes, for a debugger). The replies
are the same texts as on the UART (`probe config ...`, `probe reset`, `probe awake ...`). The
probe keeps the values in RAM only: a reset, a battery change or every sleep brings back its
built-in values, and the station sends them again when it next hears it. READY is low until the
probe reports them, so change parameters while the machine is not probing. See
[Remote parameters and directives](probe-link.md#remote-parameters-and-directives).

### Switching off

Wi-Fi switches off **10 minutes after the last request from the page**. An open page asks
for the status every second, so it stays on while the page is open and logged in; requests
without the login do not count. Holding the probe contact closed for 1 minute again also
restarts the 10 minutes; the probe does not blink fast again then (only the display and the
serial console confirm it). A station restart ends service mode (Wi-Fi is then on only until the
probe is heard). When Wi-Fi goes off, SERVICE disappears from the display, the serial console
says so, and within about half a second the probe LED returns to its short flashes if it was
still blinking fast. The page then shows "Disconnected".

### Updating the probe from the page

1. Build `probe_bundle.bin` ([firmware/probe_cc1310/README.md](../firmware/probe_cc1310/README.md#making-an-update-bundle)).
2. Switch service mode on and open the page.
3. Under **Probe update**, select `probe_bundle.bin`, leave **Arm the update after upload**
   ticked and press **Upload probe bundle**. READY is low while the bundle is written.
4. The update starts at the probe's next reply window (within about half a second, while the
   probe is awake and its contact open). READY stays low until the probe is back with the
   result. The page shows the progress in percent, the display `PROBE UPDATE nn%`, and the
   probe LED flashes once per second. A typical image takes 10 to 15 seconds. Do not probe
   meanwhile and keep the contact open.
5. The probe restarts into the new firmware and confirms it. The page shows the last result,
   READY returns, and the new firmware blinks fast for 2 minutes.

A contact closure during the transfer stops it; the closure is still reported, and the
update starts again after the release. A closure just after the last chunk is reported the
same way, but the update is not repeated: the probe still sends its result and restarts once
the contact is open again; READY is low from that result until the probe is back. If the new
firmware never gets a reply from the station (its radio does not work, or it hangs before
then), the probe goes back to the old one after at most three tries (about 6 minutes) and
the station reports the failure; a failed update is offered again only after **Arm update**.
That first reply confirms the new firmware and the update shows as done, so a fault that
shows only later (a hang, or a feature that does not work) is not rolled back: install a
fixed bundle the same way while the probe still links, or reprogram it over cJTAG. The
bundle stays on the station; `probe update` over UART arms it too. **Cancel update** (or
`probe update off`) cancels it.

### Updating the station

As for the receiver, with `build/esp32-station/station.ino.bin` (built with
`scripts/build.ps1 -Sketch station`). The upload needs Wi-Fi on (service mode, or right after
power-up). It puts the station into maintenance: READY low and waking paused until the
restart, which follows a successful upload.

## Testing

Automated host tests cover startup, the probe-detection latch, recovery timeout, loss of signal, update lockout, UART commands, credential validation and display labels. Router connection, fallback access point, Wi-Fi shutdown timing, browser settings and uploads still need testing on the receiver. See [testing status](validation.md).

For the station, host tests cover the service policy (boot window, 60 s gesture on frame end times, idle timer, re-hold, maintenance, outputs independent of Wi-Fi), the reply flag and the probe's fast blink, and a co-simulation of probe and station through service mode, including a probe update from the page and an older probe, and the probe parameters and directives (`StationLink.h` and the co-simulation; the page section and `/probe-command` are not host-tested). The page itself, Wi-Fi on the ESP32 while the probe link runs, and the gesture at the machine still need testing on hardware.

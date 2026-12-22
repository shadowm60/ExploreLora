# ExploreLora

A passive LoRa sniffer for the 868 MHz band, built on an ESP32 and ESP-IDF.

It scans a list of LoRa settings (frequency × spreading factor) using the SX1276's channel activity detection (CAD). That is a quick check, a few milliseconds at SF7, for whether a LoRa preamble is on the air. When CAD detects one, the radio switches to receive on that setting and captures the packet. Every packet is logged to the serial console, with its signal strength and a decode of the LoRaWAN or Meshtastic header where possible. A 1.3" OLED shows packets and CAD hits per setting.

It only receives. It never transmits.

It also has radio modes that listen for **wireless M-Bus** telegrams from utility meters (water, heat, gas, electricity) on 868.95 MHz (T1/C1) and 868.3 MHz (S1), and list every meter they hear. See [Meter listening](#meter-listening-wireless-m-bus).

A **spectrum scanner** mode sweeps the band measuring signal strength, so you can see where anything transmits, whatever the protocol. See [Spectrum scanner](#spectrum-scanner).

Two more decoder modes: **868.3 MHz sensors** (LaCrosse, Fine Offset/Ecowitt and Bresser weather and temperature sensors) and a **Z-Wave** listener that lists the Z-Wave networks and nodes nearby. See [Weather and temperature sensors](#weather-and-temperature-sensors) and [Z-Wave listener](#z-wave-listener).

It also connects to Wi-Fi and serves a dashboard, so you can place it outdoors and check on it from a phone or laptop. Firmware updates can be installed over Wi-Fi too, and a failed update rolls back on its own. See [Wi-Fi and dashboard](#wi-fi-and-dashboard) and [Updating over Wi-Fi](#updating-over-wi-fi-ota).

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit V1 | ESP32-WROOM-32 |
| RFM96 LoRa module, 868 MHz version | SX1276 chip. An RFM95 also works. |
| 1.3" OLED, 128×64, I2C | SH1106 controller, address 0x78 (7-bit 0x3C) |
| Antenna | 82 mm straight wire (quarter wave at 868 MHz) |

> RFM96 modules are also sold in a 433 MHz version. Check the sticker says 868: a 433 MHz module hears very little at 868 MHz.

## Wiring

| Part | Pin | DevKit V1 |
|---|---|---|
| LoRa | 3.3V / GND | 3V3 / GND |
| LoRa | SCK | D18 |
| LoRa | MISO | D19 |
| LoRa | MOSI | D23 |
| LoRa | NSS | D5 |
| LoRa | RESET | D14 |
| LoRa | DIO0 | D26 |
| LoRa | ANT | 82 mm straight wire |
| OLED | VCC / GND | 3V3 / GND |
| OLED | SDA | D21 |
| OLED | SCL | D22 |

The BOOT button on the DevKit (GPIO0) is the user button. Power the LoRa module from 3.3 V only.

## Build and flash

You need ESP-IDF v6.x.

```sh
source ~/.espressif/tools/activate_idf_v6.1.sh   # or: . $IDF_PATH/export.sh
idf.py set-target esp32                           # first time only
idf.py build flash monitor
```

Press `Ctrl+]` to leave the monitor.

## What it listens for

The scan list is the `groups[]` table in [main/main.c](main/main.c). Each group is one frequency scanned over a range of SFs:

| Group | Freq (MHz) | BW (kHz) | SF | Sync word | Preamble |
|---|---|---|---|---|---|
| LoRaWAN | 868.1 / 868.3 / 868.5 | 125 | 7–12 | 0x34 | 8 |
| Meshtastic (LongFast, EU) | 869.525 | 250 | 11 | 0x2B | 16 |

That's 19 settings in total. All use coding rate 4/5 and normal IQ. To scan more, add a group, for example the other EU868 LoRaWAN channels, `867.1`–`867.9`. SF must be between 7 and 12.

## How the scan works

The SX1276 can listen on only one frequency and SF at a time, and CAD detects only a packet's preamble. A packet is caught only if its setting gets checked while its preamble is on the air, with enough preamble left for the receiver to lock on.

Preamble length is measured in symbols, and a symbol doubles in length with each SF step: about 1 ms at SF7/125 kHz and 33 ms at SF12. A single CAD check therefore covers about the same number of symbols at any SF. To give every setting an equal share of radio time, the scanner checks each setting in proportion to 1 / symbol time. SF7 is checked 32× as often as SF12. Raise a group's `weight` to give it a bigger share.

Each loop:

1. Pick the next setting and run CAD on it.
2. If nothing is detected, move on to the next setting.
3. If CAD detects a preamble, switch to single receive with a timeout. If a LoRa header arrives, wait for the whole packet, then queue it for logging.

The radio task runs on core 1. Logging, the OLED, the button, Wi-Fi and the web server all run on core 0, so serial output, display updates and web requests never pause the scan.

This catches more traffic than listening on one setting at a time, but it doesn't catch everything. The 60-second serial summary shows, for each setting, how often it was revisited and how long its preamble lasts. If the revisit interval is shorter than the preamble, most packets on that setting are caught. If it's several times longer, only a fraction are. Fewer settings in the list means more frequent checks for each.

## Meter listening (wireless M-Bus)

Many European water, heat and gas meters, and some electricity meters, broadcast their readings every few seconds to minutes using **wireless M-Bus** (EN 13757-4). The SX1276 can receive these in its FSK mode.

Switch modes on the dashboard under **Radio mode**, or with `curl -d mode=<mode> http://<ip>/api/mode`. The mode is saved and survives reboots. LoRa scanning stops while wM-Bus is active, because the radio can only do one at a time.

| Mode | API value | Listens on |
|---|---|---|
| LoRa scan | `lora` | the LoRa CAD scan |
| wM-Bus T1/C1 | `wmbus` | 868.95 MHz, T1 and C1 |
| wM-Bus S1 | `wmbus_s` | 868.3 MHz, S1 |
| wM-Bus both | `wmbus_alt` | alternates between the two every 15 s; best while you're still looking for your meter |

### What it receives

- **T1** (3-of-6 coded, 100 kchip/s) and **C1** (100 kbit/s, frame formats A and B), both on **868.95 MHz**. These are the most common meter modes. One sync pattern (`0x543D`) catches both, and the bytes after it tell them apart.
- **S1** on **868.3 MHz**: 32.768 kchip/s, Manchester coded, sync `0x7696`, frame A. The radio removes the Manchester coding in hardware. The two possible Manchester conventions give inverted bits, so the decoder tries both, and keeps whichever passes the CRC from the first good telegram on.
- Only telegrams whose CRCs all match are kept, and the CRCs are removed before logging. False syncs on noise are only counted (`bad CRC` / `bad coding`).
- In "both" mode, each band is covered only half the time. A meter that sends every few minutes can take a while to appear. Once you know which band your meter uses, switch to that band alone.

### Finding your meter

Every telegram has an unencrypted header, which the firmware decodes:

| Field | Example | Meaning |
|---|---|---|
| Manufacturer | `KAM`, `ELS`, `DME`, `APA` | three-letter code from the M field |
| **ID** | `12345678` | 8-digit meter address, usually the **serial number printed on the meter** |
| Version / type | `0x1B`, `water (0x07)` | device type: electricity, gas, heat, water and so on |
| Encryption | `none`, `AES-CBC (mode 5)` | read from the transport header when CI is 0x7A, 0x72 or 0x78 |

The dashboard's **wM-Bus meters** table, the OLED and the 60-second serial summary list every meter heard, with the number of telegrams, RSSI and when it was last heard. You'll usually see the neighbours' meters too. Pick out yours by matching the ID with the number on your meter's label, and check that it reappears at the interval the meter sends at.

A serial or web log line looks like this:

```
[812] wM-Bus T1 frame A RSSI=-71 len=53 M=ELS ID=12345678 ver=0x33 type=gas(0x03) C=0x44 CI=0x7A enc=AES-CBC (mode 5) (#4 from this meter)
  hex: 344493157856341233037A2A002025...
```

The `hex` line is the full link-layer telegram without CRCs, the format tools like wmbusmeters accept.

### Encryption

If `enc` shows `none`, the readings are in the telegram in plain form, and can be decoded later. If it shows an AES mode, the payload can only be read with the meter's 16-byte key. Knowing what the meter displays doesn't help: AES isn't vulnerable to that kind of known-plaintext guessing. Ask the utility or meter operator for the key, sometimes called the "AES key" or "OMS key"; in some countries customers are entitled to it. Decoding and sending readings to Home Assistant is a later step.

## Spectrum scanner

Radio mode **Spectrum scan** (API value `spectrum`) turns the SX1276 into a simple spectrum analyser. It doesn't decode anything: it steps across the band and measures the signal strength at each frequency. Use it to find out what's active around you, then pick a decoder mode for what you find.

### How it works

- **Sweep:** the radio receives in FSK at a fixed, maximum gain. For each frequency it retunes, waits for the receiver to settle, and reads the RSSI. The default sweep is **863.0–870.0 MHz in 50 kHz steps** (141 points). The sweep time is measured and shown; roughly 50 ms is expected.
- **What it keeps for each frequency:**
  - *latest*: the most recent reading
  - *peak*: the highest reading since the last reset
  - *average*: a slow running average, which is the noise floor
  - *bursts*: the number of sweeps in which that frequency was **10 dB above its own average**. This finds devices that transmit briefly and occasionally.
- **Zooming:** choose any range inside 862–871 MHz (the module's antenna matching is for 868 MHz), with steps of 10, 25, 50, 100 or 200 kHz, at most 512 points. Finer steps use a narrower measurement bandwidth and a longer settle time, so a sweep takes longer. For example, 868.0–869.0 MHz at 10 kHz is 101 points.
- **Short bursts:** a short transmission is only caught if the sweep is at its frequency while it's on the air. A 5 ms burst on a 50 ms sweep is seen about one time in ten, so let the scanner run for a while and watch the peak-hold and burst counts. Continuous signals, such as RFID readers or audio links, show up straight away.

### Dashboard

When the mode is active, the **Spectrum** section shows:

- a live chart of peak hold (orange), average (grey) and latest (blue), with dashed markers at known channels: LoRaWAN, Z-Wave, wM-Bus, Meshtastic. Move the mouse over it to read the frequency and values.
- a **waterfall** (time runs downwards; colour shows the level above the noise floor).
- the **most active frequencies**, ranked by burst count, with a guess at what usually sits there, for example `868.300 MHz: LoRaWAN ch2 / sensors / HomeMatic / wM-Bus S1 / KNX-RF`.
- range controls (start, stop, step), **Full band**, and **Reset peaks**.

On the OLED in this mode: page 2 is a bar graph (bars show the latest sweep, dots the peak hold, over −125 to −45 dBm), page 3 the most active frequencies, and page 4 the sweep stats. The 60-second serial summary lists the 10 most active frequencies.

API:

| Endpoint | Method | What it does |
|---|---|---|
| `/api/spectrum` | GET | range, sweep count and time, noise floor, and the arrays `recent` (max since the previous request), `peak`, `avg`, `hits` |
| `/api/spectrum/range` | POST `start=868.0&stop=869.0&step=10` | set the sweep range (MHz) and step (kHz) |
| `/api/spectrum/reset` | POST | clear peak hold, averages and burst counts |

## Weather and temperature sensors

Radio mode **868.3 sensors** (API value `sensors`) receives FSK on 868.3 MHz and decodes common wireless weather and temperature sensors. These sensors send unencrypted readings every few seconds to about a minute.

| Protocol | Data rate | Examples | What's decoded |
|---|---|---|---|
| LaCrosse IT+ | 17.24 kbit/s, 9.58 kbit/s | TX29, TX35, TX25, many "868 MHz" thermometers | sensor ID, temperature, humidity, low battery |
| Fine Offset / Ecowitt | 17.24 kbit/s | WH31 (thermo-hygro), WH24/WH65B (weather station), WH51, WH41, WH45, WH57 | WH31 and WH24: ID, channel, temperature, humidity, battery; others: ID and type |
| Bresser 5-in-1 | 8.06 kbit/s | Bresser weather stations | ID; temperature and humidity are decoded but **unverified** |
| Bresser 6-in-1 | 8.06 kbit/s | newer Bresser stations and sensors | ID only |

The sensors use different data rates, so the receiver cycles through 17.24, 9.58 and 8.06 kbit/s, 8 s each. Each frame is accepted only if its checksum matches. A strong frame (above −95 dBm) with a valid sync word but no known format is logged as `unknown 868.3 FSK frame` with its hex, at most once every 2 s, so you can see that something else is there.

Notes:
- **LaCrosse IDs change** when the sensor's battery is replaced. Identify your sensor by temperature and signal strength.
- **Sensors that use pulse-width OOK** (many cheap 433 MHz-style protocols) can't be decoded with this wiring: that needs the module's DIO2 pin wired to the ESP32.

The dashboard shows a table of sensors heard (protocol, ID, channel, temperature, humidity, battery, frame count, RSSI, last heard), the OLED shows a list on page 2 and counters on page 3, and the 60 s serial summary lists every sensor.

## Z-Wave listener

Radio mode **Z-Wave** (API value `zwave`) listens on the two EU Z-Wave channels and lists every Z-Wave network and node it hears:

| Channel | Frequency | Data rate |
|---|---|---|
| R2 | 868.40 MHz | 40 kbit/s |
| R3 | 869.85 MHz | 100 kbit/s |

It switches channel every 4 s. Sources disagree on which FSK tone this chip sees as a 1 for Z-Wave, so it also tries both polarities, and keeps the right one per channel once a frame passes its checksum (XOR for R2, CRC-16 for R3).

For each frame it logs the **Home ID** (one per Z-Wave network, i.e. per controller), source and destination node, frame type (singlecast, multicast, ack, routed), sequence number and the command class (e.g. `SWITCH_BINARY`, `SENSOR_MULTILEVEL`, `METER`). Frames using `SECURITY` (S0) or `SECURITY_2` (S2) have encrypted payloads; the node is flagged as secure.

Limits:
- **R1 (9.6 kbit/s, Manchester)** isn't supported. Only very old devices use it on its own.
- **The R3 header layout** (separate sequence-number byte) follows the G.9959 standard but hasn't been checked on air. If R3 frames show odd destinations or command classes, that's the first thing to look at. Home ID and source node are unaffected.
- **Z-Wave Long Range** isn't in the EU band plan, so it isn't covered.

## Wi-Fi and dashboard

### First setup

1. Flash and power the board. With no Wi-Fi saved, it opens a setup network called **`ExploreLora-XXXX`** (the last 4 characters come from the board's MAC address). The password is **`explorelora`**. To change it, see [Settings](#settings).
2. Connect a phone or laptop to that network and open **http://192.168.4.1**.
3. Under **Wi-Fi**, press **Scan**, pick your network, enter its password, then press **Save and reboot**.
4. The board reboots and joins your network. Its IP address is shown on the OLED for the first minute after boot, and in the serial log. Open `http://<that IP>` from any device on the same network.

Wi-Fi credentials are stored in the ESP32's NVS flash, so they survive reboots and reflashing. `idf.py erase-flash` deletes them.

### When the board can't connect

- **At boot:** if the saved network isn't reachable within 20 s, the board also opens the setup network, so you can still reach it at 192.168.4.1. It keeps retrying your network every 5 s. Once it connects, the setup network closes, unless a device is still connected to it.
- **While a device is connected to the setup network:** retries pause, because each retry briefly changes the Wi-Fi channel and would disconnect that device.
- **Link drops later:** it reconnects automatically.

To change networks, use the dashboard form, or press **Forget Wi-Fi**. Without a browser, hold the BOOT button for more than 5 s: that erases the saved network and reboots into setup mode.

### Dashboard

At `http://<board IP>/`:

- **Status cards:** mode (SCAN or LOCK), CAD checks per second, packets, suspect-noise packets, CAD hits and uptime.
- **Settings table:** checks per second, hits, packets, misses and last RSSI for every setting, plus the noise floor per frequency. The **Lock** button on each row switches to continuous receive on that setting. This works for any setting, unlike the BOOT button, which locks only on the last active one. **Resume scan** goes back to scanning.
- **Live log:** the same packet and `cad-miss` lines as the serial console. The board keeps the last 40 events. The page polls every 2 s and keeps up to 600 lines.
- **Wi-Fi:** scan, save, or forget a network.

The same data is available as JSON for scripts. `/api/status` also includes the radio mode, wM-Bus counters, the meter table, and the firmware version and slot:

| Endpoint | Method | What it does |
|---|---|---|
| `/api/status` | GET | scanner state, per-setting stats, noise floors, Wi-Fi state |
| `/api/log?since=N` | GET | log lines with sequence number above N, plus the latest `seq` |
| `/api/lock` | POST `combo=N` | lock on setting N (the index into `settings`); `-1` resumes the scan (LoRa mode only) |
| `/api/mode` | POST `mode=lora`, `wmbus`, `wmbus_s`, `wmbus_alt`, `spectrum`, `sensors` or `zwave` | switch radio mode (saved across reboots) |
| `/api/spectrum`, `/api/spectrum/range`, `/api/spectrum/reset` | | see [Spectrum scanner](#spectrum-scanner) |
| `/api/scan` | GET | nearby Wi-Fi networks |
| `/api/wifi` | POST `ssid=..&pass=..` | save credentials and reboot |
| `/api/wifi/forget` | POST | erase credentials and reboot |
| `/api/ota` | POST (raw `.bin`, header `X-OTA-Key`) | install firmware and reboot |

Example: `curl -s http://192.168.1.42/api/status | python3 -m json.tool`

> **Security:** the dashboard has no login. Anyone on the same network, or on the setup network, can view it, lock the scanner, or change the Wi-Fi settings. Firmware uploads do need the OTA key. The Wi-Fi password is stored unencrypted in flash. Use it on a network you trust, and change both default passwords (see [Settings](#settings)).

## Updating over Wi-Fi (OTA)

Flash memory holds two firmware slots, `ota_0` and `ota_1`. An update is written to the slot that isn't running, and the board then reboots into it. If the new firmware doesn't work, the board switches back to the old one.

> **Once, over USB:** the partition layout and bootloader changed when OTA was added, so the first flash of this version must be over USB (`idf.py flash`). Saved Wi-Fi is kept. Every later update can go over Wi-Fi.

### Installing an update

1. Bump `PROJECT_VER` in [CMakeLists.txt](CMakeLists.txt) so you can tell versions apart, then run `idf.py build`.
2. Upload `build/explore_lora.bin` using either of these:
   - **Dashboard:** in the **Firmware** section, choose the file, enter the OTA key, and press **Upload and reboot**.
   - **Command line:** run `OTA_KEY=<your key> tools/ota_upload.sh 192.168.1.42`.
3. The board checks the image, writes it, and reboots. The dashboard's Firmware line shows the new version, `- new, verifying...` while it's on trial, and the version still in the other slot.

### Safety checks

- **Upload checks:** an upload is rejected without the correct `X-OTA-Key`, if the file isn't an ESP-IDF app for this project, or if it's too big. The image is also verified (checksum and SHA-256) before the board switches to it. A connection dropped partway leaves the running firmware untouched.
- **Rollback:** a newly installed firmware is on trial. Within **120 s** it must have a working radio and be reachable, meaning connected to the saved Wi-Fi network, or with the setup network open if no network is saved. It must then stay that way for 10 s. If not, or if it crashes or reboots during the trial, the bootloader switches back to the previous firmware.
- **Network down during an update:** if the saved Wi-Fi network is down when the update reboots, the new firmware fails its trial and the board returns to the old version. That's harmless: upload again once the network is back.

## Settings

Set these with `idf.py menuconfig`, under **ExploreLora**, or add them to `sdkconfig.defaults`:

| Option | Default | What it does |
|---|---|---|
| `CONFIG_EXPLORELORA_AP_PASSWORD` | `explorelora` | WPA2 password of the setup network (at least 8 characters) |
| `CONFIG_EXPLORELORA_OTA_KEY` | `explorelora-ota` | key needed to upload firmware |
| `CONFIG_EXPLORELORA_OTA_VERIFY_S` | `120` | time a new firmware has to pass its trial before it's rolled back |

Changing these takes effect with the next flash or OTA update. If you edit `sdkconfig.defaults` after a build, delete `sdkconfig` first so the change is picked up.

## Using it

### BOOT button

- **Short press:** if the screen is off, turn it on for 60 s, showing the Wi-Fi info page. If it's already on, go to the next page and restart the 60 s.
- **Very long press (over 5 s):** erase the saved Wi-Fi network and reboot into setup mode.
- **Long press (over 0.8 s):** stop scanning and stay in continuous receive on the setting of the last packet. If there's no packet yet, it uses the setting of the last CAD hit, or else Meshtastic. Long-press again to resume scanning. Locking on a setting catches every packet there, at the cost of hearing nothing elsewhere.

### OLED pages

To save power, the screen is on for only **60 s** after boot or after the last button press. Then the display and its built-in voltage converter switch off, and the firmware stops sending it updates. Press BOOT to wake it. Everything else keeps running while the screen is off, and the dashboard shows the same information.

**1. Wi-Fi info**: shown at boot and whenever the screen wakes.

```
ExploreLora 0.6.0          <- firmware version
                              connected:            setup network open:
WiFi:                         Setup AP:
MyHomeNetwork                 ExploreLora-AB12
IP:                           pw explorelora
192.168.1.42                  http://192.168.4.1
                              retry MyHomeNetwork   <- only if a network is saved
screen off in 42s
```

If a network is saved but the board isn't connected yet, the page shows `Connecting to:` and the network name.

In wM-Bus mode, pages 2 and 3 become a **meter list** (manufacturer, ID, type and telegram count, busiest first) and **wM-Bus counters** (syncs, OK, bad CRC, bad coding). Page 4 shows the last telegram. In sensor mode, pages 2 and 3 are the **sensor list** and **sensor counters** (current data rate, syncs, valid frames, unknown frames); in Z-Wave mode they are the **node list** (home ID, node, frame count) and **Z-Wave counters** (current channel, syncs, valid frames, bad checksums). Page 4 then shows the last frame. In LoRa mode the pages are:

**2. Packets (`PK`)** and **3. CAD hits (`CD`)**: grids of counts per setting.

```
PK 868.1 868.3 868.5      <- header: page, then one column per LoRaWAN frequency
 7     5     2     0      <- SF7 row
 8     0     1     0
 9     3     0     0
10     0     0     0
11     1     0     0
12     0     0    *0      <- * marks the locked setting
Mesh 869.525 S11   12     <- single-SF groups get one row each
```

CAD hits without packets are normal. They come from noise, from preambles caught too late to lock on, and from non-LoRa signals. A setting with many hits but few packets has some activity, and is worth locking on to.

**4. Last packet**: frequency, SF and CRC result, then RSSI, SNR and length, then the decoded fields (LoRaWAN type and DevAddr/FCnt or DevEUI, or Meshtastic sender and destination).

**5. Scanner**: mode (SCAN or LOCK), CAD checks per second, total CAD hits, packets, RX misses (a CAD hit that produced no packet), packets dropped because the log queue was full, uptime, and the Wi-Fi state on the bottom line: `IP 192.168.x.y` when connected, `AP ExploreLora-XXXX` when the setup network is open, or `WiFi connecting...`.

### Serial output (115200 baud)

At start-up it prints the measured noise floor for each frequency (200 ms of continuous receive), then lists every setting with its preamble duration. Then each packet looks like:

```
[42] #3 LoRaWAN 868.100MHz SF7 BW125 len=23 RSSI=-87.2 SNR=9.5 ferr=-1200Hz CRC_OK
  hex: 40A1B2C326800A000...
  LoRaWAN UnconfUp DevAddr=26C3B2A1 FCnt=10 FOpts=0 FPort=1 (TTN)
[97] #4 Meshtastic 869.525MHz SF11 BW250 len=48 RSSI=-91.0 SNR=6.2 ferr=850Hz CRC_OK
  hex: FFFFFFFF...
  Meshtastic from=!a1b2c3d4 to=^all id=1234abcd hop=3/3 ch=0x08
```

- `[42]`: seconds since boot. `#3`: running packet count. `(locked)` is added when the packet arrived in lock mode.
- `CRC_OK`, `CRC_BAD`, `NO_CRC`: packets with a bad CRC are still logged, since they still show that something is transmitting. `NO_CRC` means the sender didn't include a CRC.
- `ferr`: the frequency offset between the sender and this receiver.
- `SUSPECT_NOISE`: the packet has no CRC, and either its SNR is below what that SF can decode (SF7 −7.5 dB … SF12 −20 dB) or it's on a LoRaWAN setting, where uplinks always carry a CRC. These are noise that passed the LoRa header's 5-bit checksum by chance. They're logged but not decoded, and the OLED shows `noise?`.
- **LoRaWAN fields:** message type, DevAddr, frame counter, FOpts length and FPort. For join requests: JoinEUI and DevEUI. DevAddrs starting `0x26` or `0x27` are marked `(TTN)` (The Things Network).
- **Meshtastic fields:** sender and destination node IDs, packet ID, hop limit/start and channel hash. The message content is encrypted, so it's shown as hex only.

Each CAD hit that doesn't produce a packet gets its own line:

```
[315] cad-miss 868.300MHz SF8 peak=-96dBm (floor -118, +22dB) no preamble lock
```

`peak` is the strongest signal seen while trying to receive after the hit. A peak near the floor (within a few dB) means CAD triggered on noise. A peak well above the floor with `no preamble lock` means something strong was transmitting, but it wasn't a LoRa packet on that setting: often an FSK device such as a meter, a sensor or home automation, which are common on 868.3 MHz. A strong peak with `header but no packet` suggests real LoRa traffic that was lost mid-packet.

Every 60 s it prints a summary:

```
--- summary: 412 CAD checks/s, 7 pkts (2 suspect noise), 0 dropped
    setting          revisit  preamble  cad_avg  hits  pkts  miss
    LoRa 868.100 SF7    45.1ms    12.5ms   1.62ms    14     5     9
    ...
```

- `revisit`: average time between checks of that setting.
- `preamble`: how long that setting's preamble lasts on the air.
- `cad_avg`: average time one CAD check took, including the hits that went on to receive.
- `miss`: CAD hits that produced no packet.

These example numbers show the format, not measured values. Check your own summary for real ones.

To capture a log: `idf.py monitor | tee capture.log`

## Project layout

```
main/main.c     scan list, CAD scheduler (radio task), decoders, OLED pages, button (UI task), status JSON
main/wifi_mgr.c Wi-Fi: credentials in NVS, station mode with reconnect, setup access point fallback
main/web.c      HTTP server: dashboard page, JSON API, live log buffer
main/ota.c      firmware upload (POST /api/ota), image checks, rollback guard
main/wmbus.c    wireless M-Bus T1/C1 and S1: 3-of-6 / Manchester, frame A/B, CRC, header parsing
main/spectrum.c spectrum sweep: RSSI per frequency, peak hold, average, burst counts
main/sensors.c  868.3 MHz sensors: LaCrosse IT+, Fine Offset/Ecowitt, Bresser decoders and sensor table
main/zwave.c    Z-Wave R2/R3 listener: frame checks, header and command class decode, node table
main/Kconfig.projbuild   menuconfig options (passwords, OTA key)
partitions.csv  NVS + two 1.9 MB OTA app slots
tools/ota_upload.sh      upload a build over Wi-Fi with curl
main/sx1276.c   minimal SX1276 driver: LoRa config, CAD, single/continuous receive; FSK receive (SPI3 / VSPI)
main/sh1106.c   minimal SH1106 I2C OLED driver with 5x7 font (21x8 characters)
sdkconfig.defaults
```

It has no dependencies beyond ESP-IDF itself.

## Limitations and ideas

- **One radio, one setting at a time.** CAD scanning covers many settings, but each one only part of the time. To catch every packet on a busy setting, lock on it. Seeing all channels and SFs at once needs an SX1302-based gateway.
- **No LoRaWAN downlinks.** Gateways send downlinks with inverted IQ, and on RX2 (869.525 MHz, SF9 in EU868). Neither is in the default table.
- **The OLED grid has 3 columns.** It shows the first 3 multi-SF groups. Other single-SF groups fill the rows that are left. The serial summary always lists every setting.
- **No Meshtastic decryption.** Packets sent with the default channel key could be decrypted with AES-CTR.
- **No log storage.** An SD card or SPIFFS could store captures.

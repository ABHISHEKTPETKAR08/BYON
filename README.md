# BYON: Build Your Own Network (Wi-Fi Radar on a NodeMCU)

A Computer Networks (5th semester) project: one **ESP8266 NodeMCU** runs its own Wi-Fi network, with no router, internet or cloud. It hands out IP addresses itself and serves a **live ultrasonic radar** to any phone or laptop that joins.

## What the network does
| Item | Value |
|---|---|
| Network name / security | `My_Custom_Network`, WPA2-PSK (CCMP) |
| Radio | 2.4 GHz, channel 1, 20.5 dBm |
| Addressing | DHCP server on the NodeMCU, `192.168.4.0/24`, gateway `192.168.4.1` |
| Topology | Star (infrastructure BSS): NodeMCU access point + up to 8 clients |
| Application | HTTP server on port 80 + JSON REST API |

Open **http://192.168.4.1** after joining the network. The demo password, `Password123`, is set in the sketch; change it before reusing this anywhere else.

## Radar features
- An SG90 servo sweeps an HC-SR04 ultrasonic sensor from 10° to 170°.
- 3 pings per position, and 2 of 3 must agree (median filter). Distance is corrected for air temperature; range is 50 cm – 4 m.
- The servo signal is switched off during each ping, so motor noise can't disturb the sensor.
- **Motion detection:** the radar learns the empty room, then marks new or moved objects (a change of more than 25 cm) as **MOVING** (orange).
- **Target lock:** tap a blip on the radar page; the radar tracks it within ±14° and the buzzer beeps faster as it gets closer.

## Wiring (final build: `NodeMCU_Radar`)
| Component | Pin | NodeMCU |
|---|---|---|
| SG90 servo | signal / + / − | D1 / VIN (5 V) / GND |
| HC-SR04 | VCC / TRIG / GND | VIN / D3 / GND |
| HC-SR04 ECHO | voltage divider | 1 kΩ → D2, 2 kΩ from D2 → GND |
| Active buzzer module | VCC / I/O / GND | 3V3 / D0 / GND |

ECHO outputs 5 V, but the ESP8266 pins accept only 3.3 V, so the 1k/2k divider brings it down to about 3.3 V.

## REST API
| Method | Path | Purpose |
|---|---|---|
| GET | `/api/radar` | Radar state, 91 distance points (mm), motion flags |
| POST | `/api/lock?angle=<deg>` | Lock the object nearest that angle |
| POST | `/api/unlock` | Return to scanning |
| POST | `/api/config?range=<cm>&temp=<C>&precise=0\|1` | Change range, air temperature, precision mode |
| POST | `/api/bgreset` | Relearn the room background |

## Flashing
Requires [arduino-cli](https://arduino.github.io/arduino-cli/), the ESP8266 board package, and Python with `esptool` and `pyserial`.
```powershell
powershell -ExecutionPolicy Bypass -File .\ESP_AP_WebServer\tools\flash.ps1 -Sketch .\NodeMCU_Radar -NoErase
```
The script finds the board, identifies the chip, compiles, flashes and prints the boot log.

## Repository layout
| Folder | Contents |
|---|---|
| `NodeMCU_Radar/` | **Final demo firmware** (radar + Wi-Fi network + web UI) |
| `NodeMCU_Radar_OLED/` | Same radar with a 1.3″ OLED live scope (OLED on D5/D6) |
| `NodeMCU_Radar_Smooth/` | Continuous-glide sweep variant |
| `ESP_AP_WebServer/` | First step: access point + status dashboard, plus tools (`flash.ps1`, `network_test.ps1`, `serial_monitor.py`) |
| `ESP32_IoT_Hub/`, `ESP8266_IoT_Hub/` | IoT hub: device table, sensors, LED control, node reporting API |
| `ESP32_Radar/` | Single-station radar ported to the ESP32 |
| `Radar_Base_NodeMCU/`, `Radar_Scanner_ESP32/` | Two-station design linked by nRF24L01+ (experimental) |
| `Radar_ComponentTest/` | Per-component test firmware + `radar_test.py` + `WIRING.md` |
| `Radar_PowerDiag/` | Power diagnostic used to find a servo-noise problem |
| `RADAR_LINK_WIRING.md` | Breadboard wiring for the two-station design |
| `BYON_*_PROMPT.md` | Prompts used to generate the presentation |

## Testing
`ESP_AP_WebServer/tools/network_test.ps1` checks the network layer by layer once a laptop has joined: Wi-Fi association, DHCP lease, ARP, ping, traceroute, TCP port 80, HTTP responses, and isolation from the internet.

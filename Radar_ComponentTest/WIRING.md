# Radar wiring guide: NodeMCU v1.0 (ESP8266 / ESP-12E)

> **Final build (NodeMCU_Radar) is Wi-Fi only: the nRF24 is not used.** Leave D4–D8 unconnected.
>
> | Part | Connections |
> |---|---|
> | Servo | orange → D1, red → VIN, brown → GND |
> | HC-SR04 (long range, 5 V) | VCC → **VIN**, TRIG → D3, GND → GND, ECHO → **1 kΩ** → D2, plus **2 kΩ** from D2 to GND |
> | Buzzer module | VCC → 3V3, I/O → D0, GND → GND |
>
> The 1k/2k divider turns the 5 V ECHO pulse into about 3.1–3.3 V, which is safe for D2. On 5 V the HC-SR04 reaches 2–4 m, versus about 0.5–1 m on 3V3.
> Reason: a power test showed the servo's current spikes on VIN reset the nRF24 module (15 resets in 10 s with the servo moving, 0 without).

**Unplug the USB cable before you wire anything.** Plug it back in only after you've checked every connection.

## 1. Power rails (do this first)

| From | To | Why |
|---|---|---|
| NodeMCU **VIN** | breadboard **+ rail** (red) | about 5 V from USB, used by the servo, HC-SR04 and nRF adapter |
| NodeMCU **GND** | breadboard **− rail** (blue) | common ground for everything |
| 470–1000 µF capacitor (if you have one) | across + and − rails, **long leg to +** | absorbs servo current spikes so the board doesn't reset |

> **There is no pin labelled "5V" on this NodeMCU.** **VIN** is the 5 V source: with USB connected it outputs about 4.6–4.9 V (USB 5 V minus a diode drop). With the antenna at the top and USB at the bottom, VIN is usually the **bottom pin of the A0-side row**, right next to the USB connector, with GND just above it. Check the printed labels on your board.
> **3V3** comes from the board's small 3.3 V regulator, which also powers the ESP8266. **Don't** power the servo, HC-SR04 or nRF24 adapter from 3V3: the servo would brown out the ESP8266, and the HC-SR04 and the adapter need 5 V.
> Check it before wiring: plug in USB and measure VIN to GND with a multimeter. You should see 4.5–5 V.

> The NodeMCU is wide. On a single breadboard it leaves only one row of holes free on one side. Put it across the centre gap with one side's pins free, or use two breadboards side by side.

## No-resistor build (use this if you have no resistors)

| Component | Pin | Connect to |
|---|---|---|
| **HC-SR04** | VCC | **3V3** (not VIN: on 3.3 V the ECHO pulse is 3.3 V, safe for D2) |
| | GND | − rail |
| | TRIG | **D3** |
| | ECHO | **D2 directly** |
| **Servo** | brown / red / orange | − rail / + rail (VIN) / **D1** |
| **Active buzzer module** | VCC / I/O / GND | **3V3** (not VIN) / **D0** / − rail. Most modules beep on LOW. If yours beeps constantly, send `buzzinv`. |
| **nRF24 adapter** | VCC, GND, CE, CSN, SCK, MOSI, MISO | VIN, GND, D4, D8, D5, D7, D6 |

**If the HC-SR04 gives "no echo" on 3V3:** some HC-SR04 boards need 5 V to work. Get any two resistors where one is about **twice** the other (1k + 2k, 1k + 2.2k, 4.7k + 10k, 10k + 22k) and use the divider below with VCC on VIN. The **HC-SR04P** and **RCWL-1601** versions are made for 3.3 V.

⚠️ **Don't** connect ECHO directly to D2 while the HC-SR04 is powered from VIN (5 V). The ESP8266's pins aren't rated for 5 V, and that can damage the pin or the chip.

## 2. Component connections (with resistors)

| Component | Component pin | Connect to | NodeMCU GPIO |
|---|---|---|---|
| **Servo SG90** | Brown | − rail | – |
| | Red | + rail (5 V) | – |
| | Orange (signal) | **D1** | GPIO5 |
| **HC-SR04** | VCC | + rail (5 V) | – |
| | GND | − rail | – |
| | TRIG | **D3** | GPIO0 |
| | ECHO | **through the divider below** → **D2** | GPIO4 |
| **Passive buzzer** | + (long leg / `S`) | 100 Ω resistor → **D0** | GPIO16 |
| | − (`-`) | − rail | – |
| **nRF24 base adapter** | VCC | + rail (**5 V**, NOT 3V3) | – |
| | GND | − rail | – |
| | CE | **D4** | GPIO2 |
| | CSN | **D8** | GPIO15 |
| | SCK | **D5** | GPIO14 |
| | MOSI | **D7** | GPIO13 |
| | MISO | **D6** | GPIO12 |
| | IRQ | not connected | – |

### HC-SR04 ECHO voltage divider (required)
ECHO outputs 5 V, but ESP8266 pins tolerate only 3.3 V.

```
HC-SR04 ECHO ──[ 1 kΩ ]──┬──── D2
                         │
                      [ 2 kΩ ]
                         │
                        GND
```
If you don't have a 2 kΩ resistor, use two 1 kΩ in series. 10 kΩ + 20 kΩ also works. If your sensor is marked **HC-SR04P** (the 3.3 V version), you can skip the divider and power it from 3V3.

### nRF24 base adapter notes
- The base adapter has its own 3.3 V regulator. **Feed it 5 V.** Giving it 3.3 V leaves the module under-powered and unreliable.
- Plug the nRF24 module into the adapter with the **antenna pointing away** from the adapter's pins, and screw the antenna on before powering up.
- The adapter's labels are printed next to its 8 pins. Wire them by label, not by position.

### Passive buzzer notes
- A **2-pin bare buzzer**: + to the 100 Ω resistor, then D0. − to GND.
- A **3-pin module** (`S`, middle, `-`): `S` to D0 (the module has its own resistor, so skip the 100 Ω), `-` to GND, leave the middle pin unconnected.
- If it's too quiet, drive it through an NPN transistor (BC547/2N2222).

## 3. Pins you must keep free of sensor outputs
D3, D4 and D8 decide how the ESP8266 boots. The parts above only *read* those pins (TRIG, CE, CSN are inputs on the modules), so they're safe. **Don't move an output signal (ECHO, a PIR, a button) onto D3, D4 or D8**, or the board may not boot.

## 4. Mechanical build
1. Fix the servo to the breadboard edge or a small base with double-sided tape.
2. Attach the horn at **90°**: power up the test firmware, which centres the servo, then fit the horn pointing straight ahead.
3. Hot-glue or tape the HC-SR04 on the horn, eyes facing forward.
4. Leave the HC-SR04 wires slack enough for a full 0–180° turn.

## 5. Power budget (USB on the laptop gives about 500 mA)

| Part | Typical | Peak |
|---|---|---|
| NodeMCU + Wi-Fi AP | 80 mA | 170 mA |
| SG90 servo moving | 150 mA | 650 mA (stalled) |
| nRF24 PA+LNA transmitting | 15 mA | 115 mA |
| HC-SR04 | 15 mA | 15 mA |

If the board resets when the servo moves, power the servo from a separate 5 V supply (a breadboard power module or 4×AA). **Join its GND to the NodeMCU GND.**

## 6. Testing
After wiring, flash the tester and run its checks:
```powershell
powershell -ExecutionPolicy Bypass -File .\ESP_AP_WebServer\tools\flash.ps1 -Sketch .\Radar_ComponentTest -NoErase -MonitorSeconds 25
python .\Radar_ComponentTest\radar_test.py COM3 sonar        # one component at a time
python .\Radar_ComponentTest\radar_test.py COM3 "servo 0" "servo 180" "servo 90"
python .\Radar_ComponentTest\radar_test.py COM3 buzz nrf scan radar
```

| Test | PASS looks like | If it fails |
|---|---|---|
| `sonar` | 7–10 of 10 echoes, distance matches a ruler ±1 cm | check 5 V on VCC, TRIG→D3, and the divider on ECHO→D2 |
| `servo <deg>` / `sweep` | smooth movement, board doesn't reboot | reboot means low power: add the capacitor or an external 5 V supply |
| `buzz` | three rising beeps | swap the buzzer legs, or check whether it's an *active* buzzer (beeps on plain 5 V) |
| `nrf` | `chip found, nRF24L01+` and a register dump | `no SPI response`: VCC on 5 V, check all five SPI/CE/CSN wires |
| `scan` | `#` bars around channels 1–23 (your Wi-Fi AP) | antenna loose, or a weak 5 V supply to the adapter |
| `radar` | 61 lines of `angle,distance` | sonar or servo issue, see above |

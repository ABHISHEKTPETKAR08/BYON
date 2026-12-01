# Two-station nRF24 radar: breadboard wiring

```
  Phone / laptop ──Wi-Fi──► BASE STATION (NodeMCU)  ◄══ nRF24, 2.508 GHz ══►  SCANNING STATION (ESP32)
                            Wi-Fi network + radar page                        servo + HC-SR04 + buzzer
                            nRF24 #1 (receives)                               nRF24 #2 (transmits)
```

**Unplug USB while wiring.** Each station gets its own breadboard.

---

## The nRF24L01+ module: finding its pins
The module has a **2×4 header**. **Pin 1 = GND has a square pad.** The labels are usually printed on the **back** of the module.

```
 GND □  ● VCC        ← pin 1 (square) and pin 2
 CE  ●  ● CSN
 SCK ●  ● MOSI
 MISO●  ● IRQ
```
- The 2×4 header doesn't fit a breadboard, so use **female-to-male jumpers**: female end on the module, male end in the breadboard.
- ⚠️ **VCC must be 3.3 V. 5 V destroys this module.** (The old PA+LNA module with the base adapter took 5 V; this plain module does not.)
- **IRQ** is not used. Leave it unconnected.

---

## BASE STATION: NodeMCU (no 5 V needed)

Place the NodeMCU across the breadboard's centre gap. Each NodeMCU pin sits in a breadboard row, and the free holes in that row are connected to the pin.

| nRF24 #1 pin | NodeMCU pin | GPIO |
|---|---|---|
| **VCC** | **3V** | 3.3 V |
| **GND** | **G** | GND |
| CE | **D4** | GPIO2 |
| CSN | **D8** | GPIO15 |
| SCK | **D5** | GPIO14 |
| MISO | **D6** | GPIO12 |
| MOSI | **D7** | GPIO13 |
| IRQ | not connected | – |

**Capacitor:** the NodeMCU's **3V and G pins sit next to each other** (between D4 and D5). Push the **104 ceramic** straight into those two rows, one leg in each. It has no polarity.

```
 NodeMCU pin side:  D0 D1 D2 D3 D4 3V  G  D5 D6 D7 D8 RX TX G 3V
                                │  │  │  │  │  │  │
          nRF CE ───────────────┘  │  │  │  │  │  └── nRF CSN
          nRF VCC ─────────────────┤  │  │  │  └───── nRF MOSI
                               [104]──┤  │  └──────── nRF MISO
          nRF GND ────────────────────┘  └─────────── nRF SCK
```
D1 and D2 stay free for an OLED later.

---

## SCANNING STATION: ESP32 DevKit (30-pin "DevKit V1" labels)

Place the ESP32 across the centre gap. With the **USB at the bottom**, the **left pin row** has `VIN GND D13 D12 D14 D27 D26 D25 …` and the **right pin row** has `3V3 GND D15 D2 D4 RX2 TX2 D5 D18 D19 D21 … D23`. Check the printed labels on your board: a 38-pin board has the same names in a different order.

**Layout: sensors on the left side, radio on the right side.**

### Power rails
| From | To | Purpose |
|---|---|---|
| ESP32 **VIN** | **+ rail** (red) | **5 V** for the servo and HC-SR04 |
| ESP32 **GND** (left side) | **− rail** (blue) | common ground |
| ESP32 **3V3** | an **empty row**, call it the **"3.3 V row"** (pick one away from everything) | 3.3 V for the nRF24 and the buzzer |
| ESP32 **GND** (right side) | **− rail** | second ground connection |

⚠️ Keep the **+ rail (5 V)** and the **3.3 V row** apart. **The nRF24 must never touch the + rail.**

### Left side: servo, ultrasonic sensor, buzzer
| Part | Pin | Connect to |
|---|---|---|
| **Servo SG90** | brown | − rail |
| | red | **+ rail** (5 V) |
| | orange | **D13** |
| **HC-SR04** | VCC | **+ rail** (5 V) |
| | GND | − rail |
| | TRIG | **D26** |
| | ECHO | **1 kΩ → D27**, plus **2 kΩ from D27's row to the − rail** |
| **Buzzer module** | VCC | **3.3 V row** |
| | I/O | **D25** |
| | GND | − rail |

ECHO divider, same as before:
```
 HC-SR04 ECHO ──► row A ──[1 kΩ]── row B ──jumper──► D27
                                    row B ──[2 kΩ]──► − rail
```

### Right side: nRF24 #2
| nRF24 #2 pin | ESP32 pin |
|---|---|
| **VCC** | **3.3 V row** |
| **GND** | − rail |
| CE | **D4** |
| CSN | **D5** |
| SCK | **D18** |
| MOSI | **D23** |
| MISO | **D19** |
| IRQ | not connected |

**Capacitor:** the **10 µF 50 V** goes from the **3.3 V row** (long leg, +) to the **− rail** (stripe side), as close to where the nRF24's VCC and GND wires land as possible. The servo makes this station electrically noisy, so the bigger capacitor goes here.

```
 ESP32 (USB at bottom)
 LEFT                     RIGHT
 D25 ── buzzer I/O        D23 ── nRF MOSI
 D26 ── HC-SR04 TRIG      D19 ── nRF MISO
 D27 ── 1k/2k ── ECHO     D18 ── nRF SCK
 D13 ── servo orange      D5  ── nRF CSN
 GND ── − rail            D4  ── nRF CE
 VIN ── + rail (5 V)      GND ── − rail
                          3V3 ── 3.3 V row ── nRF VCC, buzzer VCC, 10µF(+)
```

---

## Checklist before plugging in
- [ ] **Both nRF24 VCC wires go to 3.3 V** (NodeMCU **3V**, ESP32 **3.3 V row**). Neither goes to VIN or the + rail.
- [ ] The **10 µF** long leg is on 3.3 V and the stripe on GND.
- [ ] **No row holds both a 5 V/3.3 V wire and a GND wire** (except across a capacitor's two legs).
- [ ] The 2 kΩ goes to GND, and ECHO doesn't touch D27 directly.
- [ ] The antennas of both nRF24 modules are clear of wires and metal.

## Power
- **Base:** laptop USB is fine (no 5 V parts).
- **Scanner:** the servo draws current spikes. Laptop USB works, but a **5 V / 2 A phone charger or power bank** is better. If the scanner's serial log shows `Brownout detector was triggered`, the supply is too weak.

## What you should see
| Where | Healthy |
|---|---|
| Scanner serial (115200) | `[NRF ] ready: nRF24L01+`, then `[LINK] base station CONNECTED` and `[SONR] ... raw pulse 3000–47000 us` |
| Base serial (74880) | `[NRF ] ready`, then `[LINK] UP  5–10 pkt/s  loss 0–5%` |
| http://192.168.4.1 | status **SCANNING** and **nRF24 link: 5–10 pkt/s**, with blips appearing as the sweep passes objects |

## Troubleshooting
| Symptom | Likely cause |
|---|---|
| `module NOT found` | VCC/GND swapped or not on 3.3 V; MISO and MOSI swapped; loose female jumper |
| Both radios found, but the link never comes up | One module has CE wired wrong; or the modules are too close (<10 cm), so move them 1 m apart |
| Link up but high loss, or `module reset` messages | Servo noise on the supply: check the 10 µF capacitor and use a phone charger for the scanner |
| `raw pulse 0 us` | The HC-SR04 has no 5 V/GND, or TRIG/ECHO is miswired |

Create an 8-slide presentation titled **"BYON: Build Your Own Network — a Wi-Fi Radar on One NodeMCU"** for a Computer Networks (5th semester) project review. Keep every slide simple: one idea per slide, at most 5 short bullets, large visuals, and speaker notes under each slide.

**Visual theme:** "radar control room". Near-black green background (#020B06), neon radar-green accents (#4ADE80), orange (#FB923C) for alerts and moving targets, white text. Monospace font for headings (Consolas / JetBrains Mono) and a clean sans-serif for body text. Use thin glowing lines, a faint circular grid in the background, and a small radar-sweep icon in the corner of every slide.

**Transitions and animations (apply consistently):**
- Use the **Morph** transition between all slides, so the radar icon and title bar glide into place. Fall back to a smooth Fade (0.6 s) if Morph isn't available.
- Bullets appear one by one ("Fade + Float In", 0.3 s apart, starting after the previous one).
- Diagrams build step by step, in the order described for each slide.
- Never use spinning, bouncing or flashy effects. Everything should feel smooth and technical.

---

### Slide 1 — Title: "BYON — Wi-Fi Radar Network"
- Big title, subtitle: "A self-contained wireless network built on one ESP8266 NodeMCU, no router, no internet."
- Visual: a semicircular radar screen with a sweep line and two glowing blips.
- **Animation:** the radar sweep line rotates continuously (a Spin on the sweep line, 3 s, repeat until end of slide). The title types in with a "Wipe from left".
- Footer: team names, course "Computer Networks", semester 5.
- Notes: "We built our own network from scratch: the NodeMCU is the access point, DHCP server, web server and sensor node all at once."

### Slide 2 — "What Does 'Build Your Own Network' Mean Here?"
- The NodeMCU creates its own Wi-Fi network: **My_Custom_Network** (WPA2-PSK, channel 1, 2.412 GHz).
- It hands out IP addresses itself (**DHCP**, 192.168.4.0/24) and acts as the gateway at **192.168.4.1**.
- Phones and laptops join it directly, with no router, no internet and no cloud.
- Any connected device opens **http://192.168.4.1** to watch and control the radar live.
- Visual: an icon row reading "Router ✗ Internet ✗ Cloud ✗ → NodeMCU ✓".
- **Animation:** each "✗" icon fades out one by one, then the NodeMCU icon zooms in with a soft glow.

### Slide 3 — "Network Topology: Star (Infrastructure BSS)"
- Diagram: **NodeMCU access point in the centre** (192.168.4.1), with spokes to a laptop (192.168.4.2), a phone (192.168.4.3) and "+ up to 8 clients".
- Below it, a small "IP plan" table: Network 192.168.4.0/24 · Gateway/DHCP 192.168.4.1 · Clients .2 onwards · SSID My_Custom_Network · Security WPA2-PSK (CCMP) · Channel 1 · TX power 20.5 dBm.
- **Animation:** the centre node appears first, then each spoke "Wipes" outward and its client icon fades in. Small dots (packets) travel along the spokes with a Motion Path animation, looping.
- Notes: "It's a star topology: every client talks only to the access point. The access point also counts connected clients live."

### Slide 4 — "Layered Architecture (OSI Mapping)"
- A vertical stack of 5 layers, each with what our project uses:
  - **Application (L7):** HTTP web server on port 80 + JSON REST API (/api/radar, /api/lock, /api/unlock, /api/config)
  - **Transport (L4):** TCP
  - **Network (L3):** IPv4, DHCP, ARP
  - **Data Link (L2):** IEEE 802.11 MAC, WPA2 encryption
  - **Physical (L1):** 2.4 GHz Wi-Fi radio (802.11 b/g/n)
- To the right, a data-flow strip: **HC-SR04 sensor → NodeMCU processing → Wi-Fi → browser radar screen** (refreshes every 200 ms).
- **Animation:** the layers "Fly In" from the bottom, one at a time (L1 first, L7 last). Then the data-flow strip draws left to right with a Wipe.

### Slide 5 — "Hardware & Wiring"
- A clean wiring table:

| Component | Pin | NodeMCU |
|---|---|---|
| SG90 servo | signal / + / − | D1 / VIN (5 V) / GND |
| HC-SR04 ultrasonic | VCC / TRIG / GND | VIN (5 V) / D3 / GND |
| HC-SR04 ECHO | via voltage divider | 1 kΩ → D2, 2 kΩ from D2 → GND |
| Active buzzer module | VCC / I/O / GND | 3V3 / D0 / GND |
| Power | USB 5 V | NodeMCU micro-USB |

- Callout box: "Why the 1 kΩ / 2 kΩ divider? ECHO outputs 5 V, but the ESP8266 pins accept only 3.3 V: 5 V × 2/3 ≈ 3.3 V."
- Visual: a simple breadboard illustration with coloured wires (red = 5 V, black = GND, yellow = signals).
- **Animation:** each wire draws itself in turn (Wipe along the wire), with its table row highlighting at the same moment.

### Slide 6 — "How the Radar Works"
- **Sweep:** the servo turns the sensor from 10° to 170°, measuring every 6°.
- **Measure:** 3 ultrasonic pings per position, and 2 of 3 must agree (median filter). Distance is corrected for air temperature. Range is 50 cm to 4 m.
- **Clean signal:** the servo is switched off during each ping, so motor noise can't disturb the sensor.
- **Detect people:** the radar learns the empty room, then flags anything new or moved by more than 25 cm as **MOVING** (orange).
- **Lock target:** tap a blip on the phone; the radar tracks it within ±14°, and the buzzer beeps faster as it gets closer.
- Visual: a screenshot-style radar screen with green static blips, one orange "moving" blip and a red crosshair.
- **Animation:** the bullets appear in sync with the radar visual. The sweep line rotates, the green blips pop in, the orange blip pulses (Pulse emphasis, repeat), and the crosshair zooms onto it last.

### Slide 7 — "Testing & Results"
- Two columns:
  - **Network tests (passed):** joined with WPA2 ✓ · DHCP lease 192.168.4.x ✓ · ping 192.168.4.1 with 0% loss ✓ · HTTP 200 for the page and 404 for unknown paths ✓ · client count updates instantly on connect and disconnect ✓
  - **Radar tests:** echo rate up to 98% on objects in view · objects detected from 0.5 m to 1.6 m in our room (sensor rated to 4 m) · movement detection flags new objects within one sweep (~7 s) · lock and buzzer tracking working
- A "Challenges solved" mini-box: 5 V → 3.3 V level shifting · servo electrical noise blocking the sensor (fixed by switching the servo off while pinging) · power-supply stability.
- **Animation:** the ✓ ticks appear one by one with a small Grow/Shrink pop. The results numbers count up (or simply fade in in order).

### Slide 8 — "Future Scope & Conclusion"
- **Multi-node network:** several radar nodes linked to one dashboard (ESP-NOW or Wi-Fi mesh), moving from a star to a mesh topology.
- **Long-range link:** nRF24L01+ radios carrying data from a remote radar station to a base station (hundreds of metres).
- **On-device display:** a 1.3″ OLED showing the live radar scope on the hardware itself.
- **Better human sensing:** add an RCWL-0516 microwave motion sensor (up to ~7 m) alongside the ultrasonic sensor.
- **Smart alerts:** captive portal (auto-open dashboard), MQTT, phone notifications, wireless (OTA) firmware updates.
- One-line conclusion: "One ₹300 board became a complete network: access point, DHCP, web server and live sensing, all built by us."
- Ending: a large "Thank you — Questions?" with the radar icon sweeping.
- **Animation:** the future-scope items appear as nodes that connect to each other (lines Wipe between them), showing the network growing into a mesh. Then the thank-you text fades in while the radar keeps sweeping.

---
Also produce brief speaker notes (2–3 sentences) for every slide, in simple language a 5th-semester student can present confidently in about 1 minute per slide.

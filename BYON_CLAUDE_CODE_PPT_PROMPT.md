Build an 8-slide PowerPoint deck **BYON_Radar_Presentation.pptx** in the current folder (`c:\ABHISHEK DOC\5TH SEM\CN\BYON`) for my Computer Networks (5th semester) project review. Write the generator as a reusable Python script **build_ppt.py** in the same folder, so I can edit content and rebuild.

## Technical requirements
- Use **python-pptx** (`pip install python-pptx`). 16:9 slides (13.333 × 7.5 in).
- **Draw every diagram with native PowerPoint shapes** (ovals, arcs, rectangles, connectors, text boxes), not images, so they stay editable and can be animated. The only exception: you may skip photos entirely.
- **Transitions:** python-pptx has no API for these, so insert the XML into each slide's `<p:sld>`. It goes **after `<p:clrMapOvr>` and before `<p:timing>`**. Use **Morph** with a Fade fallback:
  ```xml
  <mc:AlternateContent xmlns:mc="http://schemas.openxmlformats.org/markup-compatibility/2006">
    <mc:Choice xmlns:p159="http://schemas.microsoft.com/office/powerpoint/2015/09/main" Requires="p159">
      <p:transition xmlns:p14="http://schemas.microsoft.com/office/powerpoint/2010/main" spd="slow" p14:dur="1000"><p159:morph option="byObject"/></p:transition>
    </mc:Choice>
    <mc:Fallback><p:transition spd="slow"><p:fade/></p:transition></mc:Fallback>
  </mc:AlternateContent>
  ```
- **Make Morph work across slides:** give the shapes that repeat on every slide **the same name, prefixed with `!!`** (e.g. `!!RadarIcon`, `!!TitleBar`, `!!Grid`), with the same shape type. Move or resize them slightly between slides so Morph glides them.
- **Entrance and emphasis animations:** write a helper `add_animations(slide, steps)` that generates a valid `<p:timing>` block (`p:tnLst > p:par > p:cTn nodeType="tmRoot"` with a `mainSeq`). Each step targets a shape by its `shape_id`. Support:
  - **Fade in** (`presetClass="entr" presetID="10"`, `animEffect transition="in" filter="fade"`, 300–500 ms), triggered "after previous" with a 200–300 ms delay, so bullets and diagram parts build in order.
  - **Wipe in** (`presetID="22"`, filter `wipe(left)`) for lines and wires.
  - **Spin** emphasis (`presetClass="emph" presetID="8"`, `animRot by="21600000"`, `repeatCount="indefinite"`) for the radar sweep line.
  - **Pulse** emphasis (scale 100→115→100 %, repeating) for the orange "moving" blip.
  - **Motion path** (`presetClass="path"`, `animMotion path="M 0 0 L 0.25 0 E"`) for small "packet" dots travelling along network links, looping.
  - Keep IDs unique per slide. Each animated `spTgt` must reference an existing shape id.
- **Speaker notes:** 2–3 simple sentences per slide (about 1 minute of speaking), in `slide.notes_slide.notes_text_frame`.
- **Validate:**
  1. Reopen the saved file with python-pptx.
  2. If LibreOffice is installed, run `soffice --headless --convert-to pdf BYON_Radar_Presentation.pptx`, render the pages to PNG, look at every slide, and fix text overflow, overlaps or anything off-slide.
  3. If PowerPoint is available, warn me if the file needs "repair". If the animation XML causes that, keep the transitions and simplify the animations to fades only, rather than shipping a broken file.

## Visual theme: "radar control room"
- Background **#020B06** (near-black green) with a faint circular radar grid (thin #14532D arcs) on every slide.
- Accents **#4ADE80** (radar green), alerts **#FB923C** (orange), locked target **#EF4444** (red), text white / #BBF7D0.
- Headings in **Consolas** (monospace), body in **Segoe UI**. Titles 36–40 pt, body 18–22 pt, **at most 5 bullets per slide**, generous spacing.
- A small radar icon `!!RadarIcon` (a semicircle + sweep line) in the top-right corner of every slide; on slide 1 it's large and central, then Morph shrinks it into the corner.

## Slide content (use these exact facts; they're from the real build and tests)

**1. Title — "BYON: Wi-Fi Radar Network"**
Subtitle: "A self-contained wireless network built on one ESP8266 NodeMCU, no router, no internet." Large radar (semicircle, range rings, two green blips) with a **spinning sweep line**. Footer placeholder: "Team: ____ · Computer Networks · Semester 5".

**2. "What does 'Build Your Own Network' mean here?"**
- The NodeMCU creates its own Wi-Fi network **My_Custom_Network** (WPA2-PSK, channel 1, 2.412 GHz).
- It runs its own **DHCP server** (192.168.4.0/24) and is the gateway at **192.168.4.1**.
- Phones and laptops join directly, with no router, internet or cloud.
- Any connected device opens **http://192.168.4.1** to watch and control the radar live.
Visual: the icons "Router ✗ · Internet ✗ · Cloud ✗" fade in, then a glowing NodeMCU box.

**3. "Network Topology: Star (Infrastructure BSS)"**
- Star diagram: central **NodeMCU AP 192.168.4.1** linked to Laptop 192.168.4.2, Phone 192.168.4.3, and "+ up to 8 clients". Build order: centre, then each link wipes out, then the client fades in. Small dots move along the links (motion path, looping).
- An IP-plan table: Network 192.168.4.0/24 · Gateway/DHCP 192.168.4.1 · Clients .2 onwards · Security WPA2-PSK (CCMP) · Channel 1 · TX power 20.5 dBm.

**4. "Layered Architecture (OSI Mapping)"**
- A stack of 5 boxes, building from the bottom up:
  - L1 Physical: 2.4 GHz 802.11 b/g/n radio
  - L2 Data Link: 802.11 MAC + WPA2
  - L3 Network: IPv4 · DHCP · ARP
  - L4 Transport: TCP
  - L7 Application: HTTP server on port 80 + JSON REST API (`/api/radar`, `/api/lock`, `/api/unlock`, `/api/config`)
- Beside it, a flow arrow that wipes in: **HC-SR04 → NodeMCU processing → Wi-Fi → browser radar (refreshes every 200 ms)**.

**5. "Hardware & Wiring"**
- A table:

| Component | Pin | NodeMCU |
|---|---|---|
| SG90 servo | signal / + / − | D1 / VIN (5 V) / GND |
| HC-SR04 | VCC / TRIG / GND | VIN / D3 / GND |
| HC-SR04 ECHO | voltage divider | 1 kΩ → D2, 2 kΩ D2 → GND |
| Buzzer module | VCC / I/O / GND | 3V3 / D0 / GND |
| Power | USB 5 V | micro-USB |

- A simple drawn breadboard: NodeMCU box, servo, sensor, buzzer, with coloured connector lines (red = 5 V, black = GND, yellow = signal). Each wire **wipes in** one after another.
- Callout: "ECHO is 5 V but ESP8266 pins are 3.3 V → divider: 5 V × 2/3 ≈ 3.3 V."

**6. "How the Radar Works"**
- Sweep 10°–170°, measuring every 6°.
- 3 pings per position, 2 of 3 must agree (median filter); temperature-corrected; range 50 cm – 4 m.
- The servo is switched off during each ping, so motor noise can't disturb the sensor.
- It learns the empty room, then flags new or moved objects (>25 cm change) as **MOVING** (orange).
- Tap a blip to **lock**: tracked within ±14°, and the buzzer beeps faster as it gets closer.
Visual: a radar with a spinning sweep, green blips, one **pulsing orange** blip and a red crosshair that fades in last.

**7. "Testing & Results"**
- Left, "Network tests (passed)": WPA2 join ✓ · DHCP lease 192.168.4.x ✓ · ping 192.168.4.1 with 0% loss ✓ · HTTP 200 for the page and 404 for unknown paths ✓ · live client count ✓
- Right, "Radar": echo rate up to 98% on objects in view · objects detected from 0.5 m to 1.6 m in our room (sensor rated to 4 m) · movement flagged within one sweep (~7 s) · lock + buzzer tracking working
- Bottom box, "Challenges solved": 5 V→3.3 V level shifting · servo noise blocking the sensor (fixed by switching the servo off while pinging) · power stability.
- The ticks fade in one by one.

**8. "Future Scope & Conclusion"**
- Multi-node radar network (ESP-NOW / mesh): from star topology to mesh.
- Long-range nRF24L01+ link from a remote radar station to a base station.
- 1.3″ OLED showing the live radar on the device.
- RCWL-0516 microwave sensor for human detection up to ~7 m.
- Captive portal, MQTT alerts, wireless (OTA) firmware updates.
Visual: these 5 items as nodes that connect with lines wiping in one by one (the network "growing" into a mesh). Conclusion line: "One small board became a complete network: access point, DHCP, web server and live sensing." Finish with "Thank you — Questions?" while the radar keeps sweeping.

## When done
Tell me the file path, list any animations you had to simplify, and show me the rendered slide previews if you produced them.

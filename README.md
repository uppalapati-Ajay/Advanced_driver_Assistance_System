<div align="center">

<img src="docs/banner.svg" alt="ADAS-SIM-ESP32: a simulated car warns, brakes and stops behind a truck" width="100%">

<br>

![ESP32](https://img.shields.io/badge/ESP32-ECU-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![C++](https://img.shields.io/badge/C%2FC%2B%2B-firmware-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![MQTT](https://img.shields.io/badge/MQTT-50%20ms%20loop-660066?style=for-the-badge&logo=mqtt&logoColor=white)
![JavaScript](https://img.shields.io/badge/JavaScript-dashboard-F7DF1E?style=for-the-badge&logo=javascript&logoColor=black)
![Wokwi](https://img.shields.io/badge/Wokwi-simulated%20hardware-1FC8FF?style=for-the-badge)
![Tests](https://img.shields.io/badge/tests-26%20passing-2EE59D?style=for-the-badge)
![License](https://img.shields.io/badge/license-MIT-A66BFF?style=for-the-badge)

### A car that brakes before the driver reacts, with no car and no hardware.

**An ESP32 is the brain. A browser is the road. MQTT is the nervous system.**

<img src="docs/divider.svg" alt="" width="100%">

<img src="docs/demo.gif" alt="Demo: warning, full braking behind a slow truck, highway traffic with adaptive cruise, then snow" width="92%">

<sub>Emergency braking behind a slow truck → highway traffic with adaptive cruise → snow. Recorded from the dashboard in this repo.</sub>

<img src="docs/typing.svg" alt="No car. No hardware. Warns first. Brakes partially. Then brakes at full force. Holds safely." width="92%">

</div>

<img src="docs/divider.svg" alt="" width="100%">

## 📑 Contents

[What is this?](#-what-is-this) · [Key numbers](#-key-numbers) · [How it works](#-how-it-works) · [The ECU brain](#-the-ecu-brain) · [Features](#-features) · [Gallery](#-gallery) · [Quick start](#-quick-start) · [Hardware and wiring](#-hardware-and-wiring) · [Keyboard shortcuts](#-keyboard-shortcuts) · [Tests and results](#-tests-and-results) · [Project structure](#-project-structure) · [Limitations](#-honest-limitations) · [Roadmap](#-roadmap) · [FAQ](#-faq) · [Author](#-author)

<img src="docs/t_diag.svg" alt="" width="100%">

## 🚗 What is this?

**ADAS** (Advanced Driver Assistance System) is the software in a modern car that watches the road and helps the driver: it warns about a crash, brakes by itself, holds the speed and the gap to the car ahead, keeps the car in its lane and watches the blind spot.

This project builds the **decision-making part of that system** and tests it **without a car**:

- The **car, the road, the traffic and the radar** are simulated in a browser dashboard (`web/dashboard.html`).
- The **ECU** (the small computer that decides) is a real **ESP32 program** running in the [Wokwi](https://wokwi.com) simulator.
- They talk over **MQTT**: the browser sends radar readings, the ESP32 answers with a brake command. The car reacts, so the loop is closed.

This style of testing is called **software-in-the-loop (SIL)**. It is how teams check safety logic early, before any hardware exists.

> **Why it is interesting:** the exact same decision logic (`ecu/adas_logic.h`) runs on the ESP32 **and** inside the browser. A test suite replays thousands of recorded steps through both and checks that they agree.

<img src="docs/t_slats.svg" alt="" width="100%">

## 🔢 Key numbers

<img src="docs/stats.svg" alt="26 tests pass, 6,228 steps replayed, 0 mismatches, 7 of 7 scenarios avoid the crash, 50 ms radar frame period" width="100%">

**Built with**

<img src="docs/stack.svg" alt="Tech stack: ESP32, C and C++, MQTT, JavaScript, Wokwi, HiveMQ, EMQX, SSD1306 OLED, PubSubClient, HTML5 Canvas, Web Audio API" width="100%">

<img src="docs/t_dots.svg" alt="" width="100%">

## ⚙️ How it works

<img src="docs/dataflow.svg" alt="Data flow between the browser, the MQTT broker and the ESP32" width="100%">

Each frame:

```mermaid
sequenceDiagram
    autonumber
    participant B as Browser (road + car + radar)
    participant Q as MQTT broker
    participant E as ESP32 ECU (Wokwi)
    loop every 50 ms
        B->>B: move the car and traffic, measure the gap with the radar model
        B->>Q: publish adas/ID/sensor {d, vr, ve, ok, ...}
        Q->>E: radar frame
        E->>E: filter, time-to-collision, stopping distance, state machine
        E-->>Q: publish adas/ID/cmd {mode, brake, ttc, ...}
        Q-->>B: brake command
        B->>B: apply the braking the ECU asked for
    end
```

The browser **waits for the ESP32's answer before it computes the next frame** (lock-step). A run is therefore repeatable whatever the network delay, and the same scenario gives the same result every time.

<details>
<summary><b>📨 The two MQTT messages (click to open)</b></summary>

<br>

**`adas/<SIM_ID>/sensor`** - browser → ESP32 (one JSON message every 50 ms)

```json
{"n":12,"rst":0,"dt":0.05,"en":1,"ok":1,"tgt":1,"d":23.41,"vr":8.20,"ve":13.90}
```

| Field | Meaning |
|---|---|
| `n` | frame number (the reply carries the same number) |
| `rst` | 1 = reset the ECU state (new run) |
| `dt` | time step in seconds (0.05) |
| `en` | AEB enabled (1) or off (0) |
| `ok` | radar healthy (1) or in fault (0) |
| `tgt` | a target is in my lane (1) or not (0) |
| `d` | distance to the target in metres (with radar noise) |
| `vr` | closing speed in m/s (positive = getting closer) |
| `ve` | my own speed in m/s |

**`adas/<SIM_ID>/cmd`** - ESP32 → browser

```json
{"n":12,"m":4,"b":8.0,"ttc":1.8,"d":23.3,"vr":8.1,"f":1,"en":1}
```

| Field | Meaning |
|---|---|
| `n` | frame number being answered |
| `m` | ECU mode: 0 OFF · 1 READY · 2 WARNING · 3 BRAKE PART · 4 BRAKE FULL · 5 HOLD · 6 FAULT |
| `b` | braking requested, in m/s² |
| `ttc` | time to collision in seconds (-1 when there is no threat) |
| `d`, `vr` | the filtered range and closing speed the ECU is using |
| `f` | forward-collision warning flag |
| `en` | AEB enabled |

The default broker is the free public **HiveMQ** one (`broker.hivemq.com`), with **EMQX** as a fallback. Public brokers are open to everyone, so use your own unique `SIM_ID`.

</details>

<img src="docs/t_trace.svg" alt="" width="100%">

## 🧠 The ECU brain

The decision logic is one portable C header, `ecu/adas_logic.h`. It has no Arduino calls, so it runs on the ESP32, on a PC (for the C++ tests) and is mirrored in `web/core.js`.

<img src="docs/pipeline.svg" alt="ECU pipeline: radar frame, filter, time to collision, stopping distance, state machine, brake request" width="100%">

```mermaid
stateDiagram-v2
    [*] --> READY
    READY --> WARNING: time to collision under 2.7 s
    WARNING --> BRAKING: gap at or below stopping distance at 4 m/s²
    BRAKING --> FULL_BRAKING: gap at or below stopping distance at 8 m/s²
    WARNING --> FULL_BRAKING: gap at or below stopping distance at 8 m/s²
    WARNING --> READY: threat gone
    BRAKING --> HOLD: threat resolved
    FULL_BRAKING --> HOLD: threat resolved
    HOLD --> READY: after 2 s
    READY --> RADAR_FAULT: no healthy radar frame for 0.3 s
    WARNING --> RADAR_FAULT: no healthy radar frame for 0.3 s
    RADAR_FAULT --> READY: healthy again for 0.5 s
    READY --> OFF: AEB button or switch
    OFF --> READY: AEB on
```

| Mode | Trigger | What the ECU does |
|---|---|---|
| **READY** | target in lane, no threat | nothing; green LED |
| **WARNING** (FCW) | time-to-collision < 2.7 s | amber LED and beeps |
| **BRAKING** (AEB stage 1) | gap ≤ stopping distance at 4 m/s² | requests 4 m/s² |
| **FULL BRAKING** (AEB stage 2) | gap ≤ stopping distance at 8 m/s² (also when the car ahead may brake at 4 m/s²) | requests 8 m/s² |
| **HOLD** | threat resolved | holds 3 m/s² for 2 s |
| **RADAR FAULT** | no healthy frame for more than 0.3 s | no braking, the driver is told, recovers after 0.5 s of healthy frames |
| **OFF** | AEB button or switch | never brakes |

**The two numbers behind every decision**

Time to collision: $TTC = \dfrac{d}{v_r}$ (gap divided by closing speed).

Stopping distance for a deceleration $a$, with the brake delay $t_{lag} = 0.25\ s$ and a safety margin of $2\ m$:

$$d_{stop} = \frac{v_r^2}{2a} + v_r \cdot t_{lag} + d_{margin}$$

The ECU compares the gap with $d_{stop}$ at 4 m/s² (stage 1) and at 8 m/s² (stage 2).

<details>
<summary><b>🛡️ Design points worth knowing</b></summary>

<br>

- **Filtered radar:** range and closing speed go through an alpha filter (the simulated noise is σ 0.12 m and 0.15 m/s). A jump larger than 4 m restarts the track, which handles a new target or a car cutting in.
- **Latched braking:** once AEB starts it does not release until the threat is gone, so noise cannot make it stutter.
- **Glitch tolerance:** a short radar glitch (under 0.3 s) keeps the previous decision. A longer one goes to FAULT with no braking and a clear message.
- **Low-speed lock-out:** below a minimum speed AEB stays inactive.
- **Safe state:** with the AEB switch off, or on a radar fault, the ECU never brakes by itself.

</details>

<img src="docs/t_diag.svg" alt="" width="100%">

## ✨ Features

<img src="docs/features.svg" alt="Six animated tiles: emergency braking, adaptive cruise, lane keeping, blind-spot monitor, weather, road events" width="100%">

| | Feature | What it does | Runs on |
|---|---|---|---|
| 🛑 | **Forward collision warning + emergency braking** | warns, brakes partly, then brakes fully, based on time-to-collision and stopping distance | **ESP32** (and a browser copy) |
| 🚦 | **Adaptive cruise control** | holds a set speed and keeps a time gap to the car ahead | car model in the browser |
| 🛣️ | **Lane keeping + lane-departure warning** | warns and steers back when the car drifts | car model in the browser |
| 👀 | **Blind-spot monitor + assist** | warns, and blocks a lane change when a car is alongside | car model in the browser |
| 🚚 | **Busy three-lane highway** | cars, SUVs, vans, trucks, buses, motorbikes, taxis and police cars (8 to 32 vehicles) that change lanes, cut in and follow each other | browser |
| 🛣️ | **Oncoming traffic and scenery** | opposite carriageway, median barrier, guardrail, sign gantries, passing plane, shooting stars | browser |
| 🌧️ | **Weather** | clear, rain, fog, storm (lightning and thunder), snow; the road gets slippery | browser |
| 🚑 | **Road events** | broken-down car, roadworks that close your lane, ambulance with siren that you must let through | browser |
| 🎥 | **Three views** | chase camera, cockpit (wheel, wipers, mirror) and top view | browser |
| 📊 | **Live instruments** | ECU state ring, speed dial, radar scope, braking-force gauge, time-to-collision strip, linked charts, event log, run statistics | browser |
| 🔊 | **Sound** | live engine with gear shifts, AEB, crash, chime, blind-spot beep and thunder, made with the Web Audio API (no sound files); key `M` toggles | browser |
| 🎨 | **Themes** | Aurora (default), Sunset, Classic | browser |
| 📱 | **Works on a phone** | responsive layout; reduced-motion setting turns shaking effects off | browser |

> **Honest note:** the ESP32 currently runs the **FCW + AEB** logic. Adaptive cruise, lane keeping and the blind-spot monitor run inside the car model in the browser, and move to the ESP32 in later roadmap steps. Every feature has a card in the dashboard that shows what it does, whether it is working, and where it runs.

<img src="docs/t_slats.svg" alt="" width="100%">

## 🖼️ Gallery

<table>
<tr>
<td width="50%"><img src="docs/shot_emergency_braking.jpg" alt="Full braking behind a slow truck"><br><sub><b>Emergency braking.</b> The ECU goes to FULL BRAKING as the gap closes on a slow truck.</sub></td>
<td width="50%"><img src="docs/shot_highway_acc.jpg" alt="Three-lane highway traffic"><br><sub><b>Highway traffic.</b> Mixed vehicles, oncoming traffic and the assist cards.</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/shot_weather_snow.jpg" alt="Snow on the highway"><br><sub><b>Weather.</b> Snow lengthens braking distance.</sub></td>
<td width="50%"><img src="docs/shot_road_events.jpg" alt="Road event: a car stopped in the lane"><br><sub><b>Road events.</b> A car broken down in the lane, roadworks and an ambulance.</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/shot_architecture.jpg" alt="Architecture: browser, MQTT and ESP32"><br><sub><b>Architecture.</b> Sense → Send → Decide → Brake.</sub></td>
<td width="50%"><img src="docs/shot_same_logic_tests.jpg" alt="Same logic on two chips, with test results"><br><sub><b>Same logic, two chips.</b> The C++ and the JavaScript logic produce identical decisions.</sub></td>
</tr>
</table>

<img src="docs/t_dots.svg" alt="" width="100%">

## 🚀 Quick start

### Option A: browser only (30 seconds)

1. Download or clone this repo.
2. Open **`web/dashboard.html`** in Chrome, Edge or Firefox. There is nothing to install.
3. Pick a scenario. The ECU runs inside the page (same logic as the C++ header). Choose **You drive** to use the pedals.

### Option B: with the ESP32 in Wokwi

1. On [wokwi.com](https://wokwi.com) make a new **ESP32** project.
2. Copy in `wokwi/sketch.ino`, `wokwi/adas_logic.h` (as a new tab), `wokwi/diagram.json` and `wokwi/libraries.txt`.
3. In the sketch set `SIM_ID` to your own unique string, then press ▶.
4. In the dashboard choose **ESP32 in Wokwi**, type the **same ID**, and press **Start**.
5. Keep Wokwi in its own window. Browsers slow down hidden tabs, which would slow the loop.

The chip at the top right of the dashboard shows the link state and the round-trip time of each frame.

<details>
<summary><b>🧪 Run the tests on your PC</b></summary>

<br>

```bash
./run_tests.sh        # needs node and g++
```

It runs, in order: the ECU and closed-loop scenarios in JavaScript, the C++ replay of the same runs, a check that the Wokwi copy of the header is identical, a PC build of `sketch.ino`, and the traffic / cruise / lane-keeping checks.

Rebuild the single-file dashboard after editing the sources:

```bash
python3 build.py
```

</details>

<img src="docs/t_trace.svg" alt="" width="100%">

## 🔌 Hardware and wiring

Everything is simulated in Wokwi, but the circuit is a real, buildable one.

| Part | ESP32 pin | Role |
|---|---|---|
| Green LED + 220 Ω | D26 | READY |
| Amber LED + 220 Ω | D27 | WARNING |
| Red LED + 220 Ω | D14 | BRAKING |
| Buzzer | D13 | warning beeps |
| Push button | D4 | AEB on / off (input with pull-up) |
| OLED SSD1306 128×64 (I²C 0x3C) | D21 (SDA), D22 (SCL) | ECU mode, gap, time to collision, speed |

<img src="docs/t_diag.svg" alt="" width="100%">

## ⌨️ Keyboard shortcuts

| Key | Action | Key | Action |
|---|---|---|---|
| `Space` | start the run | `P` | pause |
| `R` | reset | `M` | sound on / off |
| `↑` / `↓` | accelerate / brake | `←` / `→` | change lane |
| `A` | AEB on / off | `W` | wet road |
| `N` | radar noise | `F` | inject a radar fault |
| `C` | adaptive cruise on / off | `[` `]` | cruise speed −5 / +5 |
| `T` | cruise time gap | `L` | lane keeping |
| `D` (hold) | drift out of the lane | `B` | blind-spot assist |
| `X` | cycle weather | `V` | cycle view (chase, cockpit, top) |
| `1` `2` `3` | road event: broken-down car, roadworks, ambulance (traffic scenario) | | |

<img src="docs/t_slats.svg" alt="" width="100%">

## ✅ Tests and results

Run `./run_tests.sh`. Results from the latest run:

<img src="docs/braking.svg" alt="Chart from a real test run: with AEB the car slows and keeps a 13 m gap to the truck; without AEB it hits the truck at 40 km/h" width="100%">

<sub>This chart is drawn from the data of the "slow truck" scenario, run with and without AEB (same radar-noise seed).</sub>

**Closed-loop scenarios** (dry road, AEB on, radar noise on, 5 random seeds each)

| Scenario | AEB on | Closest gap | Warning at | Brake at | Peak braking | AEB off |
|---|---|---|---|---|---|---|
| City: stopped car | ✅ avoided | 3.65 m | 1.60 s | 2.24 s | 4 m/s² | 💥 hits at 50 km/h |
| Highway queue | ✅ avoided | 4.85 m | 2.20 s | 2.20 s | 4 m/s² | 💥 hits at 90 km/h |
| Slow truck | ✅ avoided | 12.78 m | 5.42 s | 6.18 s | 8 m/s² | 💥 hits at 40 km/h |
| Lead car hard brake | ✅ avoided | 1.28 m | 2.14 s | 2.48 s | 8 m/s² | 💥 hits at 58 km/h |
| Cut-in | ✅ avoided | 7.21 m | 2.02 s | 2.02 s | 8 m/s² | 💥 hits at 30 km/h |
| Pedestrian crossing | ✅ avoided | 3.38 m | 2.36 s | 2.36 s | 8 m/s² | 💥 hits at 30 km/h |
| Radar dropout | ✅ avoided | 3.65 m | 2.74 s | 3.32 s | 4 m/s² | same crash as City |

**Same logic on two chips**

- The C++ header replays **6,228 recorded steps** from the JavaScript ECU in 21 runs with **0 mismatches** (double-precision build).
- The `float` build used on the ESP32 differs in 4 steps, where the HOLD timer expires one step apart. This is expected rounding, and it is listed here on purpose.
- `sketch.ino` itself compiles and runs on a PC through small Arduino stubs (`tests/host/`). `node tests/e2e_wokwi_host.js` drives it from the web page through a mock MQTT broker, and all scenarios pass over about 900 frames.

**ECU unit tests (13)** include: no target → READY; TTC 10 s → READY; TTC 2.4 s → WARNING or higher; 10 m gap at 10 m/s closing → FULL brake; threat resolved → HOLD; HOLD times out → READY; AEB off → never brakes; a 0.2 s radar glitch is not a fault; 0.3 s of radar silence → FAULT; recovery after 0.5 s healthy; AEB inactive below the minimum speed.

**Result: 26 tests passing (13 closed-loop scenarios + 13 ECU unit tests), 0 failing.**

**Traffic checks** run separately and also pass: lane keeping holds the lane against a drift (offset 0.37 m); adaptive cruise follows at 70 km/h with a 36.1 m gap on a 36.1 m target; pressing the brake cancels cruise.

<img src="docs/t_dots.svg" alt="" width="100%">

## 🗂️ Project structure

```text
ADAS-SIM-ESP32/
├── ecu/
│   └── adas_logic.h          portable C/C++ ECU logic (the single source of truth)
├── wokwi/
│   ├── sketch.ino            ESP32 firmware: Wi-Fi, MQTT, LEDs, buzzer, OLED, AEB button
│   ├── adas_logic.h          copy of the ECU header (a test checks it is identical)
│   ├── diagram.json          the circuit
│   └── libraries.txt         PubSubClient, Adafruit GFX, Adafruit SSD1306
├── web/
│   ├── dashboard.html        the whole cockpit in one page (built file)
│   ├── dashboard.template.html
│   ├── core.js               ECU port, vehicle + driver physics, radar model, scenarios
│   └── dashboard.js          cockpit, charts, effects, sound, MQTT link
├── tests/                    scenario + unit tests, C++ replay, PC build of the sketch, e2e
├── docs/                     banner, diagrams, GIF and screenshots used by this README
├── build.py                  rebuilds dashboard.html
└── run_tests.sh              runs every check
```

<img src="docs/t_trace.svg" alt="" width="100%">

## ⚠️ Honest limitations

- The sensors are **simulated**. This is a logic and architecture prototype, **not a validated safety function**.
- **Wet road:** the ECU still assumes 8 m/s² while the simulated car can only do 5.5 m/s². In the "lead car hard brake" scenario this ends in a collision at about 30 km/h (against 58 km/h with AEB off). A friction estimate is the obvious next step.
- One target, a straight road, and an object that is only "in my lane" or not. No tracking of several objects and no camera.
- The thresholds are tuned for these scenarios, not for a real vehicle.
- Adaptive cruise, lane keeping and the blind-spot monitor are not on the ESP32 yet.

<img src="docs/t_diag.svg" alt="" width="100%">

## 🛣️ Roadmap

<img src="docs/roadmap.svg" alt="Roadmap: three steps done, cruise control, lane keeping, blind spot and FreeRTOS next" width="100%">

- [x] Forward collision warning + automatic emergency braking on the ESP32
- [x] Browser dashboard with traffic, weather, road events and three views
- [x] Cross-checked ECU logic (C++ vs JavaScript) with automated tests
- [ ] Adaptive cruise control on the ESP32 (PID gap control)
- [ ] Lane-departure warning + lane keeping on the ESP32
- [ ] Blind-spot monitoring on the ESP32
- [ ] **FreeRTOS** tasks: sense, decide, act, with a watchdog and safe-state design
- [ ] Friction estimate for wet and snowy roads
- [ ] Several tracked objects instead of one target

<img src="docs/t_slats.svg" alt="" width="100%">

## ❓ FAQ

<details>
<summary><b>Do I need an ESP32 board?</b></summary>

No. You can run everything in the browser (Option A), or use the free Wokwi simulator for the ESP32 (Option B).

</details>

<details>
<summary><b>The dashboard says it cannot reach the broker.</b></summary>

Some networks block public MQTT brokers. Switch the broker selector between HiveMQ and EMQX, and check that the dashboard and the sketch use the **same `SIM_ID`**.

</details>

<details>
<summary><b>The loop feels slow in live mode.</b></summary>

Keep the Wokwi tab in its own window. Browsers slow down hidden tabs. The round-trip time is shown in the chip at the top right.

</details>

<details>
<summary><b>Can I use this in a real car?</b></summary>

No. It is a learning and prototyping project with simulated sensors. Real ADAS needs certified hardware, validated sensors and a safety process (such as ISO 26262).

</details>

<details>
<summary><b>Why MQTT?</b></summary>

It lets two separate programs, the browser and the ESP32 simulator, exchange small messages with almost no setup, just like separate units in a car talk over a bus.

</details>

<img src="docs/t_dots.svg" alt="" width="100%">

## 👤 Author

**Ajay Chowdary Uppalapati**: embedded systems projects ([GitHub](https://github.com/uppalapati-Ajay)).

If this project helped you, a ⭐ on the repo is appreciated. Feedback is welcome: **which ADAS feature should come next?** Open an issue and tell me.

**Licence:** MIT. See [`LICENSE`](LICENSE).

<img src="docs/divider.svg" alt="" width="100%">

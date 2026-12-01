# ADAS-SIM-ESP32

**A software-in-the-loop ADAS: an ESP32 ECU brakes a simulated car before the driver reacts.**
No car, no hardware: just an ESP32 (C/C++ in Wokwi), MQTT and a browser dashboard.

![ADAS-SIM dashboard](docs/cover.png)

> Demo video: see the LinkedIn post, or drag your demo video into this README on github.com to embed it here.

## Highlights
- **Emergency braking:** warns first, then brakes partially, then at full force (time-to-collision and stopping distance)
- **Adaptive cruise control**, **lane keeping** and a **blind-spot monitor** on a busy three-lane highway
- Rain, fog, storm and snow that lengthen braking distance, plus a chase view and a cockpit view
- Road events: broken-down car, roadworks, ambulance with siren
- Radar frames go over **MQTT every 50 ms**; the ESP32 decides and sends the brake command back
- **Same ECU logic on the ESP32 and in the browser:** 26 automated tests, 6,228 replayed frames, 0 mismatches

**Stack:** ESP32 · C/C++ · MQTT · JavaScript · Wokwi

**Run the tests:** `./run_tests.sh` (needs `node` and `g++`)

**Roadmap:** FreeRTOS tasks on the ESP32 and more ADAS features.

---


A software-in-the-loop ADAS project. One page, `web/dashboard.html`, is the whole cockpit: you drive a **virtual car** with an accelerator and brake pedal, a **radar model** watches the road, and the dashboard shows everything the ECU sees and does. An **ESP32 running in Wokwi acts as the ECU**: it receives radar frames over MQTT, decides, and sends back the brake command. The car reacts, so the loop is closed.

```
 Browser (web/dashboard.html)                     ESP32 in Wokwi (wokwi/sketch.ino)
 ┌───────────────────────┐   adas/<id>/sensor    ┌──────────────────────────────┐
 │ road + ego car + object│ ───────────────────▶ │ adasStep()  FCW + AEB        │
 │ radar model (noise)    │   {d, vr, ve, ok…}   │ filter → TTC → stopping dist │
 │ vehicle physics        │ ◀─────────────────── │ state machine + watchdog     │
 └───────────────────────┘   adas/<id>/cmd       └──────────────────────────────┘
                              {mode, brake, ttc}      LEDs · buzzer · OLED · AEB button
```

Each frame waits for the ESP32's answer (lock-step), so a run is deterministic whatever the network latency.

## Quick start (2 minutes)
There is one page: `web/dashboard.html`.
1. **Browser only:** open it. The scenarios play on their own with the ECU running in the page (same logic as the C++ header). Choose **You drive** to use the pedals.
2. **With the ESP32 in Wokwi:**
   - Make a new ESP32 project at wokwi.com. Copy in `wokwi/sketch.ino`, `wokwi/adas_logic.h` (new tab), `wokwi/diagram.json` and `wokwi/libraries.txt`. (Or build your own ECU step by step; it only has to speak the two MQTT topics.)
   - Set `SIM_ID` in the sketch to your own unique string and press ▶.
   - In the dashboard click **ESP32 in Wokwi**, type the same ID, press **Start**. Keep Wokwi in its own window: browsers slow down hidden tabs.

The chip at the top right shows the link state and the frame round-trip time.

## The dashboard
- **Drive deck:** Start / Reset, scenario list (7 test scenarios plus *Free drive*), *Distracted* or *You drive*, accelerator slider and brake pedal (keys: up arrow accelerates, down arrow brakes), switches for AEB, wet road and radar noise, and a button that injects a radar fault.
- **Instruments:** ECU state ring, chase-camera road view with target lock and a "stops here" line (or a top view), speed dial, radar scope, braking-force gauge, time-to-collision strip, four linked charts (hover for exact values), a state-change log and run statistics.
- Effects: tyre smoke under hard braking, camera nose-dive, impact flash and sparks, a green shield ring when a collision is avoided. Reduced-motion settings switch the shaking effects off.
- Works on a phone. Pause freezes the data, and "Show the numbers as a table" lists the latest samples.

## What the ECU does
| Mode | Trigger | Action |
|---|---|---|
| READY | target in lane, no threat | nothing |
| WARNING (FCW) | time-to-collision < 2.7 s | amber LED + beeps |
| BRAKING (AEB stage 1) | gap ≤ stopping distance at 4 m/s² | request 4 m/s² |
| FULL BRAKING (AEB stage 2) | gap ≤ stopping distance at 8 m/s² (also if the lead car may brake at 4 m/s²) | request 8 m/s² |
| HOLD | threat resolved | hold 3 m/s² for 2 s |
| RADAR FAULT | no healthy frame for > 0.3 s | no braking, driver informed, recovers after 0.5 s healthy |
| OFF | AEB button / toggle | never brakes |

Design points worth knowing:
- Range and closing speed go through an **alpha filter** (the noise is σ 0.12 m / 0.15 m/s), and a jump larger than 4 m re-initialises the track (new target, cut-in).
- Braking is **latched**: once AEB starts it does not release until the threat is gone, so noise cannot make it stutter.
- The stopping distance includes brake lag (0.25 s) and a 2 m margin.
- A short radar glitch (< 0.3 s) keeps the previous decision; a longer one goes to FAULT.

## Scenarios
City stopped car · Highway queue · Slow truck · Lead car hard brake · Cut-in · Pedestrian crossing · Radar dropout.
Toggles: AEB on/off, wet road, radar noise, injected radar fault. Keys: Space, R, 1-7, A, W, N, F.

## Highway traffic (new)
Pick **Highway traffic - you drive**. Three lanes, about a dozen cars that follow each other, change lanes with a blinker and sometimes cut in front of you.
- **Vehicle mix (new):** cars, SUVs, vans, trucks, buses, motorbikes, taxis and police cars with real sizes and speeds; a Traffic selector sets 8, 14, 22 or 32 vehicles.
- **Scenery (new):** oncoming traffic on the other carriageway, a median barrier, a guardrail with reflectors, overhead sign gantries, a passing aeroplane and shooting stars, and a whoosh when vehicles pass.
- **Weather and views (new):** a Weather selector (clear, rain, fog, storm with lightning and thunder, snow; key X) that also makes the road slippery, and a Cockpit view from the driver's seat with steering wheel, wipers and a rear-view mirror (key V cycles Chase, Cockpit, Top).
- **Road events (new):** in the traffic scenario, buttons or keys 1, 2, 3 trigger a broken-down car (hazard lights and warning triangle), roadworks that close your lane (cones, barrier, arrow board, workers) and an ambulance with a siren that you must let through. Other traffic moves out of the way, the ECU brakes if you do not, and two new feature cards (Emergency vehicle alert, Road hazard warning) show what the car sees.
Your ECU (browser copy or ESP32) still sees only the closest car in your lane, so the ESP32 code and the MQTT messages did not change.
Around the ECU the car has: **ACC** (C, [ ] set speed, T time gap), **lane keeping and lane departure warning** (L, D to drift), **blind-spot monitor and assist** (B), lane change with the arrow keys, indicators, and mirrors in the road view.
The dashboard has a card for every ADAS feature, showing what it does, whether it is working, and where it runs (ESP32 now, or in the car until a later step).

## Test results (`./run_tests.sh`)
- All 7 scenarios avoid collision with AEB on (5 noise seeds each). With AEB off, 6 of 6 threat scenarios collide (the radar-dropout scenario is excluded because it is the same crash as City).
- The C++ header replays 6,228 recorded steps from the JavaScript ECU with **0 mismatches** (double build). The `float` build used on the ESP32 differs in 4 steps, where the HOLD timer expires one step apart.
- `sketch.ino` itself compiles and runs on a PC (Arduino API stubs in `tests/host/`). `node tests/e2e_wokwi_host.js` drives it from the web page through a mock MQTT. All 7 scenarios pass over ~900 frames.

## Honest limitations
- Sensors are **simulated**. This is a logic and architecture prototype, not a validated safety function.
- **Wet road:** the ECU still assumes 8 m/s² while the car can only do 5.5 m/s². In "Lead car hard brake" this ends in a collision at about 30 km/h, against 58 km/h with AEB off. A friction estimate is the obvious next step.
- A single target, straight road, and the object is only "in lane" or not. No tracking of several objects, no camera.
- Thresholds are tuned for these scenarios, not for a real vehicle.

## Roadmap
1. ✅ FCW + AEB (this repo)
2. Adaptive cruise control (PID gap control)
3. Lane departure warning + lane keeping
4. Blind-spot monitoring
5. FreeRTOS tasks (sense / decide / act), watchdog, safe-state design

## Files
```
ecu/adas_logic.h        portable C/C++ ECU logic (the single source of truth)
wokwi/                  sketch.ino, diagram.json, libraries.txt, copy of adas_logic.h
web/dashboard.html      the single page (built from dashboard.template.html + core.js + dashboard.js)
web/core.js             ECU port, vehicle + driver physics, radar model, scenarios
web/dashboard.js        cockpit, charts, effects, MQTT link to the ESP32
tests/                  scenario + unit tests, C++ replay, host build of the sketch, e2e
build.py                rebuilds dashboard.html
```

MIT licence · Ajay Chowdary Uppalapati

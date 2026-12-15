# RoboSim: decisions and rules (read before changing this tool)

PeraBots RoboSim is the team's official robot-simulator GUI: a **standalone** native tool in `robosim/`
(C++23 modules + raylib 6 + xmake, Homebrew LLVM), chosen over the web viewer for realism and speed (decided by the
user, 15 Dec 2026). MuJoCo will be linked in for driving dynamics; firmware-in-the-loop after that.

## Repo
- Standalone public repo github.com/Invera-Data-Lab/robosim; also lives at perabots/robosim (its own git repo there).
- `cad/`, `third_party/`, `tools/circuit/` are COPIES of perabots originals (cad/, common/diag/, stm32h7/app/diag/,
  tools/circuit/): never edit them here; edit the original, `make sync`, commit both.
- No personal paths or data in the source (public repo).

## Build / run
- Use the Makefile (`make help`). xmake must always get `-P .`: a bare `xmake` inside the repo runs the ROOT workspace
  (it rebuilds the ESP32 firmware).
- `make check` must keep matching `make check-js` (same points, RMS, bias within noise). Any physics change goes into
  BOTH `src/engine.cppm` and `cad/sim/sim_engine.js`.
- A hidden raylib window crashes on macOS (GLFW frame = inf). Screenshot mode (`--screenshot`) uses a brief,
  unfocused normal window without high-DPI.
- The window opens BEFORE the robot loads: OBJ / glTF meshes need the GPU context.

## Robot packages
- Robots are data, not code: `robots/<name>/robot.json` + `parts.bin` and/or `parts/*.stl|obj|gltf|glb`
  (schema in README.md). mm, z up, x forward, origin = LiDAR spin axis on the ground.
- Design 5L is generated from the CAD (`make export`); never hand-edit `robots/design5l`.
- A bad package shows an error and keeps the current robot; it must never crash the app.

## UI decisions (keep these)
- **Look**: the studio's dark theme (`src/ui.cppm`): canvas `#15181D`, cards `#14161B` with 1 px `#2A2E38` border,
  text `#F3F4F6`, muted `#8E95A5`, accent cobalt `#2563EB` (checkbox fill, slider fill), SF system font
  (`/System/Library/Fonts/SFNS.ttf`). **Section headers are orange `#FF7A00` in CAPS**; the active button of a
  segmented choice / Pause is orange with dark text.
- **Layout**: 3D view fills the window. **Left panel 330 px** (all controls, scrolls), **right panel 540 px**
  (readouts, scrolls), **status bar** at the bottom of the 3D view (hovered / clicked part name, messages, FPS).
- **Left panel order**: title, Robot picker + "Rescan robots/ folder", Pause / Stop / Reset / Clear, Sim speed;
  WORLD (scene: Maze / Calib / Box / Wall / Corner, wall distance + angle for Wall / Corner, Walls, Floor, Room light,
  Lux, Explore, Drive speed, Odometry drift); LASER LIFT (Auto layer scan, Resolution, Turns per layer, Laser height,
  a coloured note: green = beam sees the 50 mm pieces, amber = walls only); OPTICS + SENSOR (Sensor, Filter, Readout,
  Laser power with a Class 2 warning > 1 mW, Frames, Auto exposure, Jig-calibrated, Window ring in the physics,
  aim + baseline error); HEAD SPIN DRIVE (Motor, Head drive, Angle from, Target rev/s with the max shown, Spin, head
  angle when not spinning); CALIBRATION (Station, Go to / Calibrate all / Save); MODEL CHECK (Check this pose /
  Check all poses, Highlight collisions, result note in green / red, Clear the check); DIAGNOSTICS (node status + tester,
  failing codes in red, one checkbox per injectable fault marked physics / sensor, Clear faults / Watchdog reset / Power cycle,
  status-LED test colour); VIEW (Camera tilt, Exploded view,
  Window + cap, CCD hood, Transparent view + Opacity, Scan points, Return-ray bundle, 200 mm box, Follow robot,
  Iso / Top / Side / Close, "Find the D lens"); the help notes (colours, mouse, keys) at the bottom.
- **Right panel order**: stats grid (3 columns, drive state line in amber), model-check results when a check ran
  (one row per colliding pair: names, points inside, depth, the pose; click = show only that pair + zoom), CCD plot (red = laser on, grey = dark,
  white = difference, dashed threshold, cyan = found, orange = true dot), truth map + the robot's own map side by
  side (Occupancy / Heights / Save map; maze edges green = right, red = wrong), floor sensors (16 bars + true-floor
  strip + line marker; 4 colour swatches with the calibrated name, green if right / red if wrong), OV2640 camera
  (160 x 120 shown at 240 x 180, piece pixels marked, bearings listed), calibration results.
- **Widgets**: slider = label left, value right (muted), track under it; checkbox = label left, box right;
  dropdown = label left, box right (58 % width), list drawn on top of everything, clicks under an open list are
  blocked; every value change that affects the physics rebuilds the engine on release (sliders) or on change.
- **3D**: flat-shaded CAD parts, one key light + hemisphere fill; window ring always see-through (alpha 0.3);
  shells see-through only in Transparent view; scan points as 3 mm cubes coloured by error (green < 2 mm,
  yellow < 10, red worse, magenta flagged); red laser beam + dot, yellow return-ray bundle, magenta explore plan.
- **Mouse / keys**: drag orbit, right / middle / Shift-drag pan, scroll or two-finger zoom (sideways turns),
  click = part name, double-click = zoom to the robot; arrows drive (take over from exploring, stop at walls),
  F follow, R reset view, Space pause, + / - zoom.
- **No dead controls**: every control must change the simulation or the view. A feature that is not working yet is
  not shown as a control.

## Model collision check
- Same meaning as the CAD audit (`make_design5_lidar.py`: `AUDIT_GROUPS`, `AUDIT_OK`): parts carry a `group`, the package
  lists `contactsAllowed`; only pairs of different groups that are not allowed to touch are "irregular".
- Test = surface samples (~1.5 mm) strictly inside the other closed mesh and > 0.3 mm from its surface (touching
  faces do not count), >= 3 samples per pair. "All poses" = laser low/high x camera -max/0/+max x head 0/90/180/270.
- Offenders are drawn red (pulsing), everything else faded to alpha 40, red markers at the deepest sample.
- The GUI check must agree with `python make_design5_lidar.py` (the CAD audit).

## Engine rules
- Same models + ASSUMED constants as `cad/sim/sim_engine.js` (they are documented there). Fast settings used by the
  app: room light once per frame on every 6th pixel, 2 sub-samples, ROI-only readout, 60 us motor step (same accuracy).
- Collision is exact (separating axes per footprint part, with heights); no move may end inside a wall.

## Diagnostics (PBDP virtual nodes, `src/diag_node.cppm`)
- RoboSim is a PBDP target like the robot: main 0x01 (gateway) + head 0x02 behind the slip ring, running the firmware's own
  service (`stm32h7/app/diag/pbdiag_service.hpp`) with the dictionary from `common/diag` (never a copy).
- UDP 127.0.0.1:47020 (`--pbdp-port`, `ROBOSIM_PBDP_PORT`), same text protocol as the SIL simulator: `pbdp <hex>` ->
  `pbdp_rsp <hex>`; `fault <key> 0|1`, `reset <reason>`. Studio: F2 > RoboSim. Test: `make diag-test`.
- Monitors follow the dictionary's `check` text (what the firmware can know, e.g. encoder counts vs PWM, not vs truth).
- Physics faults change the simulation (spin motor torque, belt Fmax, laser power, window haze, lift frozen);
  sensor faults change only what the board reads. Plant constants are ASSUMED and listed at `struct Plant`.
- Service clock = real time (tester timeouts); monitor cadence = 100 ms of sim time.

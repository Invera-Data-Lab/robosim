# PeraBots RoboSim

![RoboSim: KATI Design 5L scanning the maze - live LiDAR points, CCD trace, true vs. the robot's own map, floor sensors, front camera](docs/robosim.png)

Robot simulator GUI for PeraBots robots (KATI Design 5L first). Native C++23 + raylib, macOS (Apple silicon).
Standalone repo: everything it needs is inside (see *Layout*); it is also developed inside the PeraBots project.
It loads a **robot package** (your 3D model + the robot's data) and runs it in a physics simulation: the spinning
triangulation LiDAR (laser, optics, window ring, CCD, ADC, firmware), the floor sensors (16 x QRE1113 line array,
4 x TCS34725 colour), the front camera, mapping, Dijkstra exploring, keyboard driving with exact collisions, and a
calibration floor, a part-collision check of the model (MODEL CHECK: offending parts in red), and the robot's
diagnostic boards (PBDP, the protocol of the robot's firmware) with fault injection for the PeraBots Studio scan tool. MuJoCo (driving dynamics) and firmware-in-the-loop are the next phases.

## Commands (Makefile)
```sh
brew install llvm raylib nlohmann-json xmake node uv    # once
make            # list the commands
make run        # build + open with robots/design5l      (make run ROBOT=<folder>)
make check      # engine cross-check (C++)  -> compare with: make check-js (JS engine, same scenarios)
make export     # re-export robots/design5l from the CAD (cad/chassis_optimized/export_robot_package.py)
make shot       # render and save a screenshot (SHOT=/path.png)
make modelcheck # part-collision check of the robot model over all poses (printed + screenshot)
make diag-test  # diagnostics end-to-end: the virtual main + head boards over UDP, fault injection
make sync       # (inside the PeraBots project) refresh the copies in third_party/ + cad/ from the originals
make robots     # list the robot packages
make clean      # remove build outputs
```
Needs: Homebrew raylib 6, LLVM (`/opt/homebrew/opt/llvm`), xmake, nlohmann-json; node for `check-js`; uv for `export`.

### Windows
```powershell
winget install Microsoft.VisualStudio.2022.BuildTools   # with the "Desktop development with C++" workload (MSVC)
winget install Xmake-io.Xmake OpenJS.NodeJS.LTS         # node only for check-js
xmake f -P . -m release -y          # first run downloads + builds raylib and nlohmann_json (xmake packages)
xmake -P . -y robosim
xmake run -P . robosim --robot robots/design5l
xmake -P . -y engine_check; xmake run -P . engine_check robots/design5l    # = make check
```
The UI falls back to raylib's built-in font when the macOS SF fonts are not there.

## Controls
Mouse: drag = orbit, right / middle / Shift-drag = pan, scroll = zoom, click a part = its name, double-click = zoom
to the robot. Trackpad: two-finger scroll = zoom (sideways = turn). Keys: arrows = drive the robot, F = camera
follows the robot, R = reset view, Space = pause, + / - = zoom. Scroll over a panel to scroll it.

## Robot packages: where your 3D models go
Put each robot in its own folder under `robots/`; the app lists every folder with a `robot.json` (Robot picker,
"Rescan robots/ folder"). Units mm, z up, x = robot forward, origin = the LiDAR spin axis on the ground plane.

```
robots/<name>/
  robot.json        description (below)
  parts.bin         optional: meshes from a CAD exporter (float32 xyz + uint32 triangles)
  parts/*.stl|.obj|.gltf|.glb   optional: ordinary model files, one per part
```

`robot.json` sections (all required except `meshes` and `horns`):

| key | what |
|---|---|
| `name` | shown in the app |
| `meshes` | `{"scale": 1000, "up": "y"}` for files in metres / y-up (default 1, "z") |
| `parts[]` | `name`, `color` "#rrggbb", **either** `file` (path in the package) **or** `vOff/vCount/iOff/iCount` (in parts.bin); optional `offset` [x,y,z] mm, `scale`, `explode` [x,y,z] (mm at 100 %); group flags: `head` (spins with the LiDAR head), `laser` (moves with the laser lift), `camTilt` (tilts with the camera), `shell` (see-through in transparent view), `window` (window ring / cap toggle), `hood` (CCD hood toggle) |
| `horns[]` | optional: servo-horn mesh per laser height (parts.bin ranges) |
| `lidar` | `beamLo`, `beamHi` (laser beam z range, mm), `moduleZ` (head module origin z), `optZ`, `gearRatio`, `maxRevPerS`, `window` {`ri`,`ro`,`z0`,`z1`} |
| `camera` | `pivot` [x,y,z], `lens` [x,y,z], `tiltMaxDeg`, `hfovDeg`, `res` [w,h] |
| `sensors` | `qre[]` {x,y,h}, `tcs[]` {x,y,h} (h = face height above the floor), `shade` |
| `drive` | `axleX`, `wheelY`, `wheelR`, `wheelW`, `casterX` |
| `footprint[]` | collision outline: boxes {cx,cy,hx,hy,z0,z1} and cylinders {cyl:true,cx,cy,r,z0,z1} |
| `contactsAllowed` | optional: group pairs that may touch (model check); each part may carry `group` |
| `optics` | LiDAR geometry in the head frame: `laserO`, `laserDir`, `lensC`, `camAxis`, `camY`, `f`, `focus`, `lensD`, `imgR`, `slitH`, `optZ`, `J` |

Design 5L is generated from the CAD (`make export`); a hand-made robot can list STL/OBJ/glTF parts with `file` and
copy the other sections from `robots/design5l/robot.json` as a starting point.

## Diagnostics (PBDP)
RoboSim answers the robot's diagnostic protocol on UDP 127.0.0.1:47020 (`--pbdp-port N`, `ROBOSIM_PBDP_PORT`) as two
boards: main 0x01 (gateway) and the LiDAR head 0x02. Values come from the simulation; the fault checks follow the
dictionary (`third_party/pbdp/diag/pbdiag.yaml`). Inject faults in the DIAGNOSTICS panel or with `fault <key> 0|1`.
Testers: PeraBots Studio (F2 > RoboSim) or `python3 third_party/pbdp/diag/pbdp.py --sim 47020 identify|dtc|read <did>`.
Protocol: `third_party/pbdp/diag/PROTOCOL.md`.

## Layout
| folder | |
|---|---|
| `src/`, `tests/`, `assets/` | the app, its tests, icon font |
| `robots/` | robot packages (`design5l` is generated: `make export`) |
| `cad/` | the Design 5L CAD scripts (manifold3d) that `make export` runs |
| `third_party/pbdp/` | diagnostics: dictionary, codec, the firmware's service, Python tester |
| `third_party/sim_engine/` | the JS reference engine for `make check-js` |
| `tools/` | `sync_from_perabots.sh`, data the CAD reads |

`cad/`, `third_party/` and `tools/circuit/` are **copies**: the originals live in the PeraBots project (`cad/`,
`common/diag/`, `stm32h7/app/diag/`, `tools/circuit/`). Change them there, then `make sync`.

## Source
| file | |
|---|---|
| `src/main.cpp` | app: controls, panels, camera, calibration run |
| `src/engine.cppm` | physics engine (C++ port of `cad/sim/sim_engine.js`; keep them in step, `make check`) |
| `src/scene.cppm` | worlds + materials + calibration stations |
| `src/robot_pkg.cppm` | robot package loader (parts.bin, STL, OBJ, glTF) |
| `src/collide.cppm` | part-vs-part collision check (surface samples inside the other mesh) |
| `src/render.cppm` | lit flat-shaded drawing, moving groups, exploded view, picking |
| `src/widgets.cppm` | sliders, checkboxes, dropdowns, scroll panels |
| `src/ui.cppm`, `src/phosphor_icons.cppm` | theme + fonts (own copy of the studio's) |
| `tests/engine_check.*` | C++ vs JS engine cross-check |

See `CLAUDE.md` for the UI decisions and the rules for changing this tool.

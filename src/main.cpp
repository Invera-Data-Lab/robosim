// PeraBots robot simulator: robot package + the C++ physics engine (LiDAR, CCD, window ring, floor sensors, exploring,
// calibration) with every control of the web viewer, native. MuJoCo (driving dynamics) and firmware-in-the-loop come next.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <string>
#include <vector>

import perabots.ui;
import perabots.sim.robot;
import perabots.sim.scene;
import perabots.sim.engine;
import perabots.sim.render;
import perabots.sim.widgets;
import perabots.sim.collide;
import perabots.sim.diag;

namespace ui = perabots::ui;
using namespace perabots::sim;

// ------------------------------------------------------------------ camera: z-up orbit, mouse + trackpad + keys
struct Orbit {
    Vector3 target{120, 0, 40}; float yaw = -2.2f, pitch = 0.55f, dist = 620;
    void apply(Camera3D &c) const {
        c.target = target; c.up = {0, 0, 1};
        c.position = {target.x + dist * std::cos(pitch) * std::cos(yaw), target.y + dist * std::cos(pitch) * std::sin(yaw), target.z + dist * std::sin(pitch)};
    }
    void pan(float dx, float dy) {                       // screen-space drag -> move the target in the view plane
        const float s = dist * 0.0016f;
        const Vector3 right{-std::sin(yaw), std::cos(yaw), 0}, upv{-std::cos(yaw) * std::sin(pitch), -std::sin(yaw) * std::sin(pitch), std::cos(pitch)};
        target = Vector3Add(target, Vector3Add(Vector3Scale(right, -dx * s), Vector3Scale(upv, dy * s)));
    }
};

// ------------------------------------------------------------------ all controls
struct Controls {
    int scene = 0; float wallDist = 250, wallAng = 0; int wallMat = 0, floorMat = 11, light = 1; float lux = 500;
    bool explore = false; float driveSpeed = 120; bool odoDrift = false;
    bool autoLayers = true; int res = 1; float turns = 1, laserZ = 59;
    int sensor = 0, filter = 0, readout = 0, frames = 0; float laserPmW = 1; bool ae = true, cal = true, winOn = true; float aimErr = 0, baseErr = 0;
    int motor = 0, belt = 0, angSrc = 0; float rps = 3.1f; bool spin = true; float manAngle = 0;
    float simSpeed = 1; bool paused = false;
    float tilt = 0, explode = 0, opacity = 0.25f; bool showWin = true, showHood = true, xray = false, pts = true, rays = true, box200 = false, follow = false;
    int mapMode = 0; int station = 0;
};
const std::vector<std::string> kSceneKeys{"maze", "calib", "box", "bench", "corner"}, kSceneNames{"Maze", "Calib", "Box", "Wall", "Corner"};
const std::vector<std::string> kResN{"2", "4", "8", "16", "32"};
const std::vector<std::string> kReadouts{"STM32H743 3.6 MS/s, CCD 4 MHz", "STM32G431 4 MS/s, CCD 2 MHz", "RP2040 0.5 MS/s, CCD 1 MHz"};
const std::vector<std::string> kFrames{"laser on / off (subtract)", "on, on, on, off", "always on"}, kFrameKeys{"onoff", "on3off", "on"};

template <class T, size_t N> std::vector<std::string> labels(const T (&a)[N]) { std::vector<std::string> v; for (auto &x : a) v.push_back(x.label); return v; }

// ------------------------------------------------------------------ the app state
struct App {
    Robot R; Controls C; std::unique_ptr<Engine> E; Geo geo;
    std::vector<FloorSensorDef> qre, tcs; double shade = 0.04;
    struct Lift { int idx = 0, done = 0; std::optional<double> z, target; bool moving = false; double settleT = 0; std::optional<double> startTh; } L;
    Mapper MAP; std::vector<std::pair<double, Mapper>> LMAPS; std::vector<Point> pts;
    FloorReading FS; std::vector<ColourCal> colCal; std::optional<LineCal> lineCal; std::map<std::string, std::array<double, 3>> camCal;
    struct CalRun { bool on = false; int i = 0; std::string phase = "go"; double t0 = 0; int k = 0;
                    std::vector<std::map<std::string, std::vector<std::array<int, 4>>>> colour = std::vector<std::map<std::string, std::vector<std::array<int, 4>>>>(4);
                    std::vector<std::pair<double, std::vector<int>>> sweep; std::map<std::string, std::vector<std::array<double, 3>>> cam; int lidarPieces = 0;
                    std::vector<std::array<double, 4>> jig; } CR;
    std::string calMsg, calResult; int calOk = 0, calN = 0; bool lagging = false;
    std::vector<Station> stations = calib_stations();

    VirtualDiag D; std::optional<double> stuckZ;           // PBDP nodes (diag_node.cppm); lift frozen by the lift_stall fault
    double laserZ() const { return stuckZ ? *stuckZ : L.z ? *L.z : C.laserZ; }
    double laserCmd() const { return C.autoLayers && L.target ? *L.target : C.laserZ; }
    int n_layers() const { return std::atoi(kResN[C.res].c_str()); }
    double layer_target(int i) const {
        const int n = n_layers(); std::vector<double> o{1, 0.5};
        for (int d = 4; static_cast<int>(o.size()) < n; d *= 2) for (int k = 1; k < d && static_cast<int>(o.size()) < n; k += 2) o.push_back(static_cast<double>(k) / d);
        return R.beamLo + o[i % n] * (R.beamHi - R.beamLo);
    }
    void rebuild() {
        Opts o; o.scene = kSceneKeys[C.scene]; o.sceneOpts.wallMat = kMats[C.wallMat].key; o.sceneOpts.floorMat = kMats[C.floorMat].key; o.sceneOpts.dist = C.wallDist; o.sceneOpts.angle = C.wallAng;
        o.light = kLights[C.light].key; o.lux = C.lux; o.laserP = C.laserPmW * 1e-3; o.sensor = kSensors[C.sensor].key; o.filter = kFilters[C.filter].key;
        o.pattern = kFrameKeys[C.frames]; o.autoExposure = C.ae; o.calibrated = C.cal; o.tol.laserYawDeg = C.aimErr; o.tol.baseline = C.baseErr;
        if (C.readout == 0) { o.clockHz = 4e6; o.adcRate = 3.6e6; } else if (C.readout == 1) { o.clockHz = 2e6; o.adcRate = 4e6; } else { o.clockHz = 1e6; o.adcRate = 0.5e6; o.adcDNL = true; }
        o.motor = kMotors[C.motor].key; o.belt = kBelts[C.belt].key; o.angleSource = kAngleSources[C.angSrc][0]; o.revPerS = C.rps; o.spin = C.spin; o.manualAngle = C.manAngle;
        o.explore = C.explore; o.driveSpeed = C.driveSpeed; o.odoDrift = C.odoDrift; o.ratio = R.gearRatio;
        o.mount[0] = 0; o.mount[1] = 0; o.mount[2] = R.moduleZ; o.robotBody = true; o.casters = 2; o.cylLens = true; o.headR = R.winRo + 1.6;
        for (const auto &f : R.footprint) o.body.push_back({f.cyl, f.cx, f.cy, f.hx, f.hy, f.r, f.z0, f.z1, f.name});
        o.window.on = C.winOn; o.window.ri = R.winRi; o.window.ro = R.winRo; o.window.z0 = R.winZ0; o.window.z1 = R.winZ1;
        o.ambOnce = true; o.ambStep = 6; o.subSamples = 2; o.roiReadout = true; o.dtMech = 60e-6;            // fast settings, same accuracy
        L = Lift{}; o.tol.laserZ = laserZ() - R.moduleZ - R.optZ;
        E = std::make_unique<Engine>(geo, o);
        MAP.clear(); LMAPS.clear(); pts.clear();
        if (C.autoLayers) for (int i = 0; i < n_layers(); ++i) LMAPS.push_back({std::round(layer_target(i)), Mapper()});
    }
    bool layer_busy() const { return C.autoLayers && L.z && (L.moving || E->t < L.settleT); }
    void sched_step(double dt) {
        if (!C.autoLayers) return;
        if (!L.z) { L.z = C.laserZ; L.target = layer_target(L.idx); L.moving = true; }
        if (L.moving) {
            const double d = *L.target - *L.z, st = stuckZ ? 0.0 : 112.0 * dt;  // micro servo ~112 mm/s of laser travel (0 when stalled)
            if (stuckZ) {} else if (std::fabs(d) > st) *L.z += (d > 0 ? 1 : -1) * st; else { L.z = L.target; L.moving = false; L.settleT = E->t + 0.05; L.startTh.reset(); }
            E->set_laser_z(*L.z - R.moduleZ - R.optZ);
        } else if (E->t >= L.settleT) {
            if (!L.startTh) L.startTh = E->mech.thh;
            if (E->mech.thh - *L.startTh >= TAU * C.turns) { L.idx = (L.idx + 1) % n_layers(); if (L.idx == 0) ++L.done; L.target = layer_target(L.idx); L.moving = true; }
        }
    }
    void on_point(Point p) {
        if (layer_busy()) return;
        p.layer = C.autoLayers ? L.idx : 0; p.beamH = std::round(laserZ());
        if (!p.multi) { MAP.add(p.ox, p.oy, p.x, p.y); if (p.layer < static_cast<int>(LMAPS.size())) LMAPS[p.layer].second.add(p.ox, p.oy, p.x, p.y); }
        pts.push_back(p); if (pts.size() > 4000) pts.erase(pts.begin());
    }
    void step(double dtReal, double budgetMs) {
        if (!E || C.paused) return;
        const double target = E->t + dtReal * C.simSpeed, t0 = GetTime();
        while (E->t < target && (GetTime() - t0) * 1000 < budgetMs) {
            const double t1 = std::min(target, E->t + 0.003); sched_step(t1 - E->t);
            E->advance(t1, [this](const Point &p) { on_point(p); });
        }
        lagging = E->t < target - 1e-4;
    }
    void go_station(int i) {
        if (C.scene != 1) { C.scene = 1; C.explore = false; C.floorMat = 11; rebuild(); }
        const auto &s = stations[i]; E->manualDrive = false; E->P.explore = false; E->set_pose(s.pose[0], s.pose[1], s.pose[2]);
    }
    void finish_calibration() {
        CR.on = false;
        colCal.clear(); for (auto &c : CR.colour) colCal.push_back(colour_cal(c));
        std::vector<double> ys; for (auto &q : qre) ys.push_back(q.y); lineCal = line_cal(CR.sweep, ys);
        camCal.clear(); for (auto &[k, v] : CR.cam) { std::array<double, 3> mm{}; for (auto &f : v) for (int i = 0; i < 3; ++i) mm[i] += f[i] / v.size(); camCal[k] = mm; }
        calOk = 0; calN = 0;
        for (int i = 0; i < 4; ++i) { const auto &st = stations[i]; E->set_pose(st.pose[0], st.pose[1], st.pose[2]); const auto f = E->floor_sensors(qre, tcs, shade);
            for (size_t k = 0; k < f.tcs.size() && k < colCal.size(); ++k) { ++calN; if (colour_classify(colCal[k], f.tcs[k]) == st.id) ++calOk; } }
        const auto j = [&](size_t i, int c) { return i < CR.jig.size() ? CR.jig[i][c] : 0.0; };
        char b[900]; std::snprintf(b, sizeof b, "Colour (4 x TCS34725): %d/%d right; white RGBC %.0f %.0f %.0f %.0f\nLine (16 x QRE1113): position RMS %.2f mm, max %.1f\nCamera: learned %zu colours\nLiDAR: %d points on the pieces%s\nJig: 100 mm %+.2f +- %.2f | 200 mm %+.2f +- %.2f | 400 mm %+.2f +- %.2f",
            calOk, calN, colCal[0].white[0], colCal[0].white[1], colCal[0].white[2], colCal[0].white[3], lineCal->rms, lineCal->maxErr, camCal.size(), CR.lidarPieces,
            CR.lidarPieces ? "" : " (beam above the 50 mm pieces)", j(0, 1), j(0, 2), j(1, 1), j(1, 2), j(2, 1), j(2, 2));
        calResult = b; calMsg = "calibration done - the live panels now use it"; go_station(0);
    }
};

// ------------------------------------------------------------------ helpers
Color err_color(const Point &p) { if (p.sat || p.multi) return {255, 64, 255, 255}; if (p.err < 0) return {180, 180, 180, 255}; if (p.err < 2) return {76, 240, 96, 255}; if (p.err < 10) return {255, 208, 48, 255}; return {255, 64, 48, 255}; }
Color hcol(double h) {
    static const float c[7][3] = {{0.19f, 0.07f, 0.23f}, {0.12f, 0.47f, 0.98f}, {0.1f, 0.85f, 0.7f}, {0.65f, 0.98f, 0.23f}, {0.98f, 0.75f, 0.15f}, {0.9f, 0.25f, 0.1f}, {0.48f, 0.02f, 0.01f}};
    const float t = std::clamp(static_cast<float>(h / 120), 0.0f, 1.0f), f = t * 6; const int i = std::min(5, static_cast<int>(f)); const float u = f - i;
    return ColorFromNormalized({c[i][0] + (c[i + 1][0] - c[i][0]) * u, c[i][1] + (c[i + 1][1] - c[i][1]) * u, c[i][2] + (c[i + 1][2] - c[i][2]) * u, 1});
}
std::array<double, 3> cam_feat(double r, double g, double b) { const double s = r + g + b + 1; return {r / s, g / s, std::log10(s / 3 + 1)}; }
std::string tname(const std::string &m) {
    if (m == "greenFloor") return "green"; if (m == "redFloor") return "red"; if (m == "whiteFloor") return "white"; if (m == "floorBlack" || m == "blackTape") return "black"; return m;
}
Vector3 tv(V3 a) { return {static_cast<float>(a[0]), static_cast<float>(a[1]), static_cast<float>(a[2])}; }

int main(int argc, char **argv) {
    std::string robotDir = "robots/design5l", shot; int shotFrames = 30; bool checkAtStart = false;
    int pbdpPort = std::getenv("ROBOSIM_PBDP_PORT") ? std::atoi(std::getenv("ROBOSIM_PBDP_PORT")) : 47020;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--robot") && i + 1 < argc) robotDir = argv[++i];
        else if (!std::strcmp(argv[i], "--screenshot") && i + 1 < argc) shot = argv[++i];
        else if (!std::strcmp(argv[i], "--frames") && i + 1 < argc) shotFrames = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--check")) checkAtStart = true;
        else if (!std::strcmp(argv[i], "--pbdp-port") && i + 1 < argc) pbdpPort = std::atoi(argv[++i]);
    }
    SetConfigFlags(FLAG_MSAA_4X_HINT | (shot.empty() ? (FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI) : FLAG_WINDOW_UNFOCUSED));
    InitWindow(1600, 1000, "PeraBots RoboSim");                // window first: glTF / OBJ robot meshes need the GPU context
    SetTargetFPS(60); rlSetClipPlanes(2.0, 20000.0);
    ui::Theme th; th.load();
    App A; Renderer gfx; bool gfxUp = false;
    // load (or switch to) a robot package; on error the current robot stays
    auto loadRobot = [&](const std::string &dir) -> std::string {
        try {
            Robot R = load_robot(dir); Geo g; std::vector<FloorSensorDef> q, t;
            const auto raw = nlohmann::json::parse(R.rawJson);
            const auto &o = raw.at("optics"); auto v3 = [&](const char *k) { return V3{o.at(k)[0], o.at(k)[1], o.at(k)[2]}; };
            g.laserO = v3("laserO"); g.laserDir = v3("laserDir"); g.lensC = v3("lensC"); g.camAxis = v3("camAxis"); g.camY = v3("camY");
            g.f = o.at("f"); g.focus = o.at("focus"); g.lensD = o.at("lensD"); g.imgR = o.at("imgR"); g.slitH = o.at("slitH"); g.optZ = o.at("optZ"); g.J = o.value("J", 5.6e-5);
            for (const auto &s : raw.at("sensors").value("qre", nlohmann::json::array())) q.push_back({s.at("x"), s.at("y"), s.at("h")});
            for (const auto &s : raw.at("sensors").value("tcs", nlohmann::json::array())) t.push_back({s.at("x"), s.at("y"), s.at("h")});
            if (gfxUp) gfx.unload();
            A.R = std::move(R); A.geo = g; A.qre = q; A.tcs = t; A.shade = raw.at("sensors").value("shade", 0.04);
            A.colCal.clear(); A.lineCal.reset(); A.camCal.clear(); A.calResult.clear(); A.CR = App::CalRun{};
            A.C.laserZ = A.R.beamLo; A.C.rps = std::min(3.1f, A.R.maxRevPerS);
            gfx = Renderer{}; gfx.init(A.R); gfxUp = true; A.rebuild();
            SetWindowTitle(("PeraBots RoboSim - " + A.R.name).c_str());
            return "";
        } catch (const std::exception &e) { return e.what(); }
    };
    if (const std::string err = loadRobot(robotDir); !err.empty()) { std::fprintf(stderr, "robot package %s: %s\n", robotDir.c_str(), err.c_str()); CloseWindow(); return 1; }
    std::vector<std::string> robotDirs = list_robots("robots"); int robotIdx = 0;
    { std::error_code ec; bool found = false;
      for (size_t i = 0; i < robotDirs.size(); ++i) if (std::filesystem::equivalent(robotDirs[i], robotDir, ec)) { robotIdx = static_cast<int>(i); found = true; }
      if (!found) { robotDirs.insert(robotDirs.begin(), robotDir); robotIdx = 0; } }         // a package opened from elsewhere is listed too
    const int camW = 160, camH = 120; RenderTexture2D camRT = LoadRenderTexture(camW, camH); Image camImg{}; bool camHave = false;
    Texture2D genTex{}; bool genHave = false; int genW = 0, genH = 0;
    Orbit orb; Camera3D cam{}; cam.fovy = 40; cam.projection = CAMERA_PERSPECTIVE;
    std::string status = "Drag: orbit | right/middle/Shift-drag: pan | scroll/2-finger: zoom | F follow | R reset | Space pause | arrows drive";
    w::Scroll leftScroll, rightScroll; int frame = 0; double lastClick = -1;
    // ---- model collision check (parts of the robot against each other, as the CAD audit, but on the live pose)
    struct CheckRes { bool ran = false; std::vector<CollisionHit> hits; std::vector<std::string> names, poseOf; int poses = 0; double ms = 0; } CK;
    std::vector<char> hl; int selHit = -1; bool showHl = true; CollisionChecker checker;
    auto runCheck = [&](const ViewState &vNow, bool all) {
        const double t0 = GetTime(); const auto &R = A.R; const size_t np = R.parts.size();
        std::set<std::pair<std::string, std::string>> allowed(R.contactsAllowed.begin(), R.contactsAllowed.end());
        std::vector<std::string> groups; CK.names.clear();
        for (const auto &p : R.parts) { CK.names.push_back(p.name); groups.push_back(p.group); }
        CK.names.push_back("head: servo horn + pin (moves)"); groups.push_back("horn");
        struct Pose { float z, tilt, head; std::string label; }; std::vector<Pose> poses;
        if (all) { for (float z : {R.beamLo, R.beamHi}) for (float tl : {-R.camTiltMax, 0.0f, R.camTiltMax}) for (float hd : {0.0f, 90.0f, 180.0f, 270.0f}) {
                       char b[64]; std::snprintf(b, sizeof b, "laser %.0f mm, camera %+.0f deg, head %.0f deg", z, tl, hd); poses.push_back({z, tl, hd, b}); } }
        else { char b[64]; std::snprintf(b, sizeof b, "laser %.0f mm, camera %+.0f deg, head %.0f deg", vNow.laserZ, vNow.tiltDeg, std::fmod(vNow.headDeg, 360.0f)); poses.push_back({vNow.laserZ, vNow.tiltDeg, vNow.headDeg, b}); }
        std::map<std::pair<int, int>, std::pair<CollisionHit, std::string>> merged;
        for (const auto &ps : poses) {
            ViewState vc = vNow; vc.explode = 0; vc.laserZ = ps.z; vc.tiltDeg = ps.tilt; vc.headDeg = ps.head; vc.highlight = nullptr;
            std::vector<std::vector<Tri>> tris(np + 1);
            auto add = [&](size_t i, const MeshData &md, const Matrix &T) {
                tris[i].reserve(md.idx.size() / 3);
                for (size_t k = 0; k + 2 < md.idx.size(); k += 3) { Tri t; for (int c = 0; c < 3; ++c) { const uint32_t q = md.idx[k + c];
                    const Vector3 w = Vector3Transform({md.pos[3 * q], md.pos[3 * q + 1], md.pos[3 * q + 2]}, T); t[3 * c] = w.x; t[3 * c + 1] = w.y; t[3 * c + 2] = w.z; } tris[i].push_back(t); } };
            for (size_t i = 0; i < np; ++i) add(i, R.parts[i].mesh, gfx.part_transform(R.parts[i], vc));
            if (!R.horns.empty()) { const int k = std::clamp(static_cast<int>(std::lround((ps.z - R.beamLo) / (R.beamHi - R.beamLo) * (R.horns.size() - 1))), 0, static_cast<int>(R.horns.size()) - 1);
                add(np, R.horns[k], gfx.head_transform(vc)); }
            for (const auto &h : checker.run(tris, groups, allowed)) {
                auto &m = merged[{h.a, h.b}];
                if (h.points > m.first.points) m = {h, ps.label};
            }
        }
        CK.hits.clear(); CK.poseOf.clear();
        for (auto &[k, v2] : merged) { CK.hits.push_back(v2.first); CK.poseOf.push_back(v2.second); }
        std::vector<size_t> order(CK.hits.size()); for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return CK.hits[a].points > CK.hits[b].points; });
        auto h2 = CK.hits; auto p2 = CK.poseOf; for (size_t i = 0; i < order.size(); ++i) { CK.hits[i] = h2[order[i]]; CK.poseOf[i] = p2[order[i]]; }
        CK.ran = true; CK.poses = static_cast<int>(poses.size()); CK.ms = (GetTime() - t0) * 1000; selHit = -1;
        hl.assign(np + 1, 0); for (const auto &h : CK.hits) { hl[h.a] = 1; hl[h.b] = 1; }
        status = CK.hits.empty() ? "collision check: no irregular collisions" : "collision check: " + std::to_string(CK.hits.size()) + " irregular collisions (red)";
    };
    const float panelW = 330, rightW = 540;
    A.D.open(pbdpPort);

    while (!WindowShouldClose()) {
        const float dt = GetFrameTime(), sw = static_cast<float>(GetScreenWidth()), sh = static_cast<float>(GetScreenHeight());
        w::begin_frame();
        const Vector2 m = GetMousePosition();
        const bool inView = m.x > panelW + 20 && m.x < sw - rightW - 20 && !w::g_open && !w::g_active;

        // ---- mouse + trackpad + keyboard camera
        const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        if (inView && IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !shift) { const Vector2 d = GetMouseDelta(); orb.yaw -= d.x * 0.006f; orb.pitch = Clamp(orb.pitch + d.y * 0.006f, -0.2f, 1.55f); }
        if (inView && (IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || IsMouseButtonDown(MOUSE_BUTTON_MIDDLE) || (shift && IsMouseButtonDown(MOUSE_BUTTON_LEFT)))) { const Vector2 d = GetMouseDelta(); orb.pan(d.x, d.y); }
        if (inView) { const Vector2 wv = GetMouseWheelMoveV(); orb.dist = Clamp(orb.dist * (1 - wv.y * 0.08f), 40, 8000); orb.yaw -= wv.x * 0.04f; }
        if (IsKeyDown(KEY_EQUAL) || IsKeyDown(KEY_KP_ADD)) orb.dist = std::max(40.0f, orb.dist * 0.97f);
        if (IsKeyDown(KEY_MINUS) || IsKeyDown(KEY_KP_SUBTRACT)) orb.dist = std::min(8000.0f, orb.dist * 1.03f);
        if (IsKeyPressed(KEY_R)) orb = Orbit{};
        if (IsKeyPressed(KEY_F)) A.C.follow = !A.C.follow;
        if (IsKeyPressed(KEY_SPACE)) A.C.paused = !A.C.paused;
        const bool up = IsKeyDown(KEY_UP), dn = IsKeyDown(KEY_DOWN), lf = IsKeyDown(KEY_LEFT), rt = IsKeyDown(KEY_RIGHT);
        if ((up || dn || lf || rt) && !A.E->manualDrive) { A.E->manualDrive = true; A.E->man.started = false; A.C.explore = false; A.E->P.explore = false; A.CR.on = false; }
        if (A.E->manualDrive && !A.D.out.driveOverride) { A.E->cmdV = (up ? A.C.driveSpeed : 0) - (dn ? A.C.driveSpeed : 0); A.E->cmdW = (lf ? 90.0 : 0) - (rt ? 90.0 : 0); }

        {   const double tPrev = A.E->t; A.step(dt, 22);
            // ---- the virtual diagnostic nodes: plant values from the sim, monitors, faults, the tester's UDP requests
            const bool stall = A.D.pl.on("lift_stall");
            if (stall && !A.stuckZ) A.stuckZ = A.laserZ(); else if (!stall && A.stuckZ) { A.stuckZ.reset(); A.E->set_laser_z(A.laserZ() - A.R.moduleZ - A.R.optZ); }
            HostIn hi; hi.laserZ = A.laserZ(); hi.laserCmd = A.laserCmd(); hi.qre = A.FS.qre; hi.tcs = A.FS.tcs; hi.floorCalibrated = !A.colCal.empty() && A.lineCal.has_value();
            hi.camTilt = A.C.tilt; hi.laserPmW = A.C.laserPmW; hi.autoExposure = A.C.ae;
            A.D.tick(*A.E, hi, std::max(0.0, A.E->t - tPrev), dt);
            if (A.D.out.laserZ && std::fabs(*A.D.out.laserZ - A.C.laserZ) > 0.05) { A.C.autoLayers = false; A.L = App::Lift{}; A.C.laserZ = static_cast<float>(*A.D.out.laserZ); A.LMAPS.clear();
                if (!A.stuckZ) A.E->set_laser_z(A.C.laserZ - A.R.moduleZ - A.R.optZ); }
            if (A.D.out.camTilt) A.C.tilt = static_cast<float>(*A.D.out.camTilt); }
        // ---- calibration run: the stations in turn
        bool grabNow = false;
        if (A.CR.on) {
            auto &cr = A.CR; const auto &s = A.stations[cr.i];
            auto done = [&] { cr.phase = "go"; if (++cr.i >= static_cast<int>(A.stations.size())) A.finish_calibration(); };
            if (cr.phase == "go") { A.go_station(cr.i); cr.t0 = A.E->t; cr.phase = "settle"; A.calMsg = "station " + std::to_string(cr.i + 1) + "/" + std::to_string(A.stations.size()) + ": " + s.label; }
            else if (cr.phase == "settle") { if (A.E->t - cr.t0 > 0.25) { cr.phase = "collect"; cr.t0 = A.E->t; cr.k = 0; A.E->points.clear(); } }
            else if (s.id == "green" || s.id == "red" || s.id == "white" || s.id == "black") {
                const auto f = A.E->floor_sensors(A.qre, A.tcs, A.shade); for (size_t k = 0; k < f.tcs.size() && k < 4; ++k) cr.colour[k][s.id].push_back(f.tcs[k]);
                if (++cr.k >= 25) done();
            } else if (s.id == "line") {
                const double u = std::min(1.0, (A.E->t - cr.t0) / s.sweepT), dy = s.sweepFrom + (s.sweepTo - s.sweepFrom) * u;
                A.E->set_pose(s.pose[0], s.pose[1] + dy, 0); cr.sweep.push_back({-dy, A.E->floor_sensors(A.qre, A.tcs, A.shade).qre});
                if (u >= 1) done();
            } else if (s.id == "front" || s.id == "onregion") {
                A.C.tilt = -10;                               // camera 10 deg down: sees the floor regions too
                if (A.E->t - cr.t0 >= 1.2) {
                    for (const auto &p : A.E->points) for (const auto &o : s.objs) if (std::hypot(p.x - o.cx, p.y - o.cy) < 40) { ++cr.lidarPieces; break; }
                    grabNow = true;                           // the camera image is rendered + sampled below
                }
            } else if (s.id == "jig") {
                if (A.E->t - cr.t0 >= 2.5) {
                    for (const auto &tg : s.targets) { const Obj *o = nullptr; for (auto &ob : s.objs) if (ob.name == tg.name) o = &ob;
                        const double fx = o->cx + tg.nx * o->hx, fy = o->cy + tg.ny * o->hy; double sum = 0, s2 = 0; int n = 0;
                        for (const auto &p : A.E->points) { const double dx = p.x - fx, dy = p.y - fy, lat = std::fabs(dx * tg.ny - dy * tg.nx), e = -(dx * tg.nx + dy * tg.ny);
                            if (lat < 45 && std::fabs(e) < 30) { sum += e; s2 += e * e; ++n; } }
                        const double mn = n ? sum / n : 0; cr.jig.push_back({tg.d, mn, n ? std::sqrt(std::max(0.0, s2 / n - mn * mn)) : 0, static_cast<double>(n)}); }
                    done();
                }
            } else done();
        }

        // ---- engine -> view state
        ViewState v; v.headDeg = static_cast<float>(A.E->mech.thh / D2R); v.laserZ = static_cast<float>(A.laserZ()); v.tiltDeg = A.C.tilt; v.explode = A.C.explode / 100;
        v.showWindow = A.C.showWin; v.showHood = A.C.showHood; v.xray = A.C.xray; v.opacity = A.C.opacity; v.box200 = A.C.box200;
        v.poseX = static_cast<float>(A.E->P.mount[0]); v.poseY = static_cast<float>(A.E->P.mount[1]); v.poseYawDeg = static_cast<float>(A.E->P.mountYaw); v.pitchDeg = static_cast<float>(A.E->pitch_deg());
        std::vector<char> hlSel;
        if (showHl && CK.ran && !CK.hits.empty()) {
            if (selHit >= 0 && selHit < static_cast<int>(CK.hits.size())) { hlSel.assign(hl.size(), 0); hlSel[CK.hits[selHit].a] = 1; hlSel[CK.hits[selHit].b] = 1; v.highlight = &hlSel; }
            else v.highlight = &hl;
            v.pulse = 0.5f + 0.5f * std::sin(static_cast<float>(GetTime()) * 6);
        }
        if (checkAtStart && frame == 2) {                    // --check: all poses, print, keep the highlight on screen
            ViewState vp = v; vp.poseX = 0; vp.poseY = 0; vp.poseYawDeg = 0; vp.pitchDeg = 0; runCheck(vp, true);
            std::printf("model check: %zu irregular collisions (%d poses, %.0f ms)\n", CK.hits.size(), CK.poses, CK.ms);
            for (size_t i = 0; i < CK.hits.size(); ++i) std::printf("  %s  x  %s : %d points, ~%.1f mm | %s\n", CK.names[CK.hits[i].a].c_str(), CK.names[CK.hits[i].b].c_str(), CK.hits[i].points, CK.hits[i].depth, CK.poseOf[i].c_str());
            std::fflush(stdout); orb.target = {45, 0, 35}; orb.dist = 260; orb.yaw = -0.9f; orb.pitch = 0.35f;
        }
        if (A.C.follow) orb.target = {v.poseX + 20, v.poseY, 45};
        orb.apply(cam);

        // ---- the OV2640 camera: render the world from its pose into 160 x 120
        Camera3D cv{}; cv.up = {0, 0, 1}; cv.fovy = static_cast<float>(2 * std::atan(std::tan(A.R.camHfov * D2R / 2) * 0.75) / D2R); cv.projection = CAMERA_PERSPECTIVE;
        {   const double tl = A.C.tilt * D2R, px = A.R.camPivot[0], pz = A.R.camPivot[2], dx = A.R.camLens[0] - px, dz = A.R.camLens[2] - pz;
            const Vector3 eye{static_cast<float>(px + dx * std::cos(tl) - dz * std::sin(tl)), A.R.camLens[1], static_cast<float>(pz + dx * std::sin(tl) + dz * std::cos(tl))};
            const Vector3 dir{static_cast<float>(std::cos(tl)), 0, static_cast<float>(std::sin(tl))};
            const Matrix P = Renderer::robot_pose(v); cv.position = Vector3Transform(eye, P); cv.target = Vector3Transform(Vector3Add(eye, dir), P); }
        if (frame % 6 == 0 || grabNow) {
            BeginTextureMode(camRT); ClearBackground(Color{30, 34, 40, 255}); BeginMode3D(cv); gfx.draw(cv, v, A.E->scene); EndMode3D(); EndTextureMode();
            if (camHave) UnloadImage(camImg); camImg = LoadImageFromTexture(camRT.texture); ImageFlipVertical(&camImg); camHave = true;
        }
        if (grabNow) {                                        // calibration: learn the piece + floor colours from this image
            auto cl = [&](double x, double y, double z) -> std::optional<std::array<double, 3>> {
                const Vector2 p = GetWorldToScreenEx({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}, cv, camW, camH);
                if (p.x < 3 || p.y < 3 || p.x >= camW - 3 || p.y >= camH - 3) return {};
                double a[3] = {}; int n = 0;
                for (int yy = static_cast<int>(p.y) - 2; yy <= static_cast<int>(p.y) + 2; ++yy) for (int xx = static_cast<int>(p.x) - 2; xx <= static_cast<int>(p.x) + 2; ++xx) { const Color c = GetImageColor(camImg, xx, yy); a[0] += c.r; a[1] += c.g; a[2] += c.b; ++n; }
                return cam_feat(a[0] / n, a[1] / n, a[2] / n); };
            const auto &s = A.stations[A.CR.i];
            for (const auto &o : s.objs) if (auto f = cl(o.cx, o.cy, 25)) A.CR.cam[o.mat == "green" ? "green cube" : "blue cylinder"].push_back(*f);
            for (const auto &p : s.patches) if (auto f = cl(p.cx - 45, p.cy, 0)) A.CR.cam[tname(p.mat) + " floor"].push_back(*f);
            A.C.tilt = 0; A.CR.phase = "go"; if (++A.CR.i >= static_cast<int>(A.stations.size())) A.finish_calibration();
        }
        if (frame % 3 == 1) A.FS = A.E->floor_sensors(A.qre, A.tcs, A.shade);

        // ---- click (no drag) names a part; double-click zooms onto the robot
        if (inView && IsMouseButtonReleased(MOUSE_BUTTON_LEFT) && Vector2Length(GetMouseDelta()) < 1.5f) {
            const std::string n = gfx.pick(cam, v); status = n.empty() ? "nothing there" : n;
            if (GetTime() - lastClick < 0.35 && !n.empty()) { orb.target = {v.poseX + 20, v.poseY, 50}; orb.dist = 260; }
            lastClick = GetTime();
        }

        BeginDrawing();
        ClearBackground(Color{21, 24, 29, 255});
        BeginMode3D(cam);
        gfx.draw(cam, v, A.E->scene);
        if (A.E->lastOn && A.E->lastOn->spot.valid) {        // beam, dot, the return-ray bundle and where it lands on the CCD
            const auto &sp = A.E->lastOn->spot; const auto H = A.E->head_to_world(A.E->mech.thh); const V3 lo = H.pt(A.E->geo().laserO);
            DrawLine3D(tv(lo), tv(sp.p), Color{255, 32, 32, 255}); DrawSphere(tv(sp.p), 2.5f, Color{255, 48, 48, 255});
            if (sp.imaged && A.C.rays) {
                const auto &g = A.E->geo(); const V3 Cc = H.pt(g.lensC), ax = H.dir(g.camAxis), cy = H.dir(g.camY), upv{0, 0, 1};
                const double f = g.f, vv = 1 / (1 / g.f - 1 / g.focus), ra = g.lensD / 2 * 0.9, hz = std::min(ra, g.slitH / 2) * 0.9;
                const V3 rel = sub(sp.p, Cc); const double za = dot(rel, ax);
                if (za > f * 1.2) {
                    const double vo = 1 / (1 / f - 1 / za); V3 img = add(Cc, mul(ax, -vo)); img = add(img, mul(cy, -vo * dot(rel, cy) / za)); img = add(img, mul(upv, -vo * dot(rel, upv) / za));
                    const Color rc = ColorAlpha(Color{255, 208, 64, 255}, 0.55f);
                    for (int i = 0; i < 5; ++i) for (int j = 0; j < 3; ++j) {
                        const double a = -ra + 2 * ra * i / 4, b = -hz + 2 * hz * j / 2; if (a * a + b * b > ra * ra) continue;
                        const V3 Ap = add(add(Cc, mul(cy, a)), mul(upv, b)), dir = sub(img, Ap), K = add(Ap, mul(dir, (vv - 1.6) / vo)); V3 Sk = add(Ap, mul(dir, vv / vo)); Sk[2] = Cc[2];
                        DrawLine3D(tv(sp.p), tv(Ap), rc); DrawLine3D(tv(Ap), tv(K), rc); DrawLine3D(tv(K), tv(Sk), rc);
                    }
                    const double u = (sp.iC - A.E->S.i0) * A.E->S.pitch; DrawSphere(tv({Cc[0] - ax[0] * vv + cy[0] * u, Cc[1] - ax[1] * vv + cy[1] * u, Cc[2]}), 1.0f, Color{255, 224, 96, 255});
                }
            }
        }
        if (v.highlight) for (size_t i = 0; i < CK.hits.size(); ++i) if (selHit < 0 || static_cast<int>(i) == selHit) {
            const auto &w0 = CK.hits[i].where; const Vector3 wp = Vector3Transform({w0[0], w0[1], w0[2]}, Renderer::robot_pose(v));
            DrawSphere(wp, 1.8f, Color{255, 30, 30, 255}); DrawSphereWires(wp, 4.0f, 8, 8, Color{255, 30, 30, 200}); }
        if (A.C.pts) for (const auto &p : A.pts) DrawCube({static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)}, 3, 3, 3, err_color(p));
        if (A.E->P.explore && !A.E->ex.path.empty()) { Vector3 a{static_cast<float>(A.E->ex.cell[0] * 250), static_cast<float>(A.E->ex.cell[1] * 250), 4};
            for (const auto &c : A.E->ex.path) { const Vector3 b{static_cast<float>(c[0] * 250), static_cast<float>(c[1] * 250), 4}; DrawLine3D(a, b, Color{255, 64, 255, 255}); a = b; } }
        EndMode3D();

        // =========================== left panel: every control
        auto &C = A.C; bool reb = false;
        w::Layout L = w::begin_scroll(leftScroll, {10, 10, panelW, sh - 20});
        ui::draw_text(th.sans, "PeraBots RoboSim", L.x, L.y, 18, ui::kText); L.y += 26;
        { std::vector<std::string> names; for (auto &d : robotDirs) names.push_back(std::filesystem::path(d).filename().string());
          if (names.empty()) names.push_back(A.R.name);
          if (w::select(th, L, "Robot", robotIdx, names) && robotIdx < static_cast<int>(robotDirs.size())) {
              if (const std::string err = loadRobot(robotDirs[robotIdx]); !err.empty()) status = "cannot load " + robotDirs[robotIdx] + ": " + err; else status = "loaded " + A.R.name; }
          if (w::button(th, {L.x, L.y, L.w, 24}, "Rescan robots/ folder")) robotDirs = list_robots("robots");
          L.y += 30; }
        w::note(th, L, A.R.name + " - " + std::to_string(A.R.parts.size()) + " parts");
        { const float bw = (L.w - 12) / 4;
          if (w::button(th, {L.x, L.y, bw, 26}, C.paused ? "Play" : "Pause", !C.paused)) C.paused = !C.paused;
          if (w::button(th, {L.x + bw + 4, L.y, bw, 26}, "Stop")) { reb = true; C.paused = true; }
          if (w::button(th, {L.x + 2 * (bw + 4), L.y, bw, 26}, "Reset")) reb = true;
          if (w::button(th, {L.x + 3 * (bw + 4), L.y, bw, 26}, "Clear")) { A.E->reset_stats(); A.pts.clear(); A.MAP.clear(); for (auto &l : A.LMAPS) l.second.clear(); }
          L.y += 34; }
        w::slider(th, L, "Sim speed", C.simSpeed, 0.05f, 2, "x%.2f");
        w::section(th, L, "WORLD");
        if (int k = w::segmented(th, L, kSceneNames, C.scene); k >= 0 && k != C.scene) { C.scene = k; C.floorMat = (k <= 2) ? 11 : 12; if (k != 0) C.explore = false; A.CR.on = false; reb = true; }
        if (C.scene == 3 || C.scene == 4) { bool rel = false; w::slider(th, L, "Wall distance", C.wallDist, 40, 1200, "%.0f mm", &rel); reb |= rel;
            if (C.scene == 3) { w::slider(th, L, "Wall angle", C.wallAng, -75, 75, "%.0f deg", &rel); reb |= rel; } }
        reb |= w::select(th, L, "Walls", C.wallMat, labels(kMats));
        reb |= w::select(th, L, "Floor", C.floorMat, labels(kMats));
        if (w::select(th, L, "Room light", C.light, labels(kLights))) { C.lux = static_cast<float>(kLights[C.light].lux); reb = true; }
        { bool rel = false; w::slider(th, L, "Lux", C.lux, 0, 30000, "%.0f lx", &rel); reb |= rel; }
        if (w::checkbox(th, L, "Explore the maze (Dijkstra, own map)", C.explore)) { if (C.explore && C.scene != 0) { C.scene = 0; C.floorMat = 11; } A.CR.on = false; reb = true; }
        w::note(th, L, "Arrow keys drive the robot (it stops at walls)");
        { bool rel = false; w::slider(th, L, "Drive speed", C.driveSpeed, 40, 300, "%.0f mm/s", &rel); reb |= rel; }
        reb |= w::checkbox(th, L, "Odometry drift", C.odoDrift);
        w::section(th, L, "LASER LIFT (LAYER SCAN)");
        if (w::checkbox(th, L, "Auto layer scan", C.autoLayers)) reb = true;
        if (w::select(th, L, "Resolution (layers)", C.res, kResN)) reb = true;
        w::slider(th, L, "Turns per layer", C.turns, 1, 4, "%.0f"); C.turns = std::round(C.turns);
        { float z = static_cast<float>(A.laserZ());
          if (w::slider(th, L, "Laser height", z, A.R.beamLo, A.R.beamHi, "%.1f mm")) { C.autoLayers = false; A.L = App::Lift{}; C.laserZ = z; if (!A.stuckZ) A.E->set_laser_z(z - A.R.moduleZ - A.R.optZ); A.LMAPS.clear(); } }
        w::note(th, L, A.laserZ() < 50 ? "beam below 50 mm: sees the pieces + walls" : A.laserZ() < 100 ? "beam above the 50 mm pieces: walls only" : "above the walls",
                A.laserZ() < 50 ? Color{95, 208, 122, 255} : Color{255, 176, 32, 255});
        if (C.autoLayers) { char b[96]; std::snprintf(b, sizeof b, "layer %d/%d at %.1f mm (%s), passes %d", A.L.idx + 1, A.n_layers(), A.laserZ(), A.L.moving ? "moving" : "scanning", A.L.done); w::note(th, L, b); }
        w::section(th, L, "OPTICS + SENSOR");
        reb |= w::select(th, L, "Sensor", C.sensor, labels(kSensors));
        reb |= w::select(th, L, "Filter", C.filter, labels(kFilters));
        reb |= w::select(th, L, "Readout", C.readout, kReadouts);
        { bool rel = false; w::slider(th, L, C.laserPmW > 1 ? "Laser power (above Class 2!)" : "Laser power", C.laserPmW, 0.1f, 5, "%.1f mW", &rel); reb |= rel; }
        reb |= w::select(th, L, "Frames", C.frames, kFrames);
        reb |= w::checkbox(th, L, "Auto exposure", C.ae);
        reb |= w::checkbox(th, L, "Jig-calibrated (ring fitted)", C.cal);
        reb |= w::checkbox(th, L, "Acrylic window ring in the physics", C.winOn);
        { bool rel = false; w::slider(th, L, "Laser aim error", C.aimErr, -1, 1, "%.2f deg", &rel); reb |= rel; w::slider(th, L, "Baseline error", C.baseErr, -0.5f, 0.5f, "%.2f mm", &rel); reb |= rel; }
        w::section(th, L, "HEAD SPIN DRIVE");
        reb |= w::select(th, L, "Motor", C.motor, labels(kMotors));
        reb |= w::select(th, L, "Head drive", C.belt, labels(kBelts));
        { std::vector<std::string> a; for (auto &s : kAngleSources) a.push_back(s[1]); reb |= w::select(th, L, "Angle from", C.angSrc, a); }
        { bool rel = false; char lab[48]; std::snprintf(lab, sizeof lab, "Target (max %.2f)", A.R.maxRevPerS); w::slider(th, L, lab, C.rps, 0.5f, std::max(3.2f, A.R.maxRevPerS), "%.1f rev/s", &rel); reb |= rel; }
        reb |= w::checkbox(th, L, "Spin", C.spin);
        if (!C.spin) { if (w::slider(th, L, "Head angle (spin off)", C.manAngle, -180, 180, "%.0f deg")) A.E->P.manualAngle = C.manAngle; }
        w::section(th, L, "CALIBRATION");
        { std::vector<std::string> st; for (auto &s : A.stations) st.push_back(s.label); w::select(th, L, "Station", C.station, st); }
        { const float bw = (L.w - 8) / 3;
          if (w::button(th, {L.x, L.y, bw, 26}, "Go to")) A.go_station(C.station);
          if (w::button(th, {L.x + bw + 4, L.y, bw, 26}, "Calibrate all")) { A.go_station(0); A.CR = App::CalRun{}; A.CR.on = true; C.paused = false; A.calMsg = "calibrating..."; }
          if (w::button(th, {L.x + 2 * (bw + 4), L.y, bw, 26}, "Save")) {
              if (A.colCal.empty() || !A.lineCal) A.calMsg = "run the calibration first";
              else { nlohmann::json j; j["robot"] = A.R.name;
                  for (auto &c : A.colCal) { nlohmann::json s; s["gain"] = c.gain; s["white"] = c.white; for (auto &[k, mm] : c.cents) s["centroids"][k] = mm; j["colour"].push_back(s); }
                  j["line"]["min"] = A.lineCal->lo; j["line"]["max"] = A.lineCal->hi; j["line"]["rmsMM"] = A.lineCal->rms; j["camera"] = A.camCal;
                  const std::string fn = A.R.dir + "/calibration.json"; std::ofstream(fn) << j.dump(1); A.calMsg = "saved " + fn; } }
          L.y += 34; }
        if (!A.calMsg.empty()) w::note(th, L, A.calMsg, Color{95, 208, 122, 255});
        w::section(th, L, "MODEL CHECK (PART COLLISIONS)");
        { const float bw = (L.w - 4) / 2;
          if (w::button(th, {L.x, L.y, bw, 26}, "Check this pose")) { ViewState vp = v; vp.poseX = 0; vp.poseY = 0; vp.poseYawDeg = 0; vp.pitchDeg = 0; runCheck(vp, false); }
          if (w::button(th, {L.x + bw + 4, L.y, bw, 26}, "Check all poses")) { ViewState vp = v; vp.poseX = 0; vp.poseY = 0; vp.poseYawDeg = 0; vp.pitchDeg = 0; runCheck(vp, true); }
          L.y += 34; }
        w::checkbox(th, L, "Highlight collisions (red)", showHl);
        if (CK.ran) { char b[120]; std::snprintf(b, sizeof b, "%zu irregular collision%s, %d pose%s, %.0f ms", CK.hits.size(), CK.hits.size() == 1 ? "" : "s", CK.poses, CK.poses == 1 ? "" : "s", CK.ms);
            w::note(th, L, b, CK.hits.empty() ? Color{95, 208, 122, 255} : Color{255, 80, 80, 255});
            if (w::button(th, {L.x, L.y, L.w, 24}, "Clear the check")) { CK = CheckRes{}; hl.clear(); selHit = -1; } L.y += 30; }
        w::note(th, L, "all poses = laser low/high x camera down/0/up x head 0/90/180/270");
        w::section(th, L, "DIAGNOSTICS (PBDP NODES)");
        {   char b[200]; const double age = A.D.tester_age_s();
            std::snprintf(b, sizeof b, "main 0x01 + head 0x02 on %s | tester %s", A.D.status.c_str(), age < 0 ? "never" : age < 6 ? "connected" : "idle");
            w::note(th, L, b);
            const std::string act = A.D.failing_names();
            w::note(th, L, act.empty() ? "no fault code failing now" : "failing: " + act, act.empty() ? Color{95, 208, 122, 255} : Color{255, 80, 80, 255});
            w::note(th, L, "Inject faults (physics = the sim changes; sensor = what the board reads):");
            for (int i = 0; i < kNumFaults; ++i) { bool f = A.D.pl.fault[i]; if (w::checkbox(th, L, (std::string(kFaults[i].label) + "  (" + kFaults[i].where + ")").c_str(), f)) A.D.set_fault(i, f); }
            const float bw = (L.w - 8) / 3;
            if (w::button(th, {L.x, L.y, bw, 26}, "Clear faults")) for (int i = 0; i < kNumFaults; ++i) A.D.set_fault(i, false);
            if (w::button(th, {L.x + bw + 4, L.y, bw, 26}, "Watchdog reset")) A.D.reset(3);
            if (w::button(th, {L.x + 2 * (bw + 4), L.y, bw, 26}, "Power cycle")) A.D.reset(0);
            L.y += 34;
            if (A.D.out.ledOn) { char lb[80]; std::snprintf(lb, sizeof lb, "status LED test: #%06X", A.D.out.led & 0xFFFFFF); w::note(th, L, lb, Color{static_cast<unsigned char>(A.D.out.led >> 16), static_cast<unsigned char>(A.D.out.led >> 8), static_cast<unsigned char>(A.D.out.led), 255}); }
            w::note(th, L, "studio: F2 > RoboSim, or pbdp.py --sim PORT");
        }
        w::section(th, L, "VIEW");
        w::slider(th, L, "Camera tilt", C.tilt, -A.R.camTiltMax, A.R.camTiltMax, "%.0f deg");
        w::slider(th, L, "Exploded view", C.explode, 0, 100, "%.0f %%");
        w::checkbox(th, L, "Show window ring + top cap", C.showWin);
        w::checkbox(th, L, "Show CCD hood", C.showHood);
        w::checkbox(th, L, "Transparent view (shells)", C.xray);
        { float op = C.opacity * 100; if (w::slider(th, L, "Opacity", op, 5, 90, "%.0f %%")) C.opacity = op / 100; }
        w::checkbox(th, L, "Show scan points", C.pts);
        w::checkbox(th, L, "Return-ray bundle", C.rays);
        w::checkbox(th, L, "200 mm box", C.box200);
        w::checkbox(th, L, "Camera follows the robot (F)", C.follow);
        { const float bw = (L.w - 12) / 4;
          if (w::button(th, {L.x, L.y, bw, 26}, "Iso")) { orb = Orbit{}; orb.target = {v.poseX + 120, v.poseY, 40}; }
          if (w::button(th, {L.x + bw + 4, L.y, bw, 26}, "Top")) { orb.pitch = 1.55f; orb.dist = 1400; orb.target = {375, 375, 0}; }
          if (w::button(th, {L.x + 2 * (bw + 4), L.y, bw, 26}, "Side")) { orb.pitch = 0.05f; orb.yaw = -1.57f; orb.dist = 420; orb.target = {v.poseX + 20, v.poseY, 45}; }
          if (w::button(th, {L.x + 3 * (bw + 4), L.y, bw, 26}, "Close")) { orb.pitch = 0.5f; orb.dist = 260; orb.target = {v.poseX + 20, v.poseY, 45}; }
          L.y += 34;
          if (w::button(th, {L.x, L.y, L.w, 26}, "Find the D lens (hide hood + window, pause, zoom)")) {
              C.showHood = false; C.showWin = false; C.paused = true;
              if (const Part *p = gfx.find("head: plano-convex cylindrical lens")) { const Matrix T = gfx.part_transform(*p, v);
                  float cx = 0, cy = 0, cz = 0; const auto &ps = p->mesh.pos; for (size_t i = 0; i < ps.size(); i += 3) { cx += ps[i]; cy += ps[i + 1]; cz += ps[i + 2]; }
                  const float n = static_cast<float>(ps.size() / 3); orb.target = Vector3Transform({cx / n, cy / n, cz / n}, T); orb.dist = 60; orb.pitch = 0.4f; C.follow = false; }
          }
          L.y += 34; }
        w::note(th, L, "Points: green < 2 mm, yellow < 10 mm, red worse, magenta flagged");
        w::note(th, L, "Mouse: drag orbit, right/middle/Shift-drag pan, scroll zoom");
        w::note(th, L, "Trackpad: 2-finger scroll zoom (sideways = turn)");
        w::note(th, L, "Keys: arrows drive, F follow, R reset view, Space pause, +/- zoom");
        w::end_scroll(leftScroll, L);

        // =========================== right panel: stats, CCD, maps, floor sensors, camera, calibration
        w::Layout Rr = w::begin_scroll(rightScroll, {sw - rightW - 10, 10, rightW, sh - 20}, 12);
        {   const Stats s = A.E->stats(); const auto ft = A.E->frame_timing(); const double rps = A.E->rev_per_s(), pps = 1 / (2 * ft.tFrame);
            char b[12][120];
            std::snprintf(b[0], 120, "head  %.2f rev/s", C.spin ? rps : 0); std::snprintf(b[1], 120, "motor duty  %.0f %%", 100 * A.E->mech.duty); std::snprintf(b[2], 120, "motor  %.0f mA", A.E->mech.current * 1000);
            std::snprintf(b[3], 120, "points/s  %.0f", pps); std::snprintf(b[4], 120, "per turn  %.0f", rps > 0.1 ? pps / rps : 0); std::snprintf(b[5], 120, "dropouts  %.1f %%", 100 * s.dropout);
            std::snprintf(b[6], 120, "error RMS  %.2f mm", s.rmsErr); std::snprintf(b[7], 120, "bias  %.2f +- %.2f", s.rangeBias, s.rangeSD); std::snprintf(b[8], 120, "angle err  %.3f deg", s.angErrDeg);
            std::snprintf(b[9], 120, "dropped sat/dbl/ph %d/%d/%d", s.sat, s.multi, s.phantom);
            std::snprintf(b[10], 120, "sim %.1f s%s%s", A.E->t, A.lagging ? " (CPU-limited)" : "", C.paused ? " (paused)" : "");
            std::snprintf(b[11], 120, "%s", A.E->manualDrive ? (A.E->man.bumped > 0 && A.E->t - A.E->man.bumped < 0.3 ? "arrows - WALL!" : "driving: arrow keys") : A.E->P.explore ? A.E->ex.msg.c_str() : "parked");
            for (int i = 0; i < 11; ++i) ui::draw_text(th.sans, b[i], Rr.x + (i % 3) * (Rr.w / 3), Rr.y + (i / 3) * 18, 12.5f, ui::kText);
            ui::draw_text(th.sans, b[11], Rr.x, Rr.y + 4 * 18, 12.5f, Color{255, 176, 32, 255});
            Rr.y += 5 * 18 + 6; }
        if (CK.ran) {
            ui::draw_text(th.sans, CK.hits.empty() ? "Model check: no irregular collisions" : "Model check: irregular collisions (click one to show only it)", Rr.x, Rr.y, 12,
                          CK.hits.empty() ? Color{95, 208, 122, 255} : Color{255, 80, 80, 255}); Rr.y += 18;
            for (size_t i = 0; i < CK.hits.size() && i < 12; ++i) {
                const auto &h = CK.hits[i]; const Rectangle row{Rr.x, Rr.y, Rr.w, 34};
                const bool over = !w::g_block && CheckCollisionPointRec(GetMousePosition(), row);
                DrawRectangleRounded(row, 0.2f, 6, static_cast<int>(i) == selHit ? Color{90, 30, 30, 255} : over ? ui::kSlateH : ui::kWell);
                char b[300]; std::snprintf(b, sizeof b, "%s  x  %s", CK.names[h.a].c_str(), CK.names[h.b].c_str()); ui::draw_text(th.sans, b, row.x + 6, row.y + 2, 12, ui::kText);
                std::snprintf(b, sizeof b, "%d points inside, ~%.1f mm deep | %s", h.points, h.depth, CK.poseOf[i].c_str()); ui::draw_text(th.sans, b, row.x + 6, row.y + 18, 11, ui::kMuted);
                if (w::clicked(row)) { selHit = static_cast<int>(i) == selHit ? -1 : static_cast<int>(i);
                    if (selHit >= 0) { const auto &w0 = h.where; orb.target = Vector3Transform({w0[0], w0[1], w0[2]}, Renderer::robot_pose(v)); orb.dist = 160; A.C.follow = false; } }
                Rr.y += 38;
            }
            Rr.y += 6;
        }
        {   const Rectangle r{Rr.x, Rr.y + 16, Rr.w, 120}; DrawRectangleRounded(r, 0.04f, 6, ui::kWell);
            std::string hdr = std::string("CCD ") + A.E->S.label;
            if (A.E->lastOn) {
                const auto &f = *A.E->lastOn; const auto &d = f.det;
                if (d.hi > d.lo && !f.codes.empty()) {
                    const int lo = d.lo, hi = d.hi; auto X = [&](double i) { return r.x + 4 + static_cast<float>((i - lo) * (r.width - 8) / std::max(1, hi - lo)); };
                    auto Y = [&](double val) { return r.y + r.height - 4 - static_cast<float>(std::clamp(val, 0.0, 4095.0) / 4095.0) * (r.height - 8); };
                    for (int i = lo + 1; i <= hi; ++i) {
                        if (!f.off.empty()) DrawLineV({X(i - 1), Y(f.off[i - 1])}, {X(i), Y(f.off[i])}, Color{120, 120, 120, 255});
                        DrawLineV({X(i - 1), Y(f.codes[i - 1])}, {X(i), Y(f.codes[i])}, Color{255, 64, 64, 255});
                        if (static_cast<size_t>(i - lo) < d.diff.size()) DrawLineV({X(i - 1), Y(d.diff[i - 1 - lo] - d.base)}, {X(i), Y(d.diff[i - lo] - d.base)}, WHITE);
                    }
                    DrawLineV({r.x, Y(d.thr)}, {r.x + r.width, Y(d.thr)}, Color{136, 136, 255, 160});
                    if (d.ok) DrawLineEx({X(d.pix), r.y}, {X(d.pix), r.y + r.height}, 2, Color{48, 224, 255, 255});
                    if (f.spot.imaged) DrawLineV({X(f.spot.iC), r.y}, {X(f.spot.iC), r.y + r.height}, Color{255, 160, 48, 255});
                    char b[160]; std::snprintf(b, sizeof b, " | frame %.2f ms, pulse %.1f%%", A.E->frame_timing().tFrame * 1e3, 100 * f.laserFrac); hdr += b;
                    if (f.spot.valid) { std::snprintf(b, sizeof b, ", dot %.0f mm, %.1f nW", f.spot.d, f.spot.Pimg * 1e9); hdr += b; } else hdr += ", no dot";
                }
            }
            ui::draw_text(th.sans, hdr.c_str(), Rr.x, Rr.y, 12, ui::kMuted); Rr.y += 16 + 124;
            w::note(th, Rr, "red = laser on, grey = dark, white = difference, cyan = found, orange = true dot"); }
        {   const float ms = (Rr.w - 8) / 2; const Rectangle t{Rr.x, Rr.y + 18, ms, ms}, g{Rr.x + ms + 8, Rr.y + 18, ms, ms};
            const bool calib = A.E->scene.kind == "calib", mz = A.E->scene.maze;
            const double bx0 = (mz || calib) ? -200 : -190, by0 = mz ? -200 : calib ? -650 : -350, bx1 = mz ? 950 : calib ? 1050 : 1250, by1 = mz ? 950 : calib ? 600 : 350;
            const double sc = std::min(ms / (bx1 - bx0), ms / (by1 - by0));
            auto MX = [&](const Rectangle &rr, double x) { return rr.x + static_cast<float>((x - bx0) * sc); }; auto MY = [&](const Rectangle &rr, double y) { return rr.y + ms - static_cast<float>((y - by0) * sc); };
            DrawRectangleRec(t, ui::kWell); DrawRectangleRec(g, ui::kWell);
            BeginScissorMode(static_cast<int>(t.x), static_cast<int>(t.y), static_cast<int>(t.width), static_cast<int>(t.height));
            for (const auto &o : A.E->scene.objs) { const Color c = o.self ? Color{255, 122, 0, 90} : Color{90, 96, 106, 255};
                if (o.cyl) DrawCircleV({MX(t, o.cx), MY(t, o.cy)}, static_cast<float>(o.r * sc), c);
                else DrawRectanglePro({MX(t, o.cx), MY(t, o.cy), static_cast<float>(2 * o.hx * sc), static_cast<float>(2 * o.hy * sc)}, {static_cast<float>(o.hx * sc), static_cast<float>(o.hy * sc)}, static_cast<float>(-o.yaw / D2R), c); }
            for (const auto &p : A.E->points) DrawRectangleV({MX(t, p.x) - 1, MY(t, p.y) - 1}, {2.5f, 2.5f}, err_color(p));
            DrawCircleV({MX(t, A.E->P.mount[0]), MY(t, A.E->P.mount[1])}, 4, Color{255, 122, 0, 255});
            EndScissorMode();
            const Mapper *top = &A.MAP; { double tH = -1; for (auto &l : A.LMAPS) if (l.first > tH) { tH = l.first; top = &l.second; } }
            if (frame % 9 == 0) {
                const Mapper &M0 = A.MAP; Image im = GenImageColor(M0.W, M0.H, BLANK); const bool layered = A.LMAPS.size() > 1;
                for (int j = 0; j < M0.H; ++j) for (int i = 0; i < M0.W; ++i) {
                    const int k = j * M0.W + i; Color c;
                    if (C.mapMode == 1) { double h = 0; for (auto &l : A.LMAPS) if (l.second.lo[k] > 0.8f) h = std::max(h, l.first); if (!layered && M0.lo[k] > 0.8f) h = A.laserZ(); c = h > 0 ? hcol(h) : Color{28, 32, 38, 255}; }
                    else if (!layered) { const float vv = M0.lo[k], pr = 1 / (1 + std::exp(-vv)); const unsigned char l = static_cast<unsigned char>(255 * (1 - pr)); c = std::fabs(vv) < 0.05f ? Color{60, 64, 72, 255} : Color{l, l, l, 255}; }
                    else { bool occLow = false, freeAny = false; for (auto &l : A.LMAPS) { if (&l.second != top && l.second.lo[k] > 0.8f) occLow = true; if (l.second.lo[k] < -0.8f) freeAny = true; }
                        const float vt = top->lo[k]; c = vt > 0.8f ? Color{240, 240, 240, 255} : occLow && vt < -0.3f ? Color{255, 150, 40, 255} : occLow ? Color{200, 120, 60, 255} : freeAny ? Color{28, 32, 38, 255} : Color{60, 64, 72, 255}; }
                    ImageDrawPixel(&im, i, M0.H - 1 - j, c);
                }
                if (genHave && (genW != M0.W || genH != M0.H)) { UnloadTexture(genTex); genHave = false; }
                if (!genHave) { genTex = LoadTextureFromImage(im); genHave = true; genW = M0.W; genH = M0.H; } else UpdateTexture(genTex, im.data);
                UnloadImage(im);
            }
            int ok = 0, bad = 0, n = 0;
            if (genHave) {
                BeginScissorMode(static_cast<int>(g.x), static_cast<int>(g.y), static_cast<int>(g.width), static_cast<int>(g.height));
                DrawTexturePro(genTex, {0, 0, static_cast<float>(genW), static_cast<float>(genH)}, {MX(g, -200), MY(g, 950), static_cast<float>(1150 * sc), static_cast<float>(1150 * sc)}, {0, 0}, 0, WHITE);
                if (mz) for (const auto &e : top->walls(A.E->scene)) { ++n; const bool right = (e.state == 1 && e.truth) || (e.state == 2 && !e.truth), wrong = (e.state == 1 && !e.truth) || (e.state == 2 && e.truth);
                    ok += right; bad += wrong;
                    DrawLineEx({MX(g, e.x0), MY(g, e.y0)}, {MX(g, e.x1), MY(g, e.y1)}, e.state == 1 ? 3.0f : 1.0f, wrong ? Color{255, 48, 48, 255} : e.state == 0 ? Color{255, 255, 255, 50} : e.state == 1 ? Color{48, 208, 96, 255} : Color{80, 220, 120, 150}); }
                for (size_t k = 1; k < A.E->odo.path.size(); ++k) DrawLineV({MX(g, A.E->odo.path[k - 1][0]), MY(g, A.E->odo.path[k - 1][1])}, {MX(g, A.E->odo.path[k][0]), MY(g, A.E->odo.path[k][1])}, Color{48, 224, 255, 255});
                const auto em = A.E->est_mount(); DrawCircleV({MX(g, em[0]), MY(g, em[1])}, 4, Color{255, 122, 0, 255});
                EndScissorMode();
            }
            char hb[120]; if (mz) std::snprintf(hb, sizeof hb, "Robot's map: %d right, %d wrong, %d unknown", ok, bad, n - ok - bad); else std::snprintf(hb, sizeof hb, "Robot's map");
            ui::draw_text(th.sans, "Truth + scan points", t.x, Rr.y, 12, ui::kMuted); ui::draw_text(th.sans, hb, g.x, Rr.y, 12, ui::kMuted);
            Rr.y += 18 + ms + 6;
            { const float bw = 82;
              if (w::button(th, {Rr.x + ms + 8, Rr.y, bw, 22}, "Occupancy", C.mapMode == 0)) C.mapMode = 0;
              if (w::button(th, {Rr.x + ms + 12 + bw, Rr.y, bw, 22}, "Heights", C.mapMode == 1)) C.mapMode = 1;
              if (w::button(th, {Rr.x + ms + 16 + 2 * bw, Rr.y, bw - 10, 22}, "Save map")) {
                  nlohmann::json j; j["units"] = "mm"; j["cellRes"] = A.MAP.res; for (auto &l : A.LMAPS) j["layers"].push_back(l.first);
                  for (const auto &e : top->walls(A.E->scene)) j["mazeEdges"].push_back({{"x0", e.x0}, {"y0", e.y0}, {"x1", e.x1}, {"y1", e.y1}, {"state", e.state == 1 ? "wall" : e.state == 2 ? "open" : "unknown"}});
                  std::ofstream(A.R.dir + "/map.json") << j.dump(1); status = "map saved to " + A.R.dir + "/map.json"; } }
            Rr.y += 30; }
        {   ui::draw_text(th.sans, "Floor sensors: 16 x QRE1113 (bar = IR, strip = true floor), 4 x TCS34725", Rr.x, Rr.y, 12, ui::kMuted); Rr.y += 18;
            const Rectangle r{Rr.x, Rr.y, Rr.w * 0.55f, 90}; DrawRectangleRec(r, ui::kWell); const int n = static_cast<int>(A.FS.qre.size());
            for (int i = 0; i < n; ++i) { const float bw = (r.width - 8) / n, x = r.x + 4 + i * bw, h = static_cast<float>(A.FS.qre[i] / 4095.0) * (r.height - 20);
                DrawRectangleV({x, r.y + r.height - 14 - h}, {bw - 3, h}, Color{106, 160, 255, 255}); const auto &mm = mat(A.FS.qreTruth[i]); DrawRectangleV({x, r.y + r.height - 10}, {bw - 3, 7}, ColorFromNormalized({mm.r, mm.g, mm.b, 1})); }
            if (A.lineCal && n > 1) if (const auto e = A.lineCal->est(A.FS.qre)) { const double y0 = A.qre.front().y, y1 = A.qre.back().y, bw = (r.width - 8) / n;
                const float x = r.x + 4 + static_cast<float>((*e - y0) / (y1 - y0) * (r.width - 8 - bw) + bw / 2);
                DrawLineEx({x, r.y}, {x, r.y + r.height - 12}, 3, Color{255, 64, 64, 255}); char b[48]; std::snprintf(b, sizeof b, "line %.1f mm", *e); ui::draw_text(th.sans, b, r.x + 6, r.y + 4, 12, WHITE); }
            for (size_t i = 0; i < A.FS.tcs.size(); ++i) {
                const auto &c = A.FS.tcs[i]; const float bx = r.x + r.width + 8 + (i % 2) * ((Rr.w - r.width - 8) / 2), by = r.y + (i / 2) * 46;
                const int mxv = std::max({c[0], c[1], c[2], 1}); DrawRectangleRounded({bx, by + 2, 14, 14}, 0.3f, 4, Color{static_cast<unsigned char>(255 * c[0] / mxv), static_cast<unsigned char>(255 * c[1] / mxv), static_cast<unsigned char>(255 * c[2] / mxv), 255});
                char b[96]; std::snprintf(b, sizeof b, "TCS %zu  C %d", i + 1, c[3]); ui::draw_text(th.sans, b, bx + 18, by + 2, 12, ui::kText);
                const std::string truth = tname(A.FS.tcsTruth[i]);
                if (i < A.colCal.size()) { const std::string lab = colour_classify(A.colCal[i], c); std::snprintf(b, sizeof b, "%s (true %s)", lab.c_str(), truth.c_str()); ui::draw_text(th.sans, b, bx, by + 22, 12, lab == truth ? Color{95, 208, 122, 255} : Color{255, 80, 80, 255}); }
                else { std::snprintf(b, sizeof b, "R%d G%d B%d (%s)", c[0], c[1], c[2], truth.c_str()); ui::draw_text(th.sans, b, bx, by + 22, 11, ui::kMuted); }
            }
            Rr.y += 98; }
        {   ui::draw_text(th.sans, "OV2640 front camera (tilt: View > Camera tilt)", Rr.x, Rr.y, 12, ui::kMuted); Rr.y += 18;
            const Rectangle dst{Rr.x, Rr.y, 240, 180}; DrawTexturePro(camRT.texture, {0, 0, static_cast<float>(camW), -static_cast<float>(camH)}, dst, {0, 0}, 0, WHITE);
            std::string info = A.camCal.empty() ? "run the calibration to learn the piece colours" : "";
            if (!A.camCal.empty() && camHave) {
                std::map<std::string, std::pair<int, double>> cnt;
                for (int y = 0; y < camH; ++y) for (int x = 0; x < camW; ++x) { const Color c = GetImageColor(camImg, x, y); const auto f = cam_feat(c.r, c.g, c.b); std::string best; double bd = 0.06;
                    for (const char *k : {"green cube", "blue cylinder"}) if (A.camCal.count(k)) { const auto &cc = A.camCal[k]; const double d = std::sqrt(std::pow(f[0] - cc[0], 2) + std::pow(f[1] - cc[1], 2) + std::pow(0.4 * (f[2] - cc[2]), 2)); if (d < bd) { bd = d; best = k; } }
                    if (!best.empty()) { cnt[best].first++; cnt[best].second += x; if ((x + y) % 3 == 0) DrawRectangleV({dst.x + x * 1.5f, dst.y + y * 1.5f}, {1.5f, 1.5f}, best == "green cube" ? Color{80, 255, 80, 200} : Color{255, 255, 255, 200}); } }
                for (auto &[k, v2] : cnt) if (v2.first > 25) { char b[96]; const double bxp = v2.second / v2.first, bearing = -((bxp / camW) * 2 - 1) * A.R.camHfov / 2; std::snprintf(b, sizeof b, "%s, bearing %.1f deg (%d px)\n", k.c_str(), bearing, v2.first); info += b; }
                if (info.empty()) info = "no piece in view";
            }
            ui::draw_text(th.sans, info.c_str(), Rr.x + 250, Rr.y, 12, ui::kText); Rr.y += 188; }
        if (!A.calResult.empty()) { ui::draw_text(th.sans, "Calibration results", Rr.x, Rr.y, 12, ui::kMuted); Rr.y += 18; ui::draw_text(th.sans, A.calResult.c_str(), Rr.x, Rr.y, 12, ui::kText); Rr.y += 92; }
        w::end_scroll(rightScroll, Rr);

        // status bar
        const float bw = sw - panelW - rightW - 60;
        DrawRectangleRounded({panelW + 30, sh - 42, bw, 32}, 0.3f, 8, ColorAlpha(ui::kCard, 0.85f));
        char sb[300]; std::snprintf(sb, sizeof sb, "%s   |   %d fps", status.c_str(), GetFPS());
        BeginScissorMode(static_cast<int>(panelW + 30), static_cast<int>(sh - 42), static_cast<int>(bw), 32);
        ui::draw_text(th.sans, sb, panelW + 44, sh - 34, 14, ui::kText); EndScissorMode();
        w::end_frame(th);
        EndDrawing();

        if (reb) { const bool keepPause = C.paused; A.rebuild(); C.paused = keepPause; }
        ++frame;
        if (!shot.empty() && frame >= shotFrames) { Image img = LoadImageFromScreen(); ExportImage(img, shot.c_str()); UnloadImage(img); break; }
    }
    if (camHave) UnloadImage(camImg);
    if (genHave) UnloadTexture(genTex);
    UnloadRenderTexture(camRT); gfx.unload(); th.unload(); CloseWindow();
    return 0;
}

// World (mm, z up): oriented boxes, vertical cylinders, coloured floor patches, materials with their optical data.
// C++ port of makeScene / MATERIALS / CALIB_STATIONS from cad/sim/sim_engine.js (keep the two in step).
module;

#include <cmath>
#include <string>
#include <vector>

export module perabots.sim.scene;

export namespace perabots::sim {

struct Mat {                 // diffuse albedo at 650 nm, specular share + lobe; TCS bands R G B + IR 940 nm; drawing colour
    const char *key, *label; double rho, ks, n; double spec[4]; float r, g, b;
};
inline const Mat kMats[] = {
    {"white", "white matte paint", 0.85, 0.0, 1, {0.85, 0.85, 0.82, 0.88}, 0.91f, 0.91f, 0.88f},
    {"green", "green piece", 0.09, 0.02, 60, {0.09, 0.48, 0.15, 0.55}, 0.13f, 0.63f, 0.25f},
    {"greenFloor", "green floor region", 0.08, 0.01, 10, {0.08, 0.42, 0.14, 0.50}, 0.12f, 0.54f, 0.24f},
    {"redFloor", "red floor region", 0.62, 0.01, 10, {0.62, 0.08, 0.07, 0.74}, 0.77f, 0.16f, 0.13f},
    {"whiteFloor", "white floor", 0.85, 0.01, 10, {0.85, 0.85, 0.82, 0.88}, 0.90f, 0.90f, 0.87f},
    {"blackTape", "black line (vinyl tape)", 0.05, 0.04, 40, {0.04, 0.04, 0.045, 0.08}, 0.07f, 0.07f, 0.08f},
    {"mdf", "raw MDF / wood", 0.45, 0.01, 20, {0.48, 0.36, 0.22, 0.62}, 0.69f, 0.54f, 0.35f},
    {"glossy", "glossy white", 0.75, 0.06, 400, {0.78, 0.78, 0.76, 0.80}, 0.96f, 0.96f, 0.96f},
    {"black", "black matte", 0.05, 0.02, 30, {0.05, 0.05, 0.05, 0.06}, 0.13f, 0.13f, 0.13f},
    {"red", "red piece", 0.70, 0.02, 60, {0.68, 0.09, 0.08, 0.78}, 0.82f, 0.13f, 0.13f},
    {"blue", "blue piece", 0.06, 0.03, 60, {0.06, 0.14, 0.55, 0.45}, 0.13f, 0.31f, 0.82f},
    {"floorBlack", "black arena floor", 0.06, 0.01, 10, {0.06, 0.06, 0.07, 0.07}, 0.13f, 0.14f, 0.16f},
    {"table", "grey table", 0.30, 0.01, 10, {0.30, 0.30, 0.31, 0.35}, 0.54f, 0.56f, 0.59f},
};
inline const Mat &mat(const std::string &k) {
    for (const auto &m : kMats) if (k == m.key) return m;
    return kMats[0];
}

struct Obj { bool cyl = false, self = false; double cx = 0, cy = 0, hx = 0, hy = 0, r = 0, z0 = 0, z1 = 0, yaw = 0; std::string mat, name; };
struct Patch { double cx, cy, hx, hy; std::string mat; };
struct Target { std::string name; double d, nx, ny; };
struct Station {
    std::string id, label; double pose[3]{};
    bool sweep = false; double sweepFrom = 0, sweepTo = 0, sweepT = 0;
    std::vector<Patch> patches; std::vector<Obj> objs; std::vector<Target> targets;
};
struct SceneOpts { std::string wallMat = "white", floorMat; double dist = -1, angle = 0; };
struct Scene {
    std::string kind, floorMat = "table";
    std::vector<Obj> objs; std::vector<Patch> patches;
    bool maze = false; int mazeN = 4; double pitch = 250, mx0 = -125, my0 = -125;
};

inline Obj obb(double cx, double cy, double z0, double z1, double hx, double hy, double yawDeg, const std::string &m, const std::string &name) {
    Obj o; o.cx = cx; o.cy = cy; o.z0 = z0; o.z1 = z1; o.hx = hx; o.hy = hy; o.yaw = yawDeg * M_PI / 180.0; o.mat = m; o.name = name; return o;
}
inline Obj cylinder(double cx, double cy, double r, double z0, double z1, const std::string &m, const std::string &name) {
    Obj o; o.cyl = true; o.cx = cx; o.cy = cy; o.r = r; o.z0 = z0; o.z1 = z1; o.mat = m; o.name = name; return o;
}

// calibration floor: stations laid out on the black arena floor (pose = where the robot parks: spin axis x, y, yaw deg)
inline std::vector<Station> calib_stations() {
    std::vector<Station> S(8);
    S[0] = {"green", "Floor colour: green region", {-26, 0, 0}}; S[0].patches = {{0, 0, 125, 125, "greenFloor"}};
    S[1] = {"red", "Floor colour: red region", {274, 0, 0}};     S[1].patches = {{300, 0, 125, 125, "redFloor"}};
    S[2] = {"white", "Floor colour: white reference", {574, 0, 0}}; S[2].patches = {{600, 0, 125, 125, "whiteFloor"}};
    S[3] = {"black", "Floor colour: black arena floor", {874, 0, 0}};
    S[4] = {"line", "Black line on white (sweep across it)", {-41, 400, 0}}; S[4].sweep = true; S[4].sweepFrom = -45; S[4].sweepTo = 45; S[4].sweepT = 4;
    S[4].patches = {{0, 400, 150, 125, "whiteFloor"}, {0, 400, 150, 10, "blackTape"}};       // line 20 mm wide (ASSUMED: set from the rulebook)
    S[5] = {"front", "Pieces in front (camera + LiDAR)", {300, 400, 0}}; S[5].patches = {{450, 400, 120, 120, "whiteFloor"}};
    S[5].objs = {obb(470, 440, 0, 50, 25, 25, 0, "green", "green cube 50"), cylinder(470, 360, 25, 0, 50, "blue", "blue cylinder 50")};
    S[6] = {"onregion", "Pieces standing on the colour regions", {650, 400, 0}};
    S[6].patches = {{870, 460, 60, 60, "greenFloor"}, {870, 340, 60, 60, "redFloor"}};
    S[6].objs = {obb(870, 340, 0, 50, 25, 25, 0, "green", "green cube on red"), cylinder(870, 460, 25, 0, 50, "blue", "blue cylinder on green")};
    S[7] = {"jig", "LiDAR range jig (boards at 100 / 200 / 400 mm)", {300, -450, 0}};
    S[7].objs = {obb(406, -450, 0, 100, 6, 60, 0, "white", "jig board 100 mm"), obb(300, -244, 0, 100, 60, 6, 0, "white", "jig board 200 mm"),
                 obb(-106, -450, 0, 100, 6, 60, 0, "white", "jig board 400 mm")};
    S[7].targets = {{"jig board 100 mm", 100, -1, 0}, {"jig board 200 mm", 200, 0, -1}, {"jig board 400 mm", 400, 1, 0}};
    return S;
}

Scene make_scene(const std::string &kind, const SceneOpts &o = {}) {
    Scene S; S.kind = kind;
    const double T = 12, H = 100; const std::string wm = o.wallMat;
    S.floorMat = o.floorMat.empty() ? "table" : o.floorMat;
    if (kind == "bench") {
        const double d = o.dist >= 0 ? o.dist : 200, a = o.angle, ar = a * M_PI / 180;
        S.objs.push_back(obb(d + T / 2 * std::cos(ar), T / 2 * std::sin(ar), 0, 200, T / 2, 400, a, wm, "test wall"));
    } else if (kind == "box") {
        const double x0 = -150, x1 = 290, y0 = -110, y1 = 210;
        S.objs = {obb(x0 - T / 2, (y0 + y1) / 2, 0, H, T / 2, (y1 - y0) / 2 + T, 0, wm, "box wall back"),
                  obb(x1 + T / 2, (y0 + y1) / 2, 0, H, T / 2, (y1 - y0) / 2 + T, 0, wm, "box wall front"),
                  obb((x0 + x1) / 2, y0 - T / 2, 0, H, (x1 - x0) / 2 + T, T / 2, 0, wm, "box wall right"),
                  obb((x0 + x1) / 2, y1 + T / 2, 0, H, (x1 - x0) / 2 + T, T / 2, 0, wm, "box wall left")};
        if (o.floorMat.empty()) S.floorMat = "floorBlack";
    } else if (kind == "calib") {
        if (o.floorMat.empty()) S.floorMat = "floorBlack";
        for (const auto &st : calib_stations()) { for (const auto &ob : st.objs) S.objs.push_back(ob); for (const auto &p : st.patches) S.patches.push_back(p); }
    } else if (kind == "corner") {
        const double d = o.dist >= 0 ? o.dist : 150;
        S.objs = {obb(d + T / 2, 0, 0, H, T / 2, 300, 0, wm, "wall A"), obb(0, d + T / 2, 0, H, 300, T / 2, 0, wm, "wall B")};
    } else if (kind == "maze") {             // 4 x 4 cells, 250 mm pitch, wall centre lines at +-125 round each cell centre
        if (o.floorMat.empty()) S.floorMat = "floorBlack";
        S.maze = true;
        const double P = 250, e = 125;
        auto W = [&](double x0, double y0, double x1, double y1) {
            S.objs.push_back(obb((x0 + x1) / 2, (y0 + y1) / 2, 0, H, std::fabs(x1 - x0) / 2 + T / 2, std::fabs(y1 - y0) / 2 + T / 2, 0, wm, "maze wall"));
        };
        W(-e, -e, 3 * P + e, -e); W(-e, 3 * P - e + P, 3 * P + e, 3 * P - e + P);
        W(-e, -e, -e, 4 * P - e); W(3 * P + e, -e, 3 * P + e, 4 * P - e);
        W(e, e, e, P + e); W(-e, P + e, e, P + e); W(P + e, P + e, 2 * P + e, P + e); W(P + e, P + e, P + e, 3 * P + e);   // doorway x 125..375
        W(2 * P + e, -e + P, 2 * P + e, 2 * P + e); W(e, 2 * P + e, P + e, 2 * P + e); W(2 * P + e, 3 * P + e, 3 * P + e, 3 * P + e);
        S.objs.push_back(obb(180, 175, 0, 50, 25, 25, 20, "green", "green cube 50"));
        S.objs.push_back(cylinder(60, 160, 25, 0, 50, "blue", "blue cylinder 50"));
    }
    return S;
}

std::string floor_at(const Scene &S, double x, double y) {
    for (int i = static_cast<int>(S.patches.size()) - 1; i >= 0; --i) {
        const auto &p = S.patches[i];
        if (std::fabs(x - p.cx) <= p.hx && std::fabs(y - p.cy) <= p.hy) return p.mat;
    }
    return S.floorMat;
}

} // namespace perabots::sim

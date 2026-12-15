// LiDAR + floor-sensor physics engine: C++ port of cad/sim/sim_engine.js (same models, same ASSUMED constants).
// Mechanics (N20 + gear train + PI speed loop + hall index), optics/radiometry (laser, BRDF, lens, cylindrical lens, window ring
// refraction + Fresnel + haze ghost), TCD1201D CCD + AFE + ADC, firmware (dot finding, auto exposure, phantom checks, pixel ->
// point, window-aware jig calibration), mapper + Dijkstra exploring, exact robot-vs-world collision, QRE1113 / TCS34725.
module;

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

export module perabots.sim.engine;

import perabots.sim.scene;

export namespace perabots::sim {

constexpr double TAU = 2 * M_PI, D2R = M_PI / 180;
using V3 = std::array<double, 3>;
inline V3 add(V3 a, V3 b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline V3 sub(V3 a, V3 b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline V3 mul(V3 a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
inline double dot(V3 a, V3 b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline double len(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 norm(V3 a) { const double l = len(a); return l > 0 ? mul(a, 1 / l) : a; }
inline V3 cross(V3 a, V3 b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }

struct Rng {                                    // xorshift32 + Box-Muller, same generator as the JS engine
    uint32_t s; bool has = false; double spare = 0;
    explicit Rng(uint32_t seed) : s(seed ? seed : 1) {}
    double u() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s + 0.5) / 4294967296.0; }
    double n() { if (has) { has = false; return spare; } const double a = u(), b = u(), r = std::sqrt(-2 * std::log(a)); spare = r * std::sin(TAU * b); has = true; return r * std::cos(TAU * b); }
};
inline double erf_(double x) { const double t = 1 / (1 + 0.3275911 * std::fabs(x)); const double y = 1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * std::exp(-x * x); return x >= 0 ? y : -y; }
inline double Phi(double x) { return 0.5 * (1 + erf_(x / M_SQRT2)); }

// ---------------------------------------------------------------- part data (ASSUMED values as in the JS engine)
struct SensorSpec { const char *key, *label; int nPix; double pitch, pixH; int i0; double clockHz; int dummy; double Re, vsat, fullWell, readNoise, darkV, darkRefS, dsnu, prnu; bool shutter; double afeGain; bool bloom; };
inline const SensorSpec kSensors[] = {
    {"TCD1201D", "Toshiba TCD1201D (2048 px CCD)", 2048, 0.014, 0.200, 1024, 2.0e6, 64, 60, 1.0, 3.0e5, 0.8e-3, 2e-3, 0.01, 0.5e-3, 0.05, false, 3.0, true},
    {"TSL1401CL", "ams TSL1401CL (128 px)", 128, 0.0635, 0.0555, 64, 8.0e6, 18, 35, 2.8, 1.2e6, 1.0e-3, 1e-3, 0.01, 1e-3, 0.04, true, 1.1, false},
};
struct MotorSpec { const char *key, *label; double rpm6, stallKgcm, gear; int enc; };
inline const MotorSpec kMotors[] = {
    {"n20_50", "GA12-N20 50:1 + Hall encoder", 600, 0.55, 50, 7}, {"n20_30", "GA12-N20 30:1 + Hall encoder", 1000, 0.35, 30, 7},
    {"n20_20", "GA12-N20 20:1 + Hall encoder", 1500, 0.25, 20, 7}};
struct BeltSpec { const char *key, *label; double k, c, Fmax; bool teeth; double backlash, te, runout; int nTeeth; };
inline const BeltSpec kBelts[] = {
    {"gear", "printed spur gears m1 (PETG)", 1.0e6, 15, 1e9, true, 0.15e-3, 0.02e-3, 0.05e-3, 40},
    {"gt2", "GT2 6 mm timing belt", 2.4e4, 6.0, 60, true, 0, 0, 0, 0},
    {"oring", "1.5 mm O-ring belt (friction)", 118, 0.25, 8.0, false, 0, 0, 0, 0}};
struct FilterSpec { const char *key, *label; double tLaser, led, sun, bulb; };
inline const FilterSpec kFilters[] = {{"acrylic", "red acrylic 1 mm", 0.85, 0.22, 0.42, 0.55}, {"bandpass", "650/10 nm bandpass", 0.60, 0.012, 0.010, 0.012},
                                      {"none", "no filter", 1.0, 0.6, 0.75, 0.85}};
struct LightSpec { const char *key, *label; double lux, wPerLux, flicker; const char *band; };
inline const LightSpec kLights[] = {{"dark", "dark room", 0, 0, 0, "led"}, {"led", "LED room light", 500, 1 / 300.0, 0.25, "led"},
                                    {"bright", "bright hall (LED)", 1500, 1 / 300.0, 0.15, "led"}, {"bulb", "incandescent", 400, 1 / 15.0, 0.12, "bulb"},
                                    {"sun", "sunlight through a window", 20000, 1 / 93.0, 0, "sun"}};
inline const char *kAngleSources[][2] = {{"motorEnc", "motor encoder + index"}, {"index", "index pulse only"}, {"ring", "slotted ring + opto"}};
struct Laser { double lambda = 650e-9, waist = 0.6, divergence = 0.5e-3; };

template <class T, size_t N> const T &spec(const T (&arr)[N], const std::string &k) { for (const auto &a : arr) if (k == a.key) return a; return arr[0]; }

// ---------------------------------------------------------------- geometry + options
struct Geo { V3 laserO{}, laserDir{1, 0, 0}, lensC{}, camAxis{}, camY{}; double f = 8, focus = 200, lensD = 4, imgR = 4, slitH = 2, optZ = 50, J = 5.6e-5, sensorShift = 0; };
struct Tol { double baseline = 0, laserYawDeg = 0, lensF = 0, sensorShift = 0, laserZ = 0; };
struct BodyPart { bool cyl = false; double cx = 0, cy = 0, hx = 0, hy = 0, r = 0, z0 = 0, z1 = 0; std::string name; };
struct Window { bool on = false; double ri = 42, ro = 45, z0 = 54, z1 = 90, n = 1.49, alpha = 1e-4, haze = 0.005, gate = 52; };
struct FloorSensorDef { double x, y, h; };

struct Opts {
    std::string sensor = "TCD1201D", filter = "acrylic", light = "led", scene = "maze", pattern = "onoff", motor = "n20_50", belt = "gear", angleSource = "motorEnc";
    SceneOpts sceneOpts; double lux = -1, laserP = 1e-3; double mount[3] = {0, 0, 10}, mountYaw = 0;
    bool spin = true; double revPerS = 3, manualAngle = 0, tempC = 30, ratio = 2, aeTarget = 0.55; bool autoExposure = true, calibrated = false;
    Tol tol; bool explore = false; double driveSpeed = 120, turnRate = 120, driveDelay = 2; bool odoDrift = false;
    bool robotBody = true; std::vector<BodyPart> body; double headR = 46; int casters = 2; Window window;
    bool cylLens = false; double cylEff = 0.5, cylAmb = 2.0; bool ambOnce = false; int ambStep = 0; bool roiReadout = false; double dtMech = 20e-6;
    int subSamples = 3; uint32_t seed = 7; double roiMM = 3.7; int adcBits = 12; double adcVref = 3.3, adcNoiseLSB = 1.2; bool adcDNL = false;
    double adcRate = 4e6, clockHz = 0; bool rejectFlagged = true; double minPeak = 150;
};

// ---------------------------------------------------------------- ray tracing helpers
struct Hit { double t = 0; V3 p{}, n{}; std::string mat; const Obj *obj = nullptr; bool floor = false; };
inline std::optional<Hit> intersect(const Scene &S, V3 o, V3 d, double tMax = 5000) {
    std::optional<Hit> best; double bt = tMax;
    for (const auto &ob : S.objs) {
        if (!ob.cyl) {
            const double c = std::cos(-ob.yaw), s = std::sin(-ob.yaw), ox = o[0] - ob.cx, oy = o[1] - ob.cy;
            const V3 lo{c * ox - s * oy, s * ox + c * oy, o[2]}, ld{c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]};
            const V3 mn{-ob.hx, -ob.hy, ob.z0}, mx{ob.hx, ob.hy, ob.z1};
            double t0 = -1e300, t1 = 1e300; int ax = -1; double sg = 0; bool miss = false;
            for (int k = 0; k < 3; ++k) {
                if (std::fabs(ld[k]) < 1e-12) { if (lo[k] < mn[k] || lo[k] > mx[k]) { miss = true; break; } continue; }
                double ta = (mn[k] - lo[k]) / ld[k], tb = (mx[k] - lo[k]) / ld[k], sgn = -1;
                if (ta > tb) { std::swap(ta, tb); sgn = 1; }
                if (ta > t0) { t0 = ta; ax = k; sg = sgn; }
                if (tb < t1) t1 = tb;
            }
            if (!miss && ax >= 0 && t0 < t1 && t0 > 1e-6 && t0 < bt) {
                V3 nl{0, 0, 0}; nl[ax] = sg; const double cw = std::cos(ob.yaw), sw = std::sin(ob.yaw);
                bt = t0; best = Hit{t0, {}, {cw * nl[0] - sw * nl[1], sw * nl[0] + cw * nl[1], nl[2]}, ob.mat, &ob, false};
            }
        } else {
            const double ox = o[0] - ob.cx, oy = o[1] - ob.cy, A = d[0] * d[0] + d[1] * d[1], B = 2 * (ox * d[0] + oy * d[1]), C = ox * ox + oy * oy - ob.r * ob.r, disc = B * B - 4 * A * C;
            if (A > 1e-12 && disc > 0) {
                const double t = (-B - std::sqrt(disc)) / (2 * A), z = o[2] + t * d[2];
                if (t > 1e-6 && t < bt && z >= ob.z0 && z <= ob.z1) { bt = t; best = Hit{t, {}, norm({ox + t * d[0], oy + t * d[1], 0}), ob.mat, &ob, false}; }
            }
        }
    }
    if (d[2] < -1e-9) { const double t = -o[2] / d[2]; if (t > 1e-6 && t < bt) { bt = t; best = Hit{t, {}, {0, 0, 1}, S.floorMat, nullptr, true}; } }
    if (best) best->p = add(o, mul(d, best->t));
    return best;
}
inline double brdf(const Mat &m, V3 n, V3 wi, V3 wo) {
    double f = m.rho / M_PI;
    if (m.ks > 0) { const V3 r = sub(mul(n, 2 * dot(n, wi)), wi); const double c = std::max(0.0, dot(r, wo)); f += m.ks * (m.n + 2) / TAU * std::pow(c, m.n); }
    return f;
}
inline bool inside_scene(const Scene &S, double x, double y, double z) {
    for (const auto &ob : S.objs) {
        if (ob.self || z < ob.z0 || z > ob.z1) continue;
        if (!ob.cyl) { const double c = std::cos(-ob.yaw), s = std::sin(-ob.yaw), dx = x - ob.cx, dy = y - ob.cy; if (std::fabs(c * dx - s * dy) <= ob.hx && std::fabs(s * dx + c * dy) <= ob.hy) return true; }
        else if (std::hypot(x - ob.cx, y - ob.cy) <= ob.r) return true;
    }
    return false;
}
inline double surface_dist(const Scene &S, double x, double y, double z) {
    double best = 1e9;
    for (const auto &ob : S.objs) {
        if (ob.self || z < ob.z0 - 3 || z > ob.z1 + 3) continue;
        if (!ob.cyl) {
            const double c = std::cos(-ob.yaw), s = std::sin(-ob.yaw), dx = x - ob.cx, dy = y - ob.cy;
            const double lx = std::fabs(c * dx - s * dy) - ob.hx, ly = std::fabs(s * dx + c * dy) - ob.hy;
            best = std::min(best, (lx <= 0 && ly <= 0) ? -std::max(lx, ly) : std::hypot(std::max(lx, 0.0), std::max(ly, 0.0)));
        } else best = std::min(best, std::fabs(std::hypot(x - ob.cx, y - ob.cy) - ob.r));
    }
    return best;
}
// window ring (clear acrylic tube) optics
inline double fresnelR(double ci, double ct, double n1, double n2) { const double rs = (n1 * ci - n2 * ct) / (n1 * ci + n2 * ct), rp = (n1 * ct - n2 * ci) / (n1 * ct + n2 * ci); return 0.5 * (rs * rs + rp * rp); }
inline bool refract(V3 d, V3 nrm, double n1, double n2, V3 &out, double &R) {
    const double eta = n1 / n2, ci = -dot(d, nrm), k = 1 - eta * eta * (1 - ci * ci);
    if (k < 0) return false;
    const double ct = std::sqrt(k); out = norm(add(mul(d, eta), mul(nrm, eta * ci - ct))); R = fresnelR(ci, ct, n1, n2); return true;
}
inline std::optional<double> cyl_hit(V3 o, V3 d, double cx, double cy, double r, bool far) {
    const double ox = o[0] - cx, oy = o[1] - cy, a = d[0] * d[0] + d[1] * d[1];
    if (a < 1e-12) return {};
    const double b = 2 * (ox * d[0] + oy * d[1]), cc = ox * ox + oy * oy - r * r, disc = b * b - 4 * a * cc;
    if (disc < 0) return {};
    const double sq = std::sqrt(disc), t1 = (-b - sq) / (2 * a), t2 = (-b + sq) / (2 * a), t = far ? t2 : (t1 > 1e-6 ? t1 : t2);
    if (t > 1e-6) return t;
    return {};
}
struct ShellTrace { V3 p, d, pIn; double T; };
inline std::optional<ShellTrace> trace_shell(V3 o, V3 d, const Window &W, double z0, double z1, double cx, double cy, bool out) {
    const double r1 = out ? W.ri : W.ro, r2 = out ? W.ro : W.ri;
    const auto t1 = cyl_hit(o, d, cx, cy, r1, out); if (!t1) return {};
    const V3 p1 = add(o, mul(d, *t1)); if (p1[2] < z0 || p1[2] > z1) return {};
    V3 rad1 = norm({p1[0] - cx, p1[1] - cy, 0}), n1v = out ? mul(rad1, -1) : rad1, a; double Ra;
    if (!refract(d, n1v, 1, W.n, a, Ra)) return ShellTrace{p1, d, p1, 0};
    const auto t2 = cyl_hit(p1, a, cx, cy, r2, out); if (!t2) return ShellTrace{p1, d, p1, 0};
    const V3 p2 = add(p1, mul(a, *t2)), rad2 = norm({p2[0] - cx, p2[1] - cy, 0}), n2v = out ? mul(rad2, -1) : rad2; V3 b; double Rb;
    if (!refract(a, n2v, W.n, 1, b, Rb)) return ShellTrace{p2, d, p1, 0};
    return ShellTrace{p2, b, p1, (1 - Ra) * (1 - Rb) * std::exp(-W.alpha * *t2)};
}

// ---------------------------------------------------------------- occupancy mapper (log odds) + maze edge extraction
struct Edge { double x0, y0, x1, y1; int state; bool truth; };   // state 0 unknown, 1 wall, 2 open
class Mapper {
public:
    double x0 = -200, y0 = -200, res = 10; int W = 0, H = 0; std::vector<float> lo;
    Mapper() { W = static_cast<int>(std::ceil((950 - x0) / res)); H = static_cast<int>(std::ceil((950 - y0) / res)); lo.assign(W * H, 0); }
    int idx(double x, double y) const { const int i = static_cast<int>(std::floor((x - x0) / res)), j = static_cast<int>(std::floor((y - y0) / res)); return (i < 0 || j < 0 || i >= W || j >= H) ? -1 : j * W + i; }
    void add(double ox, double oy, double px, double py) {
        const double L = std::hypot(px - ox, py - oy); const int n = std::max(1, static_cast<int>(std::floor(L / (res * 0.7))));
        for (int k = 0; k < n - 1; ++k) { const double f = static_cast<double>(k) / n; const int id = idx(ox + (px - ox) * f, oy + (py - oy) * f);
            if (id >= 0 && L * (1 - f) > res * 1.5) lo[id] = std::max(-4.0f, lo[id] + static_cast<float>(lo[id] > 1.0f ? 0.15 * -0.35 : -0.35)); }
        const int id = idx(px, py); if (id >= 0) lo[id] = std::min(4.0f, lo[id] + 0.9f);
    }
    float at(double x, double y) const { const int id = idx(x, y); return id < 0 ? 0 : lo[id]; }
    void clear() { std::fill(lo.begin(), lo.end(), 0.0f); }
    std::vector<Edge> walls(const Scene &S) const {
        std::vector<Edge> out; if (!S.maze) return out;
        for (int k = 0; k <= S.mazeN; ++k) for (int c = 0; c < S.mazeN; ++c) for (int vert = 1; vert >= 0; --vert) {
            const double a = S.mx0 + k * S.pitch, b0 = S.my0 + c * S.pitch;
            double ex0, ey0, ex1, ey1;
            if (vert) { ex0 = a; ey0 = b0; ex1 = a; ey1 = b0 + S.pitch; } else { ex0 = b0 - S.my0 + S.mx0; ey0 = S.my0 + k * S.pitch; ex1 = ex0 + S.pitch; ey1 = ey0; }
            int occ = 0, fr = 0; const int N = 16;
            for (int q = 1; q <= N; ++q) {
                const double f = 0.12 + 0.76 * (q - 0.5) / N, x = ex0 + (ex1 - ex0) * f, y = ey0 + (ey1 - ey0) * f;
                double best = -9, worst = 9;
                for (int dd = -12; dd <= 12; dd += 6) { const double v = vert ? at(x + dd, y) : at(x, y + dd); best = std::max(best, v); worst = std::min(worst, v); }
                if (best > 1.0) ++occ; else if (worst < -1.0 && best < 0.2) ++fr;
            }
            const int st = static_cast<double>(occ) / N > 0.35 ? 1 : static_cast<double>(fr) / N > 0.5 ? 2 : 0;
            out.push_back({ex0, ey0, ex1, ey1, st, inside_scene(S, (ex0 + ex1) / 2, (ey0 + ey1) / 2, 50)});
        }
        return out;
    }
};

// ---------------------------------------------------------------- frames, points, stats
struct Dot { double peak = 0, thr = 0, mad = 0, base = 0, pix = 0; int lo = 0, hi = 0, width = 0; bool ok = false, sat = false, multi = false, phantom = false; std::vector<float> diff; };
struct Spot { bool valid = false, imaged = false; V3 p{}, n{}, ld{}; double d = 0, w = 0, Pimg = 0, blurC = 0, sig = 0, iC = 0; const Mat *mat = nullptr; };
struct Frame { bool laserOn = false; std::vector<uint16_t> codes; std::vector<float> off; Dot det; double laserFrac = 1; Spot spot; };
struct Point { int layer = 0; double beamH = 0, x = 0, y = 0, z = 0, ox = 0, oy = 0, range = 0, pix = 0, err = -1, rangeErr = 0, t = 0; int width = 0; bool sat = false, multi = false; };
struct Stats { int frames = 0, attempts = 0, points = 0, sat = 0, multi = 0, phantom = 0; double dropout = 0, rmsErr = 0, maxErr = 0, rangeBias = 0, rangeSD = 0, angErrDeg = 0; };
struct FloorReading { std::vector<int> qre; std::vector<std::string> qreTruth; std::vector<std::array<int, 4>> tcs; std::vector<std::string> tcsTruth; };

// ---------------------------------------------------------------- the engine
class Engine {
public:
    Opts P; Geo G0, G; Scene scene; SensorSpec S; Laser LZ; Window WIN;
    double t = 0; Mapper own; std::vector<Point> points;
    struct Mech { double ke, R, Vs = 5, Jm, fm, bm = 2e-6, rh = 20e-3, rm, kb, cb, Fmax, Jh, fh = 1.2e-3, bh = 1e-6, ripple = 0.25;
                  double thm = 0, wm = 0, thh = 0, wh = 0, duty = 0, I = 0, current = 0; bool slip = false;
                  double idxAngle = -3 * D2R, idxJitter = 0.05 * D2R; std::optional<double> lastIdx, period; int revs = 0, nextIdxRev = 0;
                  double kp = 0.04, ki = 0.25, integ = 0.5; long encCount = 0, encPerRev = 0; std::optional<long> encAtIdx, encPerHeadRev; double thmMid = 0; } mech;
    struct Odo { double ex = 0, ey = 0, eyaw = 0; bool hasLast = false; double lx = 0, ly = 0, lyaw = 0; std::vector<std::array<double, 2>> path; } odo;
    struct Explore { std::string state = "start", msg = "waiting for the LiDAR"; bool started = false, done = false; double t = 0, until = 0, x = 0, y = 0, yaw = 0, edgesT = -1;
                     std::array<int, 2> cell{0, 0}; std::vector<std::array<int, 2>> path; std::set<std::string> blocked; std::map<std::string, int> visited, edges; int bumps = 0; } ex;
    struct Manual { bool started = false; double x = 0, y = 0, yaw = 0, t = 0, bumped = -1; } man;
    bool manualDrive = false; double cmdV = 0, cmdW = 0;
    double laserFrac = 1; std::optional<Frame> lastOn, lastFrame;

    Engine(const Geo &geo, const Opts &o) : P(o), G0(geo), LZ{}, rng_(o.seed) {
        S = spec(kSensors, P.sensor); if (P.clockHz > 0) S.clockHz = P.clockHz;
        WIN = P.window;
        prnu_.resize(S.nPix); dsnu_.resize(S.nPix);
        for (int i = 0; i < S.nPix; ++i) { prnu_[i] = 1 + S.prnu * rng_.n(); dsnu_[i] = S.dsnu * rng_.n(); }
        G0 = build_geo(geo, {}); G = build_geo(geo, P.tol); base_ = geo;
        scene = make_scene(P.scene, P.sceneOpts);
        const MotorSpec &MO = spec(kMotors, P.motor); BE_ = spec(kBelts, P.belt); filt_ = spec(kFilters, P.filter);
        const double w6 = MO.rpm6 * TAU / 60, tauStall = MO.stallKgcm * 0.0980665;
        mech.ke = 6.0 / w6; mech.R = 6.0 * (6.0 / w6) / tauStall; mech.Jm = 1.0e-9 * MO.gear * MO.gear; mech.fm = 0.04 * tauStall;
        mech.rm = 20.0e-3 / P.ratio; mech.kb = BE_.k; mech.cb = BE_.c; mech.Fmax = BE_.Fmax; mech.Jh = geo.J > 0 ? geo.J : 5.6e-5; mech.encPerRev = MO.enc * 4 * static_cast<long>(MO.gear);
        const double r = geo.lensD / 2, h = std::min(r, geo.slitH / 2); apArea_ = 2 * (h * std::sqrt(r * r - h * h) + r * r * std::asin(h / r));
        satCode_ = std::min((1 << P.adcBits) - 2, static_cast<int>(std::lround(S.vsat * S.afeGain / P.adcVref * ((1 << P.adcBits) - 1) + 40)) - 6);
        place_body(); build_window_cal();
    }

    // ---------------- public API (mirrors the JS engine)
    void advance(double tEnd, const std::function<void(const Point &)> &onPoint = {}) {
        const auto ft = frame_timing();
        while (t < tEnd) {
            update_pose(t); update_pitch(ft.tFrame);
            const double tf0 = t, tf1 = t + ft.tFrame;
            const bool laserOn = P.pattern == "on" || (P.pattern == "onoff" ? frameIdx_ % 2 == 0 : frameIdx_ % 4 != 3);
            std::vector<double> E(S.nPix, 0.0); Spot spot;
            const int ns = P.subSamples; const double dtSub = ft.tInt / ns, thStart = mech.thh, thmStart = mech.thm;
            for (int k = 0; k < ns; ++k) {
                const double tk = tf0 + (k + 0.5) * ft.tFrame / ns;
                while (t < tk) { step_mech(std::min(P.dtMech, tk - t)); t = std::min(tk, t + P.dtMech); }
                render_sub(E, tk, dtSub, laserOn, spot, laserFrac, P.ambOnce ? (k == 0 ? ns : 0) : 1);
            }
            while (t < tf1) { step_mech(std::min(P.dtMech, tf1 - t)); t = std::min(tf1, t + P.dtMech); }
            Frame fr; fr.laserOn = laserOn; fr.codes = readout(E, ft.tInt); fr.spot = spot;
            if (!laserOn) {
                const double curT = (tf0 + tf1) / 2;
                for (auto &ctx : pending_) {
                    std::vector<float> off(S.nPix);
                    if (!lastOff_.empty()) { const double w = (ctx.tMid - lastOffT_) / (curT - lastOffT_); for (int i = 0; i < S.nPix; ++i) off[i] = static_cast<float>(lastOff_[i] * (1 - w) + fr.codes[i] * w); }
                    else for (int i = 0; i < S.nPix; ++i) off[i] = fr.codes[i];
                    process_on(ctx, off, onPoint);
                }
                pending_.clear(); lastOff_ = fr.codes; lastOffT_ = curT;
            } else {
                Ctx ctx{fr, (tf0 + tf1) / 2, (thStart + mech.thh) / 2, (thmStart + mech.thm) / 2, est_mount(), P.mountYaw + odo.eyaw, laserFrac};
                if (P.pattern == "on") process_on(ctx, {}, onPoint); else pending_.push_back(std::move(ctx));
            }
            ++frameIdx_; ++frames_; lastFrame = fr;
        }
    }
    Stats stats() const {
        Stats s; s.frames = frames_; s.attempts = st_.n; s.points = st_.ok; s.dropout = st_.n ? 1 - static_cast<double>(st_.ok) / st_.n : 0;
        s.sat = st_.satDrop; s.multi = st_.multiDrop; s.phantom = st_.phantomDrop;
        s.rmsErr = st_.ok ? std::sqrt(st_.errSum2 / st_.ok) : 0; s.maxErr = st_.errMax;
        double m = 0; for (double e : st_.rangeErrs) m += e; m = st_.rangeErrs.empty() ? 0 : m / st_.rangeErrs.size();
        double v = 0; for (double e : st_.rangeErrs) v += (e - m) * (e - m); s.rangeBias = m; s.rangeSD = st_.rangeErrs.empty() ? 0 : std::sqrt(v / st_.rangeErrs.size());
        s.angErrDeg = st_.ok ? std::sqrt(st_.angErr2 / st_.ok) / D2R : 0; return s;
    }
    void reset_stats() { st_ = {}; points.clear(); }
    double rev_per_s() const { return mech.wh / TAU; }
    struct Timing { int roiPx; double tRead, tInt, tFrame; };
    Timing frame_timing() const {
        const int roiPx = std::min(S.nPix, static_cast<int>(std::ceil(2 * P.roiMM / S.pitch)));
        const double adc = P.adcRate > 0 ? P.adcRate : 500e3, tRead = roiPx / std::min(adc, S.clockHz) + (S.nPix + S.dummy - roiPx) / S.clockHz;
        return {roiPx, tRead, tRead, tRead};
    }
    void set_laser_z(double dz) { P.tol.laserZ = dz; G = build_geo(base_, P.tol); build_window_cal(); }
    void set_pose(double x, double y, double yawDeg) { P.mount[0] = x; P.mount[1] = y; P.mountYaw = yawDeg; man.x = x; man.y = y; man.yaw = yawDeg; man.started = false; place_body(); }
    double pitch_deg() const { return pitch_; }
    double robot_pen(double x, double y, double yawDeg) const;
    // head pose: module frame -> world
    struct HeadXf { V3 mount; double ch, sh, c, s, cp, sp;
        V3 dir(V3 p) const { const double hx0 = ch * p[0] - sh * p[1], hy = sh * p[0] + ch * p[1], pz0 = p[2]; const double hx = cp * hx0 + sp * pz0, pz = -sp * hx0 + cp * pz0; return {c * hx - s * hy, s * hx + c * hy, pz}; }
        V3 pt(V3 p) const { return add(mount, dir(p)); } };
    HeadXf head_to_world(double theta, const V3 *mount = nullptr, const double *yawDeg = nullptr, const double *pitchDeg = nullptr) const {
        const V3 m = mount ? *mount : V3{P.mount[0], P.mount[1], P.mount[2]}; const double y = (yawDeg ? *yawDeg : P.mountYaw) * D2R, pr = (pitchDeg ? *pitchDeg : pitch_) * D2R;
        return {m, std::cos(theta), std::sin(theta), std::cos(y), std::sin(y), std::cos(pr), std::sin(pr)};
    }
    std::vector<Edge> own_walls() const { return own.walls(scene); }
    V3 est_mount() const { return {P.mount[0] + odo.ex, P.mount[1] + odo.ey, P.mount[2]}; }
    const Geo &geo() const { return G; }

    // ---------------- floor sensors at the current pose (ASSUMED part constants as in the JS engine)
    FloorReading floor_sensors(const std::vector<FloorSensorDef> &qre, const std::vector<FloorSensorDef> &tcs, double shade) {
        FloorReading out; const double y = P.mountYaw * D2R, c = std::cos(y), sn = std::sin(y);
        auto W = [&](double u, double v) { return std::array<double, 2>{P.mount[0] + c * u - sn * v, P.mount[1] + sn * u + c * v}; };
        const double lux = P.lux >= 0 ? P.lux : spec(kLights, P.light).lux;
        for (const auto &q : qre) {
            const auto p = W(q.x, q.y); const auto sp = floor_spot(p[0], p[1], 0.55 * q.h + 0.5);
            const double geom = std::pow(3.0 / q.h, 2) / (1 + std::pow(q.h / 6, 2)), on = 3300 * sp[3] * geom, amb = lux * shade * 0.02 * sp[3];
            auto adc = [&](double v) { return std::clamp(v + 30 + 3 * rng_.n(), 0.0, 4095.0); };
            out.qre.push_back(static_cast<int>(std::lround(adc(on + amb) - adc(amb) + 30))); out.qreTruth.push_back(floor_at(scene, p[0], p[1]));
        }
        for (const auto &tc : tcs) {
            const auto p = W(tc.x, tc.y); const auto sp = floor_spot(p[0], p[1], 0.45 * tc.h + 1.0);
            const double geom = std::pow(4.0 / tc.h, 2) / (1 + std::pow(tc.h / 8, 2)), LED[3] = {0.62, 1.0, 0.92}, AMB[3] = {1.0, 1.0, 0.75}, k = 5200 * geom, ka = lux * shade * 0.9;
            auto ch = [&](int i) { return sp[i] * (k * LED[i] + ka * AMB[i]); }; auto am = [&](int i) { return sp[i] * ka * AMB[i]; };
            auto cnt = [&](double v) { return std::clamp(v + 4 + std::sqrt(std::max(v, 1.0)) * 0.4 * rng_.n(), 0.0, 10240.0); };
            std::array<int, 4> r{};
            for (int i = 0; i < 3; ++i) r[i] = static_cast<int>(std::lround(std::max(0.0, cnt(ch(i)) - cnt(am(i)))));
            r[3] = static_cast<int>(std::lround(std::max(0.0, cnt(ch(0) + ch(1) + ch(2)) - cnt(am(0) + am(1) + am(2)))));
            out.tcs.push_back(r); out.tcsTruth.push_back(floor_at(scene, p[0], p[1]));
        }
        return out;
    }

private:
    struct StatsAcc { int n = 0, ok = 0, sat = 0, multi = 0, satDrop = 0, multiDrop = 0, phantomDrop = 0, selfDrop = 0; double errSum2 = 0, errMax = 0, angErr2 = 0; std::vector<double> rangeErrs; } st_;
    struct Ctx { Frame frame; double tMid, thMidTrue, thmMid; V3 em; double yawEst, frac; };
    Rng rng_; Geo base_; BeltSpec BE_; FilterSpec filt_; std::vector<double> prnu_, dsnu_;
    double apArea_ = 0; int satCode_ = 4000; int frameIdx_ = 0, frames_ = 0;
    std::vector<Ctx> pending_; std::vector<uint16_t> lastOff_; double lastOffT_ = 0;
    double pitch_ = 0, rock_ = 0, dip_ = 0, lastV_ = 0; bool hasLastPos_ = false; double lpx_ = 0, lpy_ = 0;
    std::optional<std::pair<double, bool>> gate_; std::vector<std::pair<double, std::pair<V3, double>>> lut_;

    static Geo build_geo(const Geo &g0, const Tol &tol) {
        Geo g = g0; const double ly = tol.laserYawDeg * D2R;
        g.laserDir = {std::cos(ly), std::sin(ly), 0}; g.laserO = {g0.laserO[0], g0.laserO[1] - tol.baseline, g0.laserO[2] + tol.laserZ};
        g.f = g0.f + tol.lensF; g.sensorShift = tol.sensorShift; return g;
    }
    std::array<double, 4> floor_spot(double x, double y, double sigma) const {
        std::array<double, 4> acc{}; double wsum = 0;
        auto addp = [&](double dx, double dy, double w) { const auto &m = mat(floor_at(scene, x + dx, y + dy)); for (int c = 0; c < 4; ++c) acc[c] += w * m.spec[c]; wsum += w; };
        addp(0, 0, 1);
        for (int ring = 0; ring < 2; ++ring) { const double r = ring ? 2 * sigma : sigma, w = ring ? 0.14 : 0.6;
            for (int k = 0; k < 6; ++k) { const double a = k * M_PI / 3 + (ring ? M_PI / 6 : 0); addp(r * std::cos(a), r * std::sin(a), w); } }
        for (auto &v : acc) v /= wsum; return acc;
    }
    // robot body as scene objects (the laser can hit it; the firmware drops those points)
    std::vector<size_t> bodyIdx_;
    void place_body() {
        if (!P.robotBody) return;
        const double y = P.mountYaw * D2R, c = std::cos(y), sn = std::sin(y);
        if (bodyIdx_.empty()) for (const auto &b : P.body) { Obj o = b.cyl ? cylinder(0, 0, b.r, b.z0, b.z1, "mdf", "robot " + b.name) : obb(0, 0, b.z0, b.z1, b.hx, b.hy, 0, "mdf", "robot " + b.name); o.self = true; bodyIdx_.push_back(scene.objs.size()); scene.objs.push_back(o); }
        for (size_t i = 0; i < P.body.size() && i < bodyIdx_.size(); ++i) { auto &o = scene.objs[bodyIdx_[i]]; const auto &b = P.body[i];
            o.cx = P.mount[0] + c * b.cx - sn * b.cy; o.cy = P.mount[1] + sn * b.cx + c * b.cy; if (!b.cyl) o.yaw = y; }
    }
    void update_pitch(double dt) {
        const bool one = P.casters < 2; const double sig = one ? 0.8 : 0.1, tau = 0.25;
        rock_ += -rock_ * dt / tau + sig * std::sqrt(2 * dt / tau) * rng_.n();
        const double v = hasLastPos_ ? std::hypot(P.mount[0] - lpx_, P.mount[1] - lpy_) / std::max(dt, 1e-6) : 0;
        if (lastV_ - v > 40) dip_ = std::max(dip_, one ? 3.0 : 0.2);
        dip_ *= std::exp(-dt / 0.15); lastV_ = v; lpx_ = P.mount[0]; lpy_ = P.mount[1]; hasLastPos_ = true;
        pitch_ = P.robotBody ? rock_ + dip_ : 0;
    }
    // ---------------- motion: keyboard driving + exploring, both with the exact collision test
    bool move_ok(double p0, double p1) const { return p1 <= 1e-6 || p1 < p0 - 1e-6; }
    std::array<double, 3> manual_pose(double tq) {
        if (!man.started) { man.started = true; man.t = tq; man.x = P.mount[0]; man.y = P.mount[1]; man.yaw = P.mountYaw; }
        const double dt = std::max(0.0, tq - man.t); man.t = tq;
        const double now = robot_pen(man.x, man.y, man.yaw), yaw = man.yaw + cmdW * dt;
        if (cmdW != 0) { if (move_ok(now, robot_pen(man.x, man.y, yaw))) man.yaw = yaw; else man.bumped = tq; }
        const double nx = man.x + cmdV * dt * std::cos(man.yaw * D2R), ny = man.y + cmdV * dt * std::sin(man.yaw * D2R);
        if (cmdV != 0) { if (move_ok(robot_pen(man.x, man.y, man.yaw), robot_pen(nx, ny, man.yaw))) { man.x = nx; man.y = ny; } else man.bumped = tq; }
        return {man.x, man.y, man.yaw};
    }
    static std::string ekey(std::array<int, 2> a, std::array<int, 2> b) {
        return a[0] != b[0] ? "v" + std::to_string(std::max(a[0], b[0])) + "," + std::to_string(a[1]) : "h" + std::to_string(a[0]) + "," + std::to_string(std::max(a[1], b[1]));
    }
    void refresh_edges(double tq, bool force) {
        if (!force && tq - ex.edgesT < 0.25) return; ex.edgesT = tq; ex.edges.clear();
        for (const auto &e : own.walls(scene)) {
            if (std::fabs(e.x0 - e.x1) < 1) ex.edges["v" + std::to_string(static_cast<int>(std::lround((e.x0 + 125) / 250))) + "," + std::to_string(static_cast<int>(std::lround((std::min(e.y0, e.y1) + 125) / 250)))] = e.state;
            else ex.edges["h" + std::to_string(static_cast<int>(std::lround((std::min(e.x0, e.x1) + 125) / 250))) + "," + std::to_string(static_cast<int>(std::lround((e.y0 + 125) / 250)))] = e.state;
        }
    }
    int edge_state(std::array<int, 2> a, std::array<int, 2> b) const { const auto k = ekey(a, b); if (ex.blocked.count(k)) return 1; const auto it = ex.edges.find(k); return it == ex.edges.end() ? 0 : it->second; }
    void plan(double tq) {
        refresh_edges(tq, true);
        static const int NB[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
        const int dir0 = static_cast<int>(std::lround(std::fmod(std::fmod(ex.yaw, 360) + 360, 360) / 90)) % 4;
        std::map<std::array<int, 3>, double> dist; std::map<std::array<int, 3>, std::array<int, 3>> prev;
        std::vector<std::pair<double, std::array<int, 3>>> q{{0, {ex.cell[0], ex.cell[1], dir0}}}; dist[{ex.cell[0], ex.cell[1], dir0}] = 0;
        while (!q.empty()) {
            std::sort(q.begin(), q.end(), [](auto &a, auto &b) { return a.first < b.first; });
            const auto [dc, s] = q.front(); q.erase(q.begin());
            if (dc > dist[s]) continue;
            for (int nd = 0; nd < 4; ++nd) {
                const std::array<int, 2> c{s[0], s[1]}, n{s[0] + NB[nd][0], s[1] + NB[nd][1]};
                if (n[0] < 0 || n[1] < 0 || n[0] >= 4 || n[1] >= 4 || edge_state(c, n) == 1) continue;
                const double nc = dc + 1 + (nd == s[2] ? 0 : nd == (s[2] + 2) % 4 ? 0.6 : 0.3); const std::array<int, 3> k{n[0], n[1], nd};
                if (!dist.count(k) || nc < dist[k]) { dist[k] = nc; prev[k] = s; q.push_back({nc, k}); }
            }
        }
        std::map<std::array<int, 2>, std::pair<double, std::array<int, 3>>> best;
        for (const auto &[k, v] : dist) { const std::array<int, 2> ck{k[0], k[1]}; if (!best.count(ck) || v < best[ck].first) best[ck] = {v, k}; }
        auto unknown = [&](std::array<int, 2> c) { int u = 0; for (auto &d : NB) if (edge_state(c, {c[0] + d[0], c[1] + d[1]}) == 0) ++u; return u; };
        std::optional<std::array<int, 2>> goal; double gc = 1e18;
        for (const auto &[ck, v] : best) {
            if (ck == ex.cell) continue;
            const std::string key = std::to_string(ck[0]) + "," + std::to_string(ck[1]);
            if (unknown(ck) > 0 && ex.visited[key] < 2 && v.first < gc) { gc = v.first; goal = ck; }
        }
        if (!goal) { if (ex.cell == std::array<int, 2>{0, 0}) { ex.done = true; ex.path.clear(); ex.msg = "done: every reachable cell is mapped"; return; }
                     goal = std::array<int, 2>{0, 0}; ex.msg = "map complete, driving home"; }
        else ex.msg = "exploring: heading for cell (" + std::to_string((*goal)[0]) + "," + std::to_string((*goal)[1]) + ")";
        ex.path.clear();
        if (best.count(*goal)) { std::array<int, 3> k = best[*goal].second; std::vector<std::array<int, 2>> out;
            while (true) { out.insert(out.begin(), {k[0], k[1]}); if (!prev.count(k)) break; k = prev[k]; }
            if (!out.empty()) out.erase(out.begin()); ex.path = out; }
    }
    std::array<double, 3> explore_pose(double tq) {
        if (!ex.started) { ex.started = true; ex.t = tq; ex.x = 0; ex.y = 0; ex.yaw = 0; ex.until = P.driveDelay + 0.8; ex.state = "wait"; }
        const double dt = std::max(0.0, tq - ex.t); ex.t = tq; const double dwell = 0.8;
        auto out = [&] { return std::array<double, 3>{ex.x, ex.y, ex.yaw}; };
        if (ex.state == "wait") {
            if (tq >= ex.until && !ex.done) { ++ex.visited[std::to_string(ex.cell[0]) + "," + std::to_string(ex.cell[1])]; plan(tq);
                ex.state = ex.path.empty() ? "wait" : "turn"; if (ex.path.empty()) ex.until = tq + 1; }
            return out();
        }
        refresh_edges(tq, false);
        if (ex.path.empty()) { ex.state = "wait"; ex.until = tq + dwell; return out(); }
        const auto next = ex.path.front();
        const double want = std::atan2(next[1] - ex.cell[1], next[0] - ex.cell[0]) / D2R;
        if (ex.state == "turn") {
            const double d = std::fmod(std::fmod(want - ex.yaw, 360) + 540, 360) - 180, st = (d > 0 ? 1 : d < 0 ? -1 : 0) * std::min(std::fabs(d), P.turnRate * dt);
            if (!move_ok(robot_pen(ex.x, ex.y, ex.yaw), robot_pen(ex.x, ex.y, ex.yaw + st))) { ex.msg = "turn blocked: backing to the cell centre"; ex.state = "back"; return out(); }
            ex.yaw += st; if (std::fabs(d - st) < 0.01) { ex.yaw = want; ex.state = "drive"; }
            return out();
        }
        const double tx = next[0] * 250.0, ty = next[1] * 250.0, rem = std::hypot(tx - ex.x, ty - ex.y); const bool crossed = 250 - rem > 125;
        if (ex.state == "drive") {
            const double p0 = robot_pen(ex.x, ex.y, ex.yaw), stepL = std::min(rem, P.driveSpeed * dt), nx = ex.x + stepL * std::cos(want * D2R), ny = ex.y + stepL * std::sin(want * D2R);
            const bool bump = !move_ok(p0, robot_pen(nx, ny, ex.yaw));
            if ((!crossed && edge_state(ex.cell, next) == 1) || bump) {
                if (bump) { ex.blocked.insert(ekey(ex.cell, next)); ++ex.bumps; }
                ex.msg = std::string("edge to (") + std::to_string(next[0]) + "," + std::to_string(next[1]) + ") is " + (bump ? "blocked (bumped)" : "a wall (just seen)") + ": backing off";
                ex.state = "back"; return out();
            }
            ex.x = nx; ex.y = ny;
            if (rem - stepL < 0.5) { ex.cell = next; ex.path.erase(ex.path.begin()); ex.state = "wait"; ex.until = tq + dwell; }
            return out();
        }
        if (ex.state == "back") {
            const double hx = ex.cell[0] * 250.0, hy = ex.cell[1] * 250.0, r2 = std::hypot(hx - ex.x, hy - ex.y), st = std::min(r2, P.driveSpeed * dt);
            if (r2 > 0.5) { const double bx = ex.x + st * (hx - ex.x) / r2, by = ex.y + st * (hy - ex.y) / r2;
                if (move_ok(robot_pen(ex.x, ex.y, ex.yaw), robot_pen(bx, by, ex.yaw))) { ex.x = bx; ex.y = by; } else { ex.state = "wait"; ex.until = tq + 0.3; ex.path.clear(); } }
            else { ex.state = "wait"; ex.until = tq + 0.3; ex.path.clear(); }
        }
        return out();
    }
    void update_pose(double tq) {
        std::optional<std::array<double, 3>> ps;
        if (manualDrive) ps = manual_pose(tq); else if (P.explore && P.scene == "maze") ps = explore_pose(tq);
        if (!ps) return;
        const auto [x, y, yaw] = *ps;
        if (odo.hasLast && P.odoDrift) {
            const double ds = std::hypot(x - odo.lx, y - odo.ly), dyaw = yaw - odo.lyaw;
            odo.eyaw += 0.02 * dyaw * 0.5 + 0.02 * std::fabs(dyaw) * rng_.n() * 0.2 + 0.3 * ds / 1000 * rng_.n();
            const double h = (yaw + odo.eyaw) * D2R;
            odo.ex += ds * (std::cos(h) - std::cos(yaw * D2R)) + 0.015 * ds * rng_.n() * 0.3;
            odo.ey += ds * (std::sin(h) - std::sin(yaw * D2R)) + 0.015 * ds * rng_.n() * 0.3;
        }
        odo.hasLast = true; odo.lx = x; odo.ly = y; odo.lyaw = yaw;
        P.mount[0] = x; P.mount[1] = y; P.mountYaw = yaw; place_body();
        if (odo.path.empty() || std::hypot(x - odo.path.back()[0], y - odo.path.back()[1]) > 10) odo.path.push_back({x + odo.ex, y + odo.ey});
    }
    // ---------------- mechanics
    double torque_ripple(double th) const { return 1 + mech.ripple * std::sin(th) * 0.6 + mech.ripple * 0.4 * std::sin(3 * th + 1); }
    void step_mech(double dt) {
        auto &m = mech;
        if (!P.spin) { m.wh = 0; m.wm = 0; m.thh = P.manualAngle * D2R; return; }
        const double V = m.duty * m.Vs, i = (V - m.ke * m.wm) / m.R, tm = m.ke * i;
        double stretch = m.rm * m.thm - m.rh * m.thh; const double rate = m.rm * m.wm - m.rh * m.wh;
        if (BE_.te > 0) stretch += BE_.te * std::sin(BE_.nTeeth * m.thh) + BE_.runout * std::sin(m.thh + 0.7);
        double F;
        if (BE_.backlash > 0) { const double hb = BE_.backlash / 2, e = std::fabs(stretch) - hb; F = e > 0 ? (stretch > 0 ? 1 : -1) * m.kb * e + m.cb * rate : 0; }
        else F = m.kb * stretch + m.cb * rate;
        m.slip = std::fabs(F) > m.Fmax;
        if (m.slip) { F = (F > 0 ? 1 : -1) * m.Fmax * 0.8; m.thm = (m.rh * m.thh + F / m.kb) / m.rm; }
        const double fricM = (std::fabs(m.wm) > 1e-3 ? (m.wm > 0 ? 1 : -1) : 0) * m.fm + m.bm * m.wm;
        const double fricH = (std::fabs(m.wh) > 1e-3 ? (m.wh > 0 ? 1 : -1) : 0) * m.fh * torque_ripple(m.thh) + m.bh * m.wh;
        double am = (tm - F * m.rm - fricM) / m.Jm, ah = (F * m.rh - fricH) / m.Jh;
        if (std::fabs(m.wm) <= 1e-3 && std::fabs(tm - F * m.rm) < m.fm) am = 0;
        if (std::fabs(m.wh) <= 1e-3 && std::fabs(F * m.rh) < m.fh) ah = 0;
        m.wm += am * dt; m.thm += m.wm * dt; m.wh += ah * dt; m.thh += m.wh * dt; m.current = i;
        m.encCount = static_cast<long>(std::floor(m.thm / TAU * m.encPerRev));
        const int k = static_cast<int>(std::floor((m.thh - m.idxAngle) / TAU));
        if (k >= m.nextIdxRev + 1 || (!m.lastIdx && k >= 1)) {
            const double tIdx = t + rng_.n() * m.idxJitter / std::max(m.wh, 1.0);
            if (m.lastIdx) m.period = tIdx - *m.lastIdx;
            m.lastIdx = tIdx; ++m.revs; m.nextIdxRev = k;
            if (m.encAtIdx) m.encPerHeadRev = m.encCount - *m.encAtIdx;
            m.encAtIdx = m.encCount;
            if (m.period) { const double err = P.revPerS - 1 / *m.period;
                m.integ = std::clamp(m.integ + m.ki * err * *m.period, 0.0, 1.0); m.duty = std::clamp(m.integ + m.kp * err, 0.0, 1.0); }
        }
        if (!m.lastIdx) m.duty = 0.6;
    }
    std::optional<double> firmware_angle(double tq, double thTrue) {
        const auto &m = mech;
        if (!P.spin) return P.manualAngle * D2R;
        if (!m.lastIdx || !m.period) return {};
        if (P.angleSource == "index") return m.idxAngle + TAU * (tq - *m.lastIdx) / *m.period;
        if (P.angleSource == "motorEnc") {
            if (!m.encPerHeadRev || *m.encPerHeadRev == 0) return {};
            const long cnt = static_cast<long>(std::floor(m.thmMid / TAU * m.encPerRev));
            return m.idxAngle + TAU * static_cast<double>(cnt - *m.encAtIdx) / static_cast<double>(*m.encPerHeadRev);
        }
        const double slot = TAU / 90, edge = std::floor(thTrue / slot) * slot;
        return edge + (thTrue - edge) * (1 + 0.02 * std::sin(thTrue * 7)) + 0.05 * D2R * rng_.n();
    }
    // ---------------- optics
    double ambientE(V3 n, double tq) const {
        const auto &L = spec(kLights, P.light); const double lux = P.lux >= 0 ? P.lux : L.lux; if (lux <= 0) return 0;
        const double band = std::string(L.band) == "led" ? filt_.led : std::string(L.band) == "sun" ? filt_.sun : filt_.bulb;
        return lux * L.wPerLux * band * (0.5 + 0.5 * std::max(0.0, n[2])) * (1 + L.flicker * std::sin(TAU * 100 * tq));
    }
    struct WinApp { V3 p; double T; };
    WinApp win_apparent(V3 pt, V3 C, double cx, double cy, double z0, double z1) const {
        const V3 toC = sub(C, pt); const double dc = len(toC); const V3 wo = mul(toC, 1 / dc);
        const auto tr = trace_shell(pt, wo, WIN, z0, z1, cx, cy, false); if (!tr) return {pt, 1};
        const auto t0 = cyl_hit(pt, wo, cx, cy, WIN.ri, false); const double back = t0 ? *t0 : len(sub(tr->p, pt));
        return {sub(tr->p, mul(tr->d, back)), tr->T};
    }
    void render_sub(std::vector<double> &E, double tq, double dtSub, bool laserOn, Spot &spot, double frac, int ambMul) {
        const Geo &g = G; const auto H = head_to_world(mech.thh);
        const V3 C = H.pt(g.lensC), ax = H.dir(g.camAxis), cy = H.dir(g.camY), up = cross(ax, cy);
        const double v = 1 / (1 / g.f - 1 / g.focus), Tl = 0.92 * filt_.tLaser;
        if (laserOn) {
            spot = Spot{};
            V3 lo = H.pt(g.laserO), ld = norm(H.dir(g.laserDir)); const V3 lo0 = lo; double Tout = 1; std::optional<std::pair<V3, V3>> ghost;
            if (WIN.on) { if (auto tr = trace_shell(lo, ld, WIN, WIN.z0, WIN.z1, P.mount[0], P.mount[1], true)) { Tout = tr->T;
                ghost = std::make_pair(tr->pIn, norm(V3{P.mount[0] - tr->pIn[0], P.mount[1] - tr->pIn[1], 0})); lo = tr->p; ld = tr->d; } }
            const auto hit = Tout > 0 ? intersect(scene, lo, ld, 5000) : std::nullopt;
            if (hit) {
                const double d = len(sub(hit->p, lo0)), w = std::hypot(LZ.waist, LZ.divergence * d);
                const V3 toC = sub(C, hit->p); const double dc = len(toC); const V3 wo = mul(toC, 1 / dc);
                const bool vis = !intersect(scene, hit->p, wo, dc - 0.5);
                const Mat &m = mat(hit->mat); const double cosI = std::max(0.0, -dot(ld, hit->n)), cosO = std::max(0.0, dot(wo, hit->n));
                spot.valid = true; spot.p = hit->p; spot.n = hit->n; spot.ld = ld; spot.d = d; spot.w = w; spot.mat = &m;
                if (vis && cosI > 0 && cosO > 0) {
                    const double field = std::acos(std::min(1.0, -dot(wo, ax))), omega = apArea_ * std::cos(field) / (dc * dc);
                    const WinApp wa = WIN.on ? win_apparent(hit->p, C, P.mount[0], P.mount[1], WIN.z0, WIN.z1) : WinApp{hit->p, 1};
                    const double Pl = P.laserP * Tout * wa.T * brdf(m, hit->n, mul(ld, -1), wo) * cosO * omega * Tl;
                    const V3 rel = sub(wa.p, C); const double za = dot(rel, ax), u = -v * dot(rel, cy) / za + g.sensorShift, zimg = -v * dot(rel, up) / za, mg = v / za;
                    const V3 tIn = norm(cross(hit->n, up)), ePerp = norm(sub(cy, mul(wo, dot(cy, wo))));
                    const double sigObj = (w / 2) / std::max(cosI, 0.05) * std::fabs(dot(tIn, ePerp)), sigImg = std::hypot(sigObj * mg, 0.42 * LZ.lambda * 1e3 * (v / base_.lensD));
                    const double vo = 1 / (1 / g.f - 1 / za), c = base_.lensD * std::fabs(v - vo) / vo, rf = std::fabs(u) / base_.imgR;
                    const double sigAb = 0.004 + 0.012 * rf * rf + (rf > 1 ? 0.08 * (rf - 1) : 0), vign = rf > 1 ? std::exp(-6 * (rf - 1)) : 1 - 0.1 * rf * rf;
                    const double sz = std::sqrt(std::pow((w / 2) * mg, 2) + std::pow(base_.slitH * std::fabs(v - vo) / vo / 2, 2) + sigAb * sigAb);
                    const double fz = P.cylLens ? P.cylEff : Phi((S.pixH / 2 - zimg) / sz) - Phi((-S.pixH / 2 - zimg) / sz);
                    const double Ptot = Pl * fz * vign, sg = std::hypot(sigImg, sigAb), half = c / 2, iC = S.i0 + u / S.pitch;
                    const int span = static_cast<int>(std::ceil((4 * sg + half) / S.pitch)) + 2;
                    const int i0 = std::max(0, static_cast<int>(std::floor(iC - span))), i1 = std::min(S.nPix - 1, static_cast<int>(std::ceil(iC + span)));
                    double wts[9][2], wsum = 0; for (int k = 0; k < 9; ++k) { const double x = -1 + 2.0 * k / 8; const double wk = std::sqrt(std::max(0.0, 1 - x * x)) + 1e-3; wts[k][0] = x * half; wts[k][1] = wk; wsum += wk; }
                    const double lam = LZ.lambda * 1e3, Ny = v / base_.lensD, Nz = v / base_.slitH;
                    const double Msp = std::max(1.0, (S.pitch * std::min(S.pixH, 4 * sz)) / ((lam * Ny) * (lam * Nz))) * (P.spin ? 3 : 1);
                    for (int i = i0; i <= i1; ++i) {
                        const double a = (i - iC - 0.5) * S.pitch, b = (i - iC + 0.5) * S.pitch; double fr = 0;
                        for (auto &wk : wts) fr += wk[1] * (Phi((b - wk[0]) / sg) - Phi((a - wk[0]) / sg));
                        fr /= wsum; E[i] += Ptot * fr * std::max(0.0, 1 + rng_.n() / std::sqrt(Msp)) * dtSub * frac;
                    }
                    spot.imaged = true; spot.Pimg = Ptot; spot.blurC = c; spot.sig = sg; spot.iC = iC;
                }
            }
            if (ghost && WIN.haze > 0) {
                const V3 gp = ghost->first, gn = ghost->second, toC = sub(C, gp); const double dc = len(toC); const V3 wo = mul(toC, 1 / dc);
                const double cosO = std::max(0.0, dot(wo, gn)); const V3 rel = sub(gp, C); const double za = dot(rel, ax);
                if (cosO > 0 && za > 1) {
                    const double field = std::acos(std::min(1.0, -dot(wo, ax))), omega = apArea_ * std::cos(field) / (dc * dc), Pg = P.laserP * WIN.haze * cosO / M_PI * omega * Tl;
                    const double u = -v * dot(rel, cy) / za + g.sensorShift, vo = 1 / (1 / g.f - 1 / za), c = base_.lensD * std::fabs(v - vo) / vo, rf = std::fabs(u) / base_.imgR;
                    const double vign = rf > 1 ? std::exp(-6 * (rf - 1)) : 1 - 0.1 * rf * rf, Pt = Pg * (P.cylLens ? P.cylEff : 0.3) * vign, iC = S.i0 + u / S.pitch, half = std::max(c / 2, S.pitch);
                    const int i0 = std::max(0, static_cast<int>(std::floor(iC - half / S.pitch)) - 1), i1 = std::min(S.nPix - 1, static_cast<int>(std::ceil(iC + half / S.pitch)) + 1);
                    for (int i = i0; i <= i1; ++i) { const double x = ((i - iC) * S.pitch) / half; if (std::fabs(x) <= 1) E[i] += Pt * (2 / M_PI) * std::sqrt(1 - x * x) * (S.pitch / half) * dtSub * frac; }
                }
            }
        }
        if (!ambMul) return;
        const int roi = static_cast<int>(std::ceil(P.roiMM / S.pitch)), step = P.ambStep > 0 ? P.ambStep : (S.nPix > 512 ? 2 : 1);
        const int lo = std::max(0, S.i0 - roi), hi = std::min(S.nPix - 1, S.i0 + roi);
        const double Apix = S.pitch * S.pixH * 1e-6, k0 = Apix * apArea_ / (v * v) * 0.92;
        for (int i = lo; i <= hi; i += step) {
            const double u = (i - S.i0) * S.pitch - g.sensorShift; const V3 ps = add(add(C, mul(ax, -v)), mul(cy, u)), dir = norm(sub(C, ps));
            const double cos4 = std::pow(dot(dir, ax), 4); double Lr = 0;
            if (const auto h = intersect(scene, C, dir, 5000)) {
                const Mat &m = mat(h->mat); Lr = m.rho / M_PI * ambientE(h->n, tq);
                if (laserOn && spot.valid) {
                    const V3 toQ = sub(h->p, spot.p); const double dq = len(toQ);
                    if (dq > 2) { const V3 wq = mul(toQ, 1 / dq); const double cosOut = dot(wq, spot.n), cosIn = -dot(wq, h->n);
                        if (cosOut > 0 && cosIn > 0 && !intersect(scene, spot.p, wq, dq - 0.5)) {
                            const double Iint = P.laserP * brdf(*spot.mat, spot.n, mul(spot.ld, -1), wq) * cosOut, E2 = Iint * cosIn / (dq * dq) * 1e6;
                            Lr += brdf(m, h->n, mul(wq, -1), mul(dir, -1)) * E2 * filt_.tLaser * frac; } }
                }
            }
            const double Wpix = Lr * k0 * cos4 * dtSub * ambMul * (P.cylLens ? P.cylAmb : 1) * (WIN.on ? 0.92 : 1);
            for (int j = i; j < std::min(i + step, hi + 1); ++j) E[j] += Wpix;
        }
    }
    std::vector<uint16_t> readout(const std::vector<double> &E, double tInt) {
        const double Apix = S.pitch * S.pixH * 1e-2, darkScale = (tInt / S.darkRefS) * std::pow(2, (P.tempC - 25) / 7);
        const int full = (1 << P.adcBits) - 1; const double cg = S.vsat / S.fullWell;
        std::vector<uint16_t> codes(S.nPix, 0); std::vector<double> volts(S.nPix, 0); double over = 0;
        const int rr = static_cast<int>(std::ceil(P.roiMM / S.pitch)) + 6, r0 = P.roiReadout ? std::max(0, S.i0 - rr) : 0, r1 = P.roiReadout ? std::min(S.nPix, S.i0 + rr + 1) : S.nPix;
        for (int i = r0; i < r1; ++i) {
            double vs = S.Re * (E[i] * 1e6 / Apix) * prnu_[i] + over; over = 0;
            vs += S.darkV * darkScale + dsnu_[i] * darkScale;
            const double ne = std::max(0.0, vs / cg); vs += std::sqrt(ne) * cg * rng_.n() + S.readNoise * rng_.n();
            if (vs > S.vsat) { if (S.bloom) over = 0.5 * (vs - S.vsat); vs = S.vsat; }
            volts[i] = vs;
        }
        if (S.bloom) for (int i = S.nPix - 2; i >= 0; --i) if (volts[i + 1] >= S.vsat && volts[i] < S.vsat) volts[i] = std::min(S.vsat, volts[i] + 0.3 * S.vsat * 0.2);
        for (int i = r0; i < r1; ++i) {
            double a = volts[i] * S.afeGain / P.adcVref * full + 40 + P.adcNoiseLSB * rng_.n();
            if (P.adcDNL) { const double r = std::fmod(a, 512); if (r > 509.5 && r < 512) a += 4; }
            codes[i] = static_cast<uint16_t>(std::clamp<long>(std::lround(a), 0, full));
        }
        return codes;
    }
    Dot find_dot(const std::vector<uint16_t> &on, const std::vector<float> &off) const {
        Dot r; const int roi = static_cast<int>(std::ceil(P.roiMM / S.pitch));
        int lo = std::max(2, S.i0 - roi), hi = std::min(S.nPix - 3, S.i0 + roi);
        if (gate_) { if (gate_->second) hi = std::min(hi, static_cast<int>(std::floor(gate_->first))); else lo = std::max(lo, static_cast<int>(std::ceil(gate_->first))); }
        r.lo = lo; r.hi = std::max(hi, lo); if (hi - lo < 8) { r.diff.assign(1, 0); return r; }
        const int n = hi - lo + 1; r.diff.resize(n);
        for (int k = 0; k < n; ++k) { const int i = lo + k; r.diff[k] = static_cast<float>((on[i - 1] + 2.0 * on[i] + on[i + 1]) / 4 - (off.empty() ? 0 : (off[i - 1] + 2.0 * off[i] + off[i + 1]) / 4)); }
        std::vector<float> s = r.diff; std::nth_element(s.begin(), s.begin() + n / 2, s.end()); const double med = s[n / 2];
        for (int k = 0; k < n; ++k) s[k] = static_cast<float>(std::fabs(r.diff[k] - med)); std::nth_element(s.begin(), s.begin() + n / 2, s.end());
        const double mad = s[n / 2] * 1.4826 + 0.5; int pk = 0; double pv = -1e9;
        for (int k = 0; k < n; ++k) if (r.diff[k] - med > pv) { pv = r.diff[k] - med; pk = k; }
        r.peak = pv; r.thr = std::max(8 * mad, 20.0); r.mad = mad; r.base = med;
        if (pv < r.thr) return r;
        const double cut = med + 0.3 * pv; int a = pk, b = pk;
        while (a > 0 && r.diff[a - 1] > cut) --a; while (b < n - 1 && r.diff[b + 1] > cut) ++b;
        double sw = 0, sx = 0; for (int k = a; k <= b; ++k) { const double wv = r.diff[k] - cut; sw += wv; sx += wv * k; }
        r.pix = lo + sx / sw; r.width = b - a + 1; r.ok = true;
        for (int i = std::max(0, lo + a - 2); i <= std::min(S.nPix - 1, lo + b + 2); ++i) if (on[i] >= satCode_) r.sat = true;
        double second = 0; for (int k = 0; k < n; ++k) if ((k < a - 6 || k > b + 6) && r.diff[k] - med > second) second = r.diff[k] - med;
        r.multi = second > 0.35 * pv; return r;
    }
    double pix_of(const Geo &g, V3 pt, bool withWin) const {
        const double v = 1 / (1 / g.f - 1 / g.focus);
        const V3 q = withWin && WIN.on ? win_apparent(pt, g.lensC, 0, 0, WIN.z0 - P.mount[2], WIN.z1 - P.mount[2]).p : pt;
        const V3 rel = sub(q, g.lensC); const double za = dot(rel, g.camAxis);
        return S.i0 + (-v * dot(rel, g.camY) / za + g.sensorShift) / S.pitch;
    }
    std::optional<V3> laser_at_radius(const Geo &g, double r) const { const V3 d = norm(g.laserDir); const auto tt = cyl_hit(g.laserO, d, 0, 0, r, true); if (!tt) return {}; return add(g.laserO, mul(d, *tt)); }
    void build_window_cal() {
        gate_.reset(); lut_.clear(); if (!WIN.on) return;
        const auto pn = laser_at_radius(G0, WIN.gate), pf = laser_at_radius(G0, 2000);
        if (pn && pf) { const double iN = pix_of(G0, *pn, false), iF = pix_of(G0, *pf, false); gate_ = std::make_pair(iN, iN > iF); }
        if (!P.calibrated) return;
        V3 o = G.laserO, d = norm(G.laserDir);
        if (auto tr = trace_shell(o, d, WIN, WIN.z0 - P.mount[2], WIN.z1 - P.mount[2], 0, 0, true); tr && tr->T > 0) { o = tr->p; d = tr->d; }
        for (double tt = 2; tt < 3000; tt *= 1.01) { const V3 p = add(o, mul(d, tt)); lut_.push_back({pix_of(G, p, true), {p, len(sub(p, G.laserO))}}); }
        std::sort(lut_.begin(), lut_.end(), [](auto &a, auto &b) { return a.first < b.first; });
    }
    std::optional<std::pair<V3, double>> pix_to_point(double pix) const {
        if (!lut_.empty()) {
            if (pix <= lut_.front().first || pix >= lut_.back().first) return {};
            size_t a = 0, b = lut_.size() - 1; while (b - a > 1) { const size_t m = (a + b) / 2; if (lut_[m].first <= pix) a = m; else b = m; }
            const double f = (pix - lut_[a].first) / (lut_[b].first - lut_[a].first);
            return std::make_pair(add(lut_[a].second.first, mul(sub(lut_[b].second.first, lut_[a].second.first), f)), lut_[a].second.second + (lut_[b].second.second - lut_[a].second.second) * f);
        }
        const Geo &g = P.calibrated ? G : G0; const double v = 1 / (1 / g.f - 1 / g.focus), u = (pix - S.i0) * S.pitch - (P.calibrated ? g.sensorShift : 0);
        const V3 Cc = g.lensC, ps = add(add(Cc, mul(g.camAxis, -v)), mul(g.camY, u)), dir = norm(sub(Cc, ps)), L0 = g.laserO, Ld = norm(g.laserDir);
        const V3 w0 = sub(Cc, L0); const double a = dot(dir, dir), b = dot(dir, Ld), c = dot(Ld, Ld), dd = dot(dir, w0), e = dot(Ld, w0), den = a * c - b * b;
        if (std::fabs(den) < 1e-12) return {};
        const double tl = (a * e - b * dd) / den; return std::make_pair(add(L0, mul(Ld, tl)), tl);
    }
    void process_on(Ctx &ctx, const std::vector<float> &off, const std::function<void(const Point &)> &onPoint) {
        Dot dres = find_dot(ctx.frame.codes, off);
        ctx.frame.det = dres; ctx.frame.laserFrac = ctx.frac; ctx.frame.off = off; lastOn = ctx.frame;
        if (P.autoExposure) {
            const double room = satCode_ - 40 - dres.base;
            if (dres.ok && dres.sat) laserFrac *= 0.3; else if (dres.ok) laserFrac *= std::clamp(P.aeTarget * room / std::max(dres.peak, 1.0), 0.25, 4.0); else laserFrac *= 2;
            laserFrac = std::clamp(laserFrac, 2e-4, 1.0);
        }
        mech.thmMid = ctx.thmMid;
        const auto thFw = firmware_angle(ctx.tMid, ctx.thMidTrue);
        if (thFw) ++st_.n;
        if (dres.ok) if (const auto pq = pix_to_point(dres.pix)) {
            const double v0 = 1 / (1 / G0.f - 1 / G0.focus), za = dot(sub(pq->first, G0.lensC), G0.camAxis), vo = 1 / (1 / G0.f - 1 / std::max(za, G0.f * 1.5));
            const double expW = base_.lensD * std::fabs(v0 - vo) / vo / S.pitch + 6, room = satCode_ - 40 - dres.base;
            const double amb = off.empty() ? 0 : std::max(0.0, off[std::clamp<int>(static_cast<int>(std::lround(dres.pix)), 0, S.nPix - 1)] - 40.0);
            dres.phantom = (dres.width > 2 * expW + 8 && dres.peak < 0.35 * P.aeTarget * room) || dres.peak < 0.3 * amb || dres.peak < P.minPeak;
        }
        if (dres.ok && (dres.sat || dres.multi || dres.phantom)) { if (dres.sat) ++st_.satDrop; else if (dres.multi) ++st_.multiDrop; else ++st_.phantomDrop; }
        lastOn->det = dres;
        if (!(dres.ok && thFw && !(P.rejectFlagged && (dres.sat || dres.multi || dres.phantom)))) return;
        const auto pp = pix_to_point(dres.pix); if (!pp || pp->second <= 0 || pp->second >= 4000) return;
        const double zero = 0; const auto Hfw = head_to_world(*thFw, &ctx.em, &ctx.yawEst, &zero); const V3 pw = Hfw.pt(pp->first);
        if (P.robotBody) {
            const double yy = ctx.yawEst * D2R, dx = pw[0] - ctx.em[0], dy = pw[1] - ctx.em[1], rx = std::cos(yy) * dx + std::sin(yy) * dy, ry = -std::sin(yy) * dx + std::cos(yy) * dy;
            for (const auto &bp : P.body) { const bool inZ = pw[2] >= bp.z0 - 5 && pw[2] <= bp.z1 + 5;
                const bool h = bp.cyl ? std::hypot(rx - bp.cx, ry - bp.cy) < bp.r + 15 : std::fabs(rx - bp.cx) < bp.hx + 15 && std::fabs(ry - bp.cy) < bp.hy + 15;
                if (inZ && h) { ++st_.selfDrop; return; } }
        }
        Point pt; pt.x = pw[0]; pt.y = pw[1]; pt.z = pw[2]; pt.ox = ctx.em[0]; pt.oy = ctx.em[1]; pt.range = pp->second; pt.width = dres.width; pt.pix = dres.pix;
        pt.sat = dres.sat; pt.multi = dres.multi; pt.t = ctx.tMid; pt.beamH = pw[2];
        if (ctx.frame.spot.valid) {
            pt.err = surface_dist(scene, pw[0], pw[1], pw[2]); pt.rangeErr = pp->second - ctx.frame.spot.d;
            st_.errSum2 += pt.err * pt.err; st_.errMax = std::max(st_.errMax, pt.err);
            st_.rangeErrs.push_back(pt.rangeErr); if (st_.rangeErrs.size() > 2000) st_.rangeErrs.erase(st_.rangeErrs.begin());
        }
        const double da = std::fmod(std::fmod(*thFw - ctx.thMidTrue, TAU) + 3 * M_PI, TAU) - M_PI; st_.angErr2 += da * da;
        ++st_.ok; if (dres.sat) ++st_.sat; if (dres.multi) ++st_.multi;
        points.push_back(pt); if (points.size() > 4000) points.erase(points.begin());
        if (!dres.multi) own.add(ctx.em[0], ctx.em[1], pw[0], pw[1]);
        if (onPoint) onPoint(pt);
    }
};

// ---- exact robot-vs-world collision: deepest penetration of any outline part into any object (mm, 0 = clear)
inline double Engine::robot_pen(double x, double y, double yawDeg) const {
    struct Part2 { bool cyl; double cx, cy, hx, hy, r, yaw, z0, z1; };
    const double yr = yawDeg * D2R, c = std::cos(yr), s = std::sin(yr);
    std::vector<Part2> parts{{true, x, y, 0, 0, P.headR, 0, P.mount[2] + 30, P.mount[2] + 80}};
    if (P.robotBody) for (const auto &b : P.body) parts.push_back({b.cyl, x + c * b.cx - s * b.cy, y + s * b.cx + c * b.cy, b.hx, b.hy, b.r, yr, b.z0, b.z1});
    auto proj = [](double cx, double cy, double hx, double hy, double yaw, double ax, double ay) {
        const double c2 = std::cos(yaw), s2 = std::sin(yaw), m = cx * ax + cy * ay, r = hx * std::fabs(c2 * ax + s2 * ay) + hy * std::fabs(-s2 * ax + c2 * ay); return std::array<double, 2>{m - r, m + r}; };
    auto boxbox = [&](const Part2 &a, const Obj &b) {
        double best = 1e9; const double axs[4][2] = {{std::cos(a.yaw), std::sin(a.yaw)}, {-std::sin(a.yaw), std::cos(a.yaw)}, {std::cos(b.yaw), std::sin(b.yaw)}, {-std::sin(b.yaw), std::cos(b.yaw)}};
        for (auto &axv : axs) { const auto pa = proj(a.cx, a.cy, a.hx, a.hy, a.yaw, axv[0], axv[1]), pb = proj(b.cx, b.cy, b.hx, b.hy, b.yaw, axv[0], axv[1]);
            const double ov = std::min(pa[1], pb[1]) - std::max(pa[0], pb[0]); if (ov <= 0) return 0.0; best = std::min(best, ov); }
        return best; };
    auto circbox = [](double ccx, double ccy, double r, double bcx, double bcy, double bhx, double bhy, double byaw) {
        const double c2 = std::cos(-byaw), s2 = std::sin(-byaw), dx = ccx - bcx, dy = ccy - bcy, lx = c2 * dx - s2 * dy, ly = s2 * dx + c2 * dy;
        const double qx = std::clamp(lx, -bhx, bhx), qy = std::clamp(ly, -bhy, bhy), d = std::hypot(lx - qx, ly - qy);
        return d > 0 ? std::max(0.0, r - d) : r + std::min(bhx - std::fabs(lx), bhy - std::fabs(ly)); };
    double worst = 0;
    for (const auto &ob : scene.objs) {
        if (ob.self) continue;
        for (const auto &pt : parts) {
            if (pt.z1 <= ob.z0 || pt.z0 >= ob.z1) continue;
            double pen;
            if (!ob.cyl) pen = pt.cyl ? circbox(pt.cx, pt.cy, pt.r, ob.cx, ob.cy, ob.hx, ob.hy, ob.yaw) : boxbox(pt, ob);
            else pen = pt.cyl ? std::max(0.0, pt.r + ob.r - std::hypot(pt.cx - ob.cx, pt.cy - ob.cy)) : circbox(ob.cx, ob.cy, ob.r, pt.cx, pt.cy, pt.hx, pt.hy, pt.yaw);
            worst = std::max(worst, pen);
        }
    }
    return worst;
}

// ---------------------------------------------------------------- calibration maths (same as CAL in the JS engine)
struct ColourCal { std::array<double, 3> gain{}; std::array<double, 4> white{}; std::map<std::string, std::array<double, 4>> cents;
    std::array<double, 4> feat(const std::array<int, 4> &v) const { const double r = v[0] * gain[0], g = v[1] * gain[1], b = v[2] * gain[2], s = r + g + b + 1e-9;
        return {r / s, g / s, b / s, std::log10(std::max(1, v[3]) / std::max(1.0, white[3]))}; } };
inline ColourCal colour_cal(const std::map<std::string, std::vector<std::array<int, 4>>> &samples) {
    ColourCal c; auto mean = [](const std::vector<std::array<int, 4>> &a) { std::array<double, 4> m{}; for (auto &v : a) for (int i = 0; i < 4; ++i) m[i] += v[i]; for (auto &x : m) x /= std::max<size_t>(1, a.size()); return m; };
    c.white = mean(samples.at("white")); for (int i = 0; i < 3; ++i) c.gain[i] = c.white[3] / std::max(1.0, c.white[i]);
    for (const auto &[k, v] : samples) { std::array<double, 4> m{}; for (auto &x : v) { const auto f = c.feat(x); for (int i = 0; i < 4; ++i) m[i] += f[i]; } for (auto &x : m) x /= std::max<size_t>(1, v.size()); c.cents[k] = m; }
    return c;
}
inline std::string colour_classify(const ColourCal &c, const std::array<int, 4> &v) {
    const auto f = c.feat(v); std::string best; double bd = 1e9;
    for (const auto &[k, m] : c.cents) { const double d = std::sqrt(std::pow(f[0] - m[0], 2) + std::pow(f[1] - m[1], 2) + std::pow(f[2] - m[2], 2) + std::pow(0.5 * (f[3] - m[3]), 2)); if (d < bd) { bd = d; best = k; } }
    return best;
}
struct LineCal { std::vector<double> lo, hi, ys; double rms = NAN, maxErr = NAN;
    std::optional<double> est(const std::vector<int> &codes) const { double sw = 0, sx = 0;
        for (size_t i = 0; i < codes.size() && i < lo.size(); ++i) { const double dk = std::clamp((hi[i] - codes[i]) / std::max(1.0, hi[i] - lo[i]), 0.0, 1.0), w = dk > 0.15 ? dk : 0; sw += w; sx += w * ys[i]; }
        if (sw > 0.3) return sx / sw; return {}; } };
inline LineCal line_cal(const std::vector<std::pair<double, std::vector<int>>> &sweep, const std::vector<double> &ys) {
    LineCal L; L.ys = ys; L.lo.assign(ys.size(), 1e9); L.hi.assign(ys.size(), -1e9);
    for (auto &[tr, codes] : sweep) for (size_t i = 0; i < codes.size(); ++i) { L.lo[i] = std::min(L.lo[i], static_cast<double>(codes[i])); L.hi[i] = std::max(L.hi[i], static_cast<double>(codes[i])); }
    double edge = 0; for (double y : ys) edge = std::max(edge, std::fabs(y));
    double s2 = 0, mx = 0; int n = 0;
    for (auto &[tr, codes] : sweep) if (std::fabs(tr) < edge - 2) if (const auto e = L.est(codes)) { const double er = *e - tr; s2 += er * er; mx = std::max(mx, std::fabs(er)); ++n; }
    if (n) { L.rms = std::sqrt(s2 / n); L.maxErr = mx; }
    return L;
}

} // namespace perabots::sim

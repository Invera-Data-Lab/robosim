// Headless cross-check of the C++ engine against the JS engine (cad/sim/sim_engine.js): same scenarios, same settings.
// make check   (compare with: make check-js)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include <random>
#include <string>
#include <vector>
import perabots.sim.scene;
import perabots.sim.engine;
using namespace perabots::sim;

int main(int argc, char **argv) {
    const std::string dir = argc > 1 ? argv[1] : "robots/design5l";
    std::ifstream f(dir + "/robot.json"); const auto J = nlohmann::json::parse(f); const auto &o = J["optics"];
    Geo g; auto v3 = [&](const char *k) { return V3{o[k][0], o[k][1], o[k][2]}; };
    g.laserO = v3("laserO"); g.laserDir = v3("laserDir"); g.lensC = v3("lensC"); g.camAxis = v3("camAxis"); g.camY = v3("camY");
    g.f = o["f"]; g.focus = o["focus"]; g.lensD = o["lensD"]; g.imgR = o["imgR"]; g.slitH = o["slitH"]; g.optZ = o["optZ"]; g.J = o["J"];
    const auto &L = J["lidar"]; const double modZ = L["moduleZ"], optZ = L["optZ"], lo = L["beamLo"];
    auto base = [&](const std::string &scene, bool win, bool cal) {
        Opts p; p.scene = scene; p.mount[2] = modZ; p.robotBody = true; p.casters = 2; p.ratio = L["gearRatio"]; p.revPerS = 3.1; p.cylLens = true;
        for (const auto &b : J["footprint"]) p.body.push_back({b.value("cyl", false), b["cx"], b["cy"], b.value("hx", 0.0), b.value("hy", 0.0), b.value("r", 0.0), b["z0"], b["z1"], b.value("name", "")});
        p.headR = double(L["window"]["ro"]) + 1.6; p.window.on = win; p.window.ri = L["window"]["ri"]; p.window.ro = L["window"]["ro"]; p.window.z0 = L["window"]["z0"]; p.window.z1 = L["window"]["z1"];
        p.calibrated = cal; p.ambOnce = true; p.ambStep = 6; p.subSamples = 2; p.roiReadout = true; p.dtMech = 60e-6; p.clockHz = 4e6; p.adcRate = 3.6e6; p.tol.laserZ = 72 - modZ - optZ;
        return p; };
    for (auto [scene, win, cal] : {std::tuple{"box", false, false}, {"box", true, false}, {"box", true, true}, {"maze", true, true}}) {
        Engine E(g, base(scene, win, cal)); const auto t0 = std::chrono::steady_clock::now();
        while (E.t < 3) E.advance(E.t + 0.003);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 3;
        const auto s = E.stats();
        std::printf("%-5s window %-3s cal %-3s: points %5d  rms %6.2f  bias %7.2f  drop %4.1f%%  head %.2f rev/s  | %4.0f ms per sim-s\n", scene, win ? "on" : "off", cal ? "yes" : "no", s.points, s.rmsErr, s.rangeBias, 100 * s.dropout, E.rev_per_s(), ms);
    }
    // explore + random ramming: the robot must never end up inside a wall
    for (int mode = 0; mode < 2; ++mode) {
        Opts p = base("maze", true, true); p.explore = mode == 1; p.subSamples = 1; p.driveSpeed = 160; Engine E(g, p);
        std::mt19937 rng(3); std::uniform_real_distribution<double> U(0, 1); double cmdT = 0, worst = 0; int bad = 0, checks = 0, k = 0;
        if (mode == 0) E.manualDrive = true;
        while (E.t < (mode ? 45 : 40)) {
            if (mode == 0 && E.t >= cmdT) { const double r = U(rng); E.cmdV = r < 0.55 ? 300 : r < 0.75 ? -250 : 0; E.cmdW = r > 0.45 ? (U(rng) < 0.5 ? 120 : -120) : 0; cmdT = E.t + 0.3 + 1.2 * U(rng); }
            E.advance(E.t + 0.003); if (++k % 5) continue;
            ++checks; const double pen = E.robot_pen(E.P.mount[0], E.P.mount[1], E.P.mountYaw); if (pen > 0.3) ++bad; worst = std::max(worst, pen);
        }
        std::printf("%-8s: %d/%d checks inside a wall, deepest %.1f mm%s%s\n", mode ? "explore" : "manual", bad, checks, worst, mode ? " | " : "", mode ? E.ex.msg.c_str() : "");
    }
    return 0;
}

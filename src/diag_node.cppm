// Virtual Design 5L diagnostic nodes (PBDP, common/diag/PROTOCOL.md): the main board (0x01, gateway) and the LiDAR head
// board (0x02, behind the slip ring), running the SAME service code as the firmware (stm32h7/app/diag/pbdiag_service.hpp).
// Values come from the running simulation; the monitors implement the dictionary's "check" rules; faults are injected
// either into the physics (spin motor, belt, laser, window, lift servo) or into what a sensor reports (encoders, CCD,
// battery, line / colour sensors, camera, slip ring). A tester (studio, pbdp.py) talks to it over UDP, the same protocol
// as the SIL simulator's control socket: "pbdp <hex>" in, "pbdp_rsp <hex>" out; "fault <name> 0|1" injects a fault.
module;
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <optional>
#include <string>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mstcpip.h>
#ifndef SIO_UDP_CONNRESET
#define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
#endif
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif
#include "diag/pbdiag_service.hpp"

export module perabots.sim.diag;
import perabots.sim.engine;

// UDP socket calls that differ between Winsock and POSIX (module-local, not exported)
namespace robosim_net {
#ifdef _WIN32
using sock_t = SOCKET; using socklen_t = int;
inline constexpr sock_t kNoSock = INVALID_SOCKET;
inline bool startup() { static const bool ok = [] { WSADATA d; return WSAStartup(MAKEWORD(2, 2), &d) == 0; }(); return ok; }
inline void close_sock(sock_t s) { closesocket(s); }
inline void set_nonblocking(sock_t s) {
    u_long on = 1; ioctlsocket(s, FIONBIO, &on);
    BOOL off = FALSE; DWORD n = 0;   // a tester that went away must not make recvfrom fail with WSAECONNRESET
    WSAIoctl(s, SIO_UDP_CONNRESET, &off, sizeof off, nullptr, 0, &n, nullptr, nullptr);
}
#else
using sock_t = int; using ::socklen_t;
inline constexpr sock_t kNoSock = -1;
inline bool startup() { return true; }
inline void close_sock(sock_t s) { close(s); }
inline void set_nonblocking(sock_t s) { fcntl(s, F_SETFL, O_NONBLOCK); }
#endif
}

export namespace perabots::sim {
namespace pd = perabots::diag;

// ---------------------------------------------------------------- the faults (UI order)
struct FaultDef { const char *key, *label, *where; };
inline const FaultDef kFaults[] = {
    {"enc_dead_l", "Left wheel encoder dead", "sensor"},       {"enc_dead_r", "Right wheel encoder dead", "sensor"},
    {"spin_weak", "Spin motor worn (low torque)", "physics"},  {"belt_slip", "Spin belt slipping", "physics"},
    {"index_dead", "Head index sensor dead", "sensor"},        {"ccd_unplugged", "CCD FFC unplugged", "sensor"},
    {"ccd_noisy", "CCD noisy (bad ground)", "sensor"},         {"laser_open", "Laser open circuit", "physics"},
    {"laser_weak", "Laser weak (aged diode)", "physics"},      {"window_dirty", "Window ring dirty / scratched", "physics"},
    {"lift_stall", "Laser lift servo stalled", "physics"},     {"battery_low", "Battery low (6.6 V)", "sensor"},
    {"cell_imbalance", "Cell imbalance (0.3 V)", "sensor"},    {"rail_5v_low", "5 V buck sagging (4.5 V)", "sensor"},
    {"qre_stuck", "Line sensor channel 6 stuck", "sensor"},    {"tcs_no_ack", "Colour sensor 3 no I2C ACK", "sensor"},
    {"camera_dead", "Camera gives no frames", "sensor"},       {"head_link_lost", "Slip ring open (head link lost)", "sensor"},
    {"slipring_noise", "Slip ring noisy (CRC errors)", "sensor"},
};
inline constexpr int kNumFaults = sizeof(kFaults) / sizeof(kFaults[0]);

// what the app gives the node each frame (things that live in the app, not in the engine)
struct HostIn {
    double laserZ = 0, laserCmd = 0;                 // laser height and its command (mm)
    std::vector<int> qre; std::vector<std::array<int, 4>> tcs;   // floor sensors (true readings)
    bool floorCalibrated = false; double camTilt = 0; double laserPmW = 1; bool autoExposure = true;
};
// what the node asks the app to do (actuator tests); the app applies these every frame
struct HostOut {
    bool driveOverride = false;                      // a wheel test owns the drive (arrow keys ignored)
    std::optional<double> laserZ, camTilt;           // set by laser_height / camera_tilt actuator tests
    uint32_t led = 0; bool ledOn = false;
};

// ---------------------------------------------------------------- shared plant model (ASSUMED values, documented)
struct Plant {
    // N20 1:100 with a 7-pulse hall encoder, x4 decoding = 2800 counts per wheel turn; wheel D 43 mm
    static constexpr double kCountsPerMm = 2800.0 / (M_PI * 43.0), kVmax = 300.0, kHalfTrack = 54.5;
    bool fault[kNumFaults]{};
    bool on(const char *k) const { for (int i = 0; i < kNumFaults; ++i) if (!std::strcmp(kFaults[i].key, k)) return fault[i]; return false; }
    // live values (updated in tick)
    double vl = 0, vr = 0, pwmL = 0, pwmR = 0, curL = 0, curR = 0, encL = 0, encR = 0;    // mm/s, -1..1, A, counts (true)
    int32_t encLrep = 0, encRrep = 0;                                                       // what the encoder inputs read
    double gyro = 0, heading = 0, tilt = 0, packV = 8.0, cell1 = 4.0, cell2 = 4.0, packI = 0, rail5 = 5.05, rail33 = 3.30;
    double revS = 0, duty = 0, spinI = 0; double lastIdxMs = 0; int lastRevs = -1; double idxPeriodUs = 0;
    double ccdPeak = 0, ccdMad = 0, ccdDark = 0, laserPulse = 0, laserMa = 0, dropout = 0, pps = 0, headAngle = 0;
    uint32_t dropSat = 0, dropMulti = 0, dropPhantom = 0;
    double ghostRatio = 0;
    uint32_t slipFrames = 0, slipCrc = 0; std::vector<int> qre; std::vector<std::array<int, 4>> tcs; int camFps = 30;
    bool calibrated = false; double camTilt = 0, laserZ = 0, laserCmd = 0; bool spinning = false; double target = 0;
};

// ---------------------------------------------------------------- one node's board (NodeApp)
class VirtualDiag {
public:
    Plant pl; HostOut out; int port = 47020; std::string status = "off";
    VirtualDiag() : mainApp_(*this, true), headApp_(*this, false),
                    main_(pd::kNode_main, 0, mainApp_, 0x4B415449u), head_(pd::kNode_head, 1, headApp_, 0x4B415449u) {}
    ~VirtualDiag() { if (sock_ != robosim_net::kNoSock) robosim_net::close_sock(sock_); }

    bool open(int p) {
        port = p; if (!robosim_net::startup()) { status = "no socket"; return false; }
        sock_ = socket(AF_INET, SOCK_DGRAM, 0); if (sock_ == robosim_net::kNoSock) { status = "no socket"; return false; }
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(static_cast<uint16_t>(p)); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(sock_, reinterpret_cast<sockaddr *>(&a), sizeof a) < 0) { robosim_net::close_sock(sock_); sock_ = robosim_net::kNoSock; status = "UDP " + std::to_string(p) + " busy"; return false; }
        robosim_net::set_nonblocking(sock_); status = "UDP " + std::to_string(p) + " (127.0.0.1)";
        main_.begin(0, pd::fw::Service::kResetPowerOn); head_.begin(0, pd::fw::Service::kResetPowerOn); return true;
    }
    void set_fault(int i, bool v) { if (i >= 0 && i < kNumFaults) pl.fault[i] = v; }
    void reset(uint8_t reason) { pendingReset_ = reason; }
    uint8_t dtc_status(uint32_t code) const { return std::max(main_.dtc_status(code), head_.dtc_status(code)); }
    std::string failing_names() const { std::string s; for (const auto &d : pd::kDtcs) if (dtc_status(d.code) & 1) s += (s.empty() ? "" : ", ") + std::string(d.name); return s; }
    int active_dtcs() const { int n = 0; for (const auto &d : pd::kDtcs) n += dtc_status(d.code) & 1; return n; }
    double tester_age_s() const { return lastRx_ < 0 ? -1 : (nowMs_ - lastRx_) / 1000.0; }
    uint32_t frames() const { return rxFrames_; }

    // once per app frame, after the engine advanced. dtSim = sim seconds that passed (0 when paused)
    void tick(Engine &E, const HostIn &h, double dtSim, double dtReal) {
        nowMs_ += dtReal * 1000;                                     // service clock: real time (tester timeouts are real)
        const uint32_t now = static_cast<uint32_t>(nowMs_);
        if (pendingReset_ != 0xFF) { main_.begin(now, pendingReset_); head_.begin(now, pendingReset_); pendingReset_ = 0xFF; }
        apply_physics_faults(E, h);
        if (dtSim > 0) { sample(E, h, dtSim); routines(E, dtSim); }
        drive(E);
        simMs_ += dtSim * 1000;
        if (simMs_ - lastMon_ >= 100) { lastMon_ = simMs_; monitors(now); }
        main_.tick(now); if (!pl.on("head_link_lost")) head_.tick(now);
        poll(now);
    }
    // the drive command of a wheel actuator test or routine (mm/s per wheel); nullopt = not under test
    std::optional<std::array<double, 2>> wheelCmd;

private:
    // ------------------------------------------------ the two boards
    struct Board : pd::fw::NodeApp {
        VirtualDiag &V; bool isMain;
        Board(VirtualDiag &v, bool m) : V(v), isMain(m) {}
        bool read_did(uint16_t id, uint8_t *o, uint16_t size) override { return V.read_did(isMain, id, o, size); }
        bool io_safe(uint16_t id) override { return !(id == pd::IO_drive_wheel && V.rt_.id == pd::RT_wheel_encoder_test && V.rt_.state == 1); }
        uint8_t io_adjust(uint16_t id, const uint8_t *p, uint16_t n) override { return V.io_adjust(id, p, n); }
        void io_return(uint16_t id) override { V.io_return(id); }
        uint8_t routine_start(uint16_t id, const uint8_t *, uint16_t) override { return V.rt_start(isMain, id); }
        uint8_t routine_stop(uint16_t id) override { if (V.rt_.id != id) return 0; V.rt_.state = 3; V.wheelCmd.reset(); return 0; }
        uint8_t routine_results(uint16_t id, uint8_t *out, uint16_t cap, uint16_t &len, uint8_t &state) override { return V.rt_results(id, out, cap, len, state); }
        void reset(uint8_t) override { V.pendingReset_ = pd::fw::Service::kResetSoftware; }
        bool forward(uint8_t dst, const uint8_t *w, size_t n) override { return V.forward(dst, w, n); }
        void send_event(const uint8_t *w, size_t n) override { V.send(w, n); }
        void persist(const uint8_t *b, size_t n) override { auto &m = isMain ? V.memMain_ : V.memHead_; m.assign(b, b + n); }
        size_t restore(uint8_t *b, size_t cap) override { auto &m = isMain ? V.memMain_ : V.memHead_; if (m.size() != cap) return 0; std::memcpy(b, m.data(), cap); return cap; }
    };
    Board mainApp_, headApp_; pd::fw::Service main_, head_;
    std::vector<uint8_t> memMain_, memHead_;
    robosim_net::sock_t sock_ = robosim_net::kNoSock; sockaddr_in peer_{}; bool hasPeer_ = false; double nowMs_ = 0, simMs_ = 0, lastMon_ = 0, lastRx_ = -1; uint32_t rxFrames_ = 0;
    uint8_t pendingReset_ = 0xFF; std::deque<std::vector<uint8_t>> toSend_;
    const Engine *eng_ = nullptr; double vs0_ = 5, fmax0_ = 0; bool laserTest_ = false; double laserTestFrac_ = 0;
    std::optional<std::array<double, 2>> ioWheel_; double ioSpin_ = -1;
    struct Pose { double x, y, yaw; }; std::optional<Pose> lastPose_;
    // windows for the monitors
    std::deque<std::vector<int>> qreHist_; uint32_t att0_ = 0, ok0_ = 0, ghost0_ = 0; double winT_ = 0; std::deque<std::pair<uint32_t, uint32_t>> crcHist_;
    double liftOffT_ = 0, eL0 = 0, eR0 = 0;
    struct Rt { uint16_t id = 0; uint8_t state = 0; int phase = -1; double t0 = 0, start = 0; double res[4]{}; double acc[4]{}; int n = 0; } rt_;

    // ------------------------------------------------ physics-side faults + the actuator tests that move the robot
    void apply_physics_faults(Engine &E, const HostIn &h) {
        if (eng_ != &E) { eng_ = &E; vs0_ = E.mech.Vs; fmax0_ = E.mech.Fmax; lastPose_.reset(); }
        E.mech.Vs = pl.on("spin_weak") ? 0.45 * vs0_ : vs0_;
        E.mech.Fmax = pl.on("belt_slip") ? 0.12 * fmax0_ : fmax0_;
        E.P.laserP = (pl.on("laser_open") || pl.on("head_link_lost") ? 0.0 : pl.on("laser_weak") ? 0.12 : 1.0) * h.laserPmW * 1e-3;
        E.WIN.haze = pl.on("window_dirty") ? 0.12 : E.P.window.haze;
        if (ioSpin_ >= 0) { E.P.revPerS = ioSpin_; E.P.spin = ioSpin_ > 0; }
        if (laserTest_) { E.P.autoExposure = false; E.laserFrac = std::max(2e-4, laserTestFrac_); } else E.P.autoExposure = h.autoExposure;
        out.driveOverride = wheelCmd.has_value() || ioWheel_.has_value();
    }
    void drive(Engine &E) {
        std::optional<std::array<double, 2>> w = wheelCmd ? wheelCmd : ioWheel_;
        if (!w) return;
        if (!E.manualDrive) { E.manualDrive = true; E.man.started = false; E.P.explore = false; }
        E.cmdV = ((*w)[0] + (*w)[1]) / 2; E.cmdW = ((*w)[1] - (*w)[0]) / (2 * Plant::kHalfTrack) * 180 / M_PI;
    }

    // ------------------------------------------------ the plant: what the sensors read
    void sample(Engine &E, const HostIn &h, double dt) {
        auto &p = pl;
        const Pose cur{E.P.mount[0], E.P.mount[1], E.P.mountYaw};
        double v = 0, wz = 0;
        if (lastPose_) {
            const double dx = cur.x - lastPose_->x, dy = cur.y - lastPose_->y, h0 = lastPose_->yaw * M_PI / 180;
            v = (dx * std::cos(h0) + dy * std::sin(h0)) / dt; double dyaw = cur.yaw - lastPose_->yaw; while (dyaw > 180) dyaw -= 360; while (dyaw < -180) dyaw += 360; wz = dyaw / dt;
        }
        lastPose_ = cur;
        const double w = wz * M_PI / 180; p.vl = v - w * Plant::kHalfTrack; p.vr = v + w * Plant::kHalfTrack;
        // the motor commands: from the drive (manual / explore / test). Commanded wheel speeds -> PWM; a blocked robot keeps its PWM
        double cl = p.vl, cr = p.vr;
        if (E.manualDrive) { const double cw = E.cmdW * M_PI / 180; cl = E.cmdV - cw * Plant::kHalfTrack; cr = E.cmdV + cw * Plant::kHalfTrack; }
        p.pwmL = std::clamp(cl / Plant::kVmax, -1.0, 1.0); p.pwmR = std::clamp(cr / Plant::kVmax, -1.0, 1.0);
        const bool stalled = E.manualDrive && E.man.bumped > 0 && E.t - E.man.bumped < 0.3;
        auto cur_of = [&](double pwm, double vw) { const double emf = std::fabs(vw) / Plant::kVmax; return 0.06 + 0.9 * std::max(0.0, std::fabs(pwm) - emf) + 0.12 * std::fabs(pwm); };
        p.curL = stalled ? 0.06 + 0.9 * std::fabs(p.pwmL) : cur_of(p.pwmL, p.vl); p.curR = stalled ? 0.06 + 0.9 * std::fabs(p.pwmR) : cur_of(p.pwmR, p.vr);
        p.encL += p.vl * dt * Plant::kCountsPerMm; p.encR += p.vr * dt * Plant::kCountsPerMm;
        if (!p.on("enc_dead_l")) p.encLrep = static_cast<int32_t>(std::lround(p.encL));
        if (!p.on("enc_dead_r")) p.encRrep = static_cast<int32_t>(std::lround(p.encR));
        p.gyro = wz; p.heading = cur.yaw; p.tilt = E.pitch_deg();
        // head spin
        p.spinning = E.P.spin; p.target = E.P.revPerS; p.revS = E.P.spin ? E.rev_per_s() : 0; p.duty = E.mech.duty; p.spinI = std::fabs(E.mech.current);
        if (E.mech.revs != p.lastRevs) { p.lastRevs = E.mech.revs; if (!p.on("index_dead")) { p.lastIdxMs = simMs_; p.idxPeriodUs = E.mech.period ? *E.mech.period * 1e6 : 0; } }
        p.headAngle = std::fmod(std::fmod(E.mech.thh * 180 / M_PI, 360) + 360, 360);
        // battery (2S 18650, 0.15 ohm pack): rest 8.0 V; the loads are the measured currents
        p.packI = 0.18 + p.curL + p.curR + p.spinI + (E.P.laserP > 0 ? 0.03 : 0);
        const double rest1 = p.on("battery_low") ? 3.33 : 4.00, rest2 = rest1 - (p.on("cell_imbalance") ? 0.30 : 0.01);
        p.cell1 = rest1 - p.packI * 0.075; p.cell2 = rest2 - p.packI * 0.075; p.packV = p.cell1 + p.cell2;
        p.rail5 = p.on("rail_5v_low") ? 4.50 : 5.05 - 0.02 * p.packI; p.rail33 = 3.30;
        // CCD / laser (head)
        const bool unpl = p.on("ccd_unplugged"); p.laserPulse = 100 * E.laserFrac;
        p.laserMa = E.P.laserP > 0 ? 8 + 22 * E.laserFrac : 0.3;
        if (E.lastFrame && !E.lastFrame->laserOn && !E.lastFrame->codes.empty()) { double s = 0; for (auto c : E.lastFrame->codes) s += c; p.ccdDark = unpl ? 0 : s / E.lastFrame->codes.size(); }
        if (E.lastOn) { p.ccdPeak = unpl ? 0 : E.lastOn->det.peak + E.lastOn->det.base; p.ccdMad = unpl ? 0 : E.lastOn->det.mad + (p.on("ccd_noisy") ? 9.0 : 0.0); }
        const Stats s = E.stats(); winT_ += dt;
        if (winT_ >= 1.0) {
            const uint32_t att = s.attempts, ok = s.points, gh = s.multi + s.phantom;
            const double da = att >= att0_ ? att - att0_ : att, dok = ok >= ok0_ ? ok - ok0_ : ok, dg = gh >= ghost0_ ? gh - ghost0_ : gh;
            p.dropout = da > 0 ? 100 * (1 - dok / da) : (E.P.spin ? 100 : 0); p.pps = (unpl ? 0 : dok) / winT_; p.ghostRatio = da > 0 ? dg / da : 0;
            if (unpl) p.dropout = 100;
            att0_ = att; ok0_ = ok; ghost0_ = gh; winT_ = 0;
        }
        p.dropSat = s.sat; p.dropMulti = s.multi; p.dropPhantom = s.phantom;
        // slip ring: ~1 kHz frames, 3 % CRC errors when noisy
        if (!p.on("head_link_lost")) { const uint32_t n = static_cast<uint32_t>(std::lround(1000 * dt)); p.slipFrames += n; if (p.on("slipring_noise")) p.slipCrc += (n * 3 + 50) / 100; }
        // floor + camera + misc
        p.qre = h.qre; if (p.qre.size() > 5 && p.on("qre_stuck")) p.qre[5] = 1830;
        p.tcs = h.tcs; if (p.tcs.size() > 2 && p.on("tcs_no_ack")) p.tcs[2] = {0, 0, 0, 0};
        p.camFps = p.on("camera_dead") ? 0 : 30; p.calibrated = h.floorCalibrated; p.camTilt = h.camTilt; p.laserZ = h.laserZ; p.laserCmd = h.laserCmd;
        if (p.on("lift_stall")) p.laserZ = h.laserZ;            // the app freezes the lift (see main.cpp)
    }

    // ------------------------------------------------ the monitors (dictionary "check" rules), every 100 ms of sim time
    void monitors(uint32_t now) {
        auto &p = pl; auto R = [&](uint32_t c, bool f, bool head = false) { (head ? head_ : main_).report(c, f, now); };
        if (p.spinning && simMs_ > 3000) R(pd::DTC_LIDAR_SPIN_UNDERSPEED, p.revS < 0.8 * p.target);
        if (p.duty > 0.4 && simMs_ > 3000) R(pd::DTC_LIDAR_NO_INDEX, simMs_ - p.lastIdxMs > 2000);
        // per 100 ms: counts expected from the PWM (what the firmware knows) vs what the encoder counted. A stalled wheel
        // also fails this (as on the real robot); the freeze frame's motor current tells the two apart
        const double dEL = p.encLrep - eL0, dER = p.encRrep - eR0; eL0 = p.encLrep; eR0 = p.encRrep;
        const double xL = p.pwmL * Plant::kVmax * 0.1 * Plant::kCountsPerMm, xR = p.pwmR * Plant::kVmax * 0.1 * Plant::kCountsPerMm;
        if (std::fabs(p.pwmL) > 0.5) R(pd::DTC_ENCODER_MISMATCH_L, std::fabs(dEL) < 0.2 * std::fabs(xL));
        if (std::fabs(p.pwmR) > 0.5) R(pd::DTC_ENCODER_MISMATCH_R, std::fabs(dER) < 0.2 * std::fabs(xR));
        R(pd::DTC_MOTOR_OVERCURRENT, p.curL > 0.7 || p.curR > 0.7);
        R(pd::DTC_BATTERY_LOW, p.packV < 6.8); R(pd::DTC_BATTERY_CRITICAL, p.packV < 6.2 || std::min(p.cell1, p.cell2) < 3.0);
        if (p.packI < 0.4) R(pd::DTC_CELL_IMBALANCE, std::fabs(p.cell1 - p.cell2) > 0.15);
        R(pd::DTC_RAIL_5V_OUT_OF_RANGE, p.rail5 < 4.75 || p.rail5 > 5.25);
        if (p.qre.size() >= 16) {                                         // a channel that stays flat while the others swing
            qreHist_.push_back(p.qre); if (qreHist_.size() > 20) qreHist_.pop_front();
            int stuck = 0, swing = 0;
            for (size_t k = 0; k < 16; ++k) { int lo = 1 << 30, hi = -1; for (auto &q : qreHist_) { lo = std::min(lo, q[k]); hi = std::max(hi, q[k]); } if (hi - lo < 30) ++stuck; else if (hi - lo > 500) ++swing; }
            if (swing >= 8) R(pd::DTC_LINE_CHANNEL_STUCK, stuck > 0);
        }
        R(pd::DTC_COLOUR_SENSOR_NO_ACK, p.on("tcs_no_ack"));
        R(pd::DTC_FLOOR_CAL_MISSING, !p.calibrated);
        R(pd::DTC_HEAD_LINK_LOST, p.on("head_link_lost"));
        crcHist_.push_back({p.slipFrames, p.slipCrc}); if (crcHist_.size() > 100) crcHist_.pop_front();
        if (crcHist_.size() >= 10) { const double fr = crcHist_.back().first - crcHist_.front().first, er = crcHist_.back().second - crcHist_.front().second; if (fr > 0) R(pd::DTC_HEAD_LINK_CRC, er > 0.01 * fr); }
        R(pd::DTC_CAMERA_NO_FRAMES, p.camFps == 0);
        if (p.on("head_link_lost")) return;                               // the head board is unpowered / unreachable
        if (p.laserPulse > 99) R(pd::DTC_CCD_NO_SIGNAL, p.laserMa > 5 && p.ccdPeak - p.ccdDark < 50, true);
        R(pd::DTC_CCD_NOISE_HIGH, p.ccdMad > 8, true);
        R(pd::DTC_LASER_OPEN, p.laserMa < 5, true);
        if (p.laserPulse > 99 && p.laserMa > 5 && p.ccdPeak > 0) R(pd::DTC_LASER_WEAK, p.ccdPeak - p.ccdDark < 0.3 * 0.55 * 3900, true);
        if (p.spinning && simMs_ > 3000) R(pd::DTC_WINDOW_GHOST_HIGH, p.ghostRatio > 0.25, true);
        if (std::fabs(p.laserZ - p.laserCmd) > 2) liftOffT_ += 0.1; else liftOffT_ = 0;
        R(pd::DTC_LIFT_SERVO_STALL, liftOffT_ >= 0.5, true);
        if (p.spinning && simMs_ > 3000) R(pd::DTC_DROPOUT_HIGH, p.dropout > 20, true);
    }

    // ------------------------------------------------ DIDs
    static void str(uint8_t *o, uint16_t n, const char *s) { std::memset(o, 0, n); std::memcpy(o, s, std::min<size_t>(std::strlen(s), n)); }
    static int16_t i16(double v) { return static_cast<int16_t>(std::clamp(std::lround(v), -32768L, 32767L)); }
    static uint16_t u16(double v) { return static_cast<uint16_t>(std::clamp(std::lround(v), 0L, 65535L)); }
    bool read_did(bool isMain, uint16_t id, uint8_t *o, uint16_t size) {
        using namespace pd; const auto &p = pl;
        switch (id) {
            case DID_part_number: str(o, size, isMain ? "KATI-D5L-MAIN" : "KATI-D5L-HEAD"); return true;
            case DID_fw_version: str(o, size, "robosim 0.3"); return true;
            case DID_fw_hash: str(o, size, "virtual"); return true;
            case DID_serial: str(o, size, isMain ? "ROBOSIM-MAIN-0001" : "ROBOSIM-HEAD-0001"); return true;
            case DID_hw_rev: o[0] = 5; return true;
            case DID_mcu_temp: put_u16(o, static_cast<uint16_t>(i16((isMain ? 38.0 : 41.0) * 10))); return true;
        }
        if (isMain) switch (id) {
            case DID_battery_voltage: put_u16(o, u16(p.packV * 1000)); return true;
            case DID_cell1_voltage: put_u16(o, u16(p.cell1 * 1000)); return true;
            case DID_cell2_voltage: put_u16(o, u16(p.cell2 * 1000)); return true;
            case DID_battery_current: put_u16(o, static_cast<uint16_t>(i16(p.packI * 1000))); return true;
            case DID_rail_5v: put_u16(o, u16(p.rail5 * 1000)); return true;
            case DID_rail_3v3: put_u16(o, u16(p.rail33 * 1000)); return true;
            case DID_power_switches: o[0] = 0x0F; return true;
            case DID_wheel_speed_l: put_u16(o, static_cast<uint16_t>(i16(p.vl * 10))); return true;
            case DID_wheel_speed_r: put_u16(o, static_cast<uint16_t>(i16(p.vr * 10))); return true;
            case DID_encoder_l: put_u32(o, static_cast<uint32_t>(p.encLrep)); return true;
            case DID_encoder_r: put_u32(o, static_cast<uint32_t>(p.encRrep)); return true;
            case DID_motor_current_l: put_u16(o, static_cast<uint16_t>(i16(p.curL * 1000))); return true;
            case DID_motor_current_r: put_u16(o, static_cast<uint16_t>(i16(p.curR * 1000))); return true;
            case DID_head_rev_s: put_u16(o, u16(p.revS * 1000)); return true;
            case DID_spin_duty: o[0] = static_cast<uint8_t>(std::clamp(p.duty * 100, 0.0, 100.0)); return true;
            case DID_spin_current: put_u16(o, static_cast<uint16_t>(i16(p.spinI * 1000))); return true;
            case DID_imu_gyro_z: put_u16(o, static_cast<uint16_t>(i16(p.gyro * 100))); return true;
            case DID_imu_heading: { double hd = std::fmod(p.heading, 360); if (hd > 180) hd -= 360; if (hd < -180) hd += 360; put_u16(o, static_cast<uint16_t>(i16(hd * 100))); return true; }
            case DID_imu_tilt: put_u16(o, static_cast<uint16_t>(i16(p.tilt * 100))); return true;
            case DID_line_raw: if (p.qre.size() < 16) return false; for (int k = 0; k < 16; ++k) put_u16(o + 2 * k, static_cast<uint16_t>(std::clamp(p.qre[k], 0, 65535))); return true;
            case DID_line_position: {                                    // dark-weighted centroid over the 16 channels, 5 mm pitch
                if (p.qre.size() < 16) return false; double s = 0, sw = 0; int lo = 1 << 30; for (int v : p.qre) lo = std::min(lo, v);
                for (int k = 0; k < 16; ++k) { const double wgt = p.qre[k] - lo; s += wgt * (k - 7.5) * 5; sw += wgt; }
                put_u16(o, static_cast<uint16_t>(i16(sw > 0 ? s / sw * 10 : 0))); return true; }
            case DID_colour_rgbc: if (p.tcs.size() < 4) return false; for (int k = 0; k < 4; ++k) for (int c = 0; c < 4; ++c) put_u16(o + 8 * k + 2 * c, static_cast<uint16_t>(std::clamp(p.tcs[k][c], 0, 65535))); return true;
            case DID_slipring_rx_frames: put_u32(o, p.slipFrames); return true;
            case DID_slipring_crc_errors: put_u32(o, p.slipCrc); return true;
            case DID_camera_fps: o[0] = static_cast<uint8_t>(p.camFps); return true;
            case DID_camera_tilt: put_u16(o, static_cast<uint16_t>(i16(p.camTilt * 10))); return true;
            default: return false;
        }
        switch (id) {
            case DID_ccd_peak: put_u16(o, u16(p.ccdPeak)); return true;
            case DID_ccd_noise_mad: put_u16(o, u16(p.ccdMad * 10)); return true;
            case DID_ccd_dark_mean: put_u16(o, u16(p.ccdDark)); return true;
            case DID_laser_pulse: put_u16(o, u16(p.laserPulse * 10)); return true;
            case DID_laser_height: put_u16(o, u16(p.laserZ * 10)); return true;
            case DID_dropout_pct: put_u16(o, u16(p.dropout * 10)); return true;
            case DID_points_per_s: put_u16(o, u16(p.pps)); return true;
            case DID_drop_counts: put_u32(o, p.dropSat); put_u32(o + 4, p.dropMulti); put_u32(o + 8, p.dropPhantom); return true;
            case DID_head_angle: put_u16(o, u16(p.headAngle * 100)); return true;
            case DID_index_period: put_u32(o, static_cast<uint32_t>(p.on("index_dead") ? 0 : p.idxPeriodUs)); return true;
            default: return false;
        }
    }

    // ------------------------------------------------ actuator tests
    uint8_t io_adjust(uint16_t id, const uint8_t *q, uint16_t n) {
        using namespace pd; const auto bad = static_cast<uint8_t>(Nrc::RequestOutOfRange);
        switch (id) {
            case IO_spin_head: if (n != 2) return bad; ioSpin_ = std::min(3.2, get_u16(q) * 0.001); return 0;
            case IO_drive_wheel: { if (n != 3 || q[0] > 1) return bad; const int pct = static_cast<int16_t>(get_u16(q + 1)); if (pct < -100 || pct > 100) return bad;
                const double v = pct / 100.0 * Plant::kVmax; ioWheel_ = std::array<double, 2>{q[0] == 0 ? v : 0, q[0] == 1 ? v : 0}; return 0; }
            case IO_status_led: if (n != 4) return bad; out.led = get_u32(q); out.ledOn = true; return 0;
            case IO_camera_tilt: { if (n != 2) return bad; const double d = static_cast<int16_t>(get_u16(q)) * 0.1; if (std::fabs(d) > 25) return bad; out.camTilt = d; return 0; }
            case IO_power_switch: case IO_floor_leds: return 0;           // accepted; the sim has no separate rails / LED drive
            case IO_laser_on: if (n != 1 || q[0] > 100) return bad; laserTest_ = true; laserTestFrac_ = q[0] / 100.0; return 0;
            case IO_laser_height: { if (n != 2) return bad; const double z = get_u16(q) * 0.1; if (z < 59 || z > 81.5) return bad; out.laserZ = z; return 0; }
            default: return bad;
        }
    }
    void io_return(uint16_t id) {
        using namespace pd;
        if (id == IO_spin_head) ioSpin_ = -1;
        if (id == IO_drive_wheel) { ioWheel_.reset(); if (eng_) { auto *E = const_cast<Engine *>(eng_); E->cmdV = 0; E->cmdW = 0; } }
        if (id == IO_status_led) out.ledOn = false;
        if (id == IO_camera_tilt) out.camTilt.reset();
        if (id == IO_laser_on) laserTest_ = false;
        if (id == IO_laser_height) out.laserZ.reset();
    }

    // ------------------------------------------------ routines (one at a time)
    uint8_t rt_start(bool isMain, uint16_t id) {
        using namespace pd;
        if (rt_.state == 1) return static_cast<uint8_t>(Nrc::Busy);
        const bool ok = isMain ? (id == RT_spin_encoder_test || id == RT_wheel_encoder_test || id == RT_line_sensor_test || id == RT_colour_sensor_test ||
                                  id == RT_battery_test || id == RT_slipring_link_test || id == RT_full_check)
                               : (id == RT_ccd_dark_test || id == RT_laser_power_test);
        if (!ok) return static_cast<uint8_t>(Nrc::RequestOutOfRange);
        rt_ = {}; rt_.id = id; rt_.state = 1; rt_.t0 = simMs_;
        for (auto &a : rt_.acc) a = 0;
        if (id == RT_line_sensor_test || id == RT_colour_sensor_test) { rt_.res[0] = 1e9; rt_.res[1] = -1; }
        return 0;
    }
    void routines(Engine &E, double) {
        using namespace pd; auto &r = rt_; auto &p = pl; if (r.state != 1) return;
        const double el = simMs_ - r.t0;
        auto done = [&] { r.state = 2; wheelCmd.reset(); };
        switch (r.id) {
            case RT_wheel_encoder_test: {                                // phases: L fwd, R fwd, L rev, R rev, 1 s each at 50 % PWM
                const int ph = static_cast<int>(el / 1000);
                if (ph != r.phase) {
                    if (r.phase >= 0) r.res[r.phase] = (r.phase % 2 == 0 ? p.encLrep : p.encRrep) - r.start;
                    r.phase = ph; if (ph >= 4) { done(); break; }
                    const double v = (ph < 2 ? 0.5 : -0.5) * Plant::kVmax; wheelCmd = std::array<double, 2>{ph % 2 == 0 ? v : 0, ph % 2 == 1 ? v : 0};
                    r.start = ph % 2 == 0 ? p.encLrep : p.encRrep;
                }
                break; }
            case RT_spin_encoder_test:
                if (el >= 3000) { r.res[0] = E.mech.encPerHeadRev ? static_cast<double>(*E.mech.encPerHeadRev) : 0; r.res[1] = p.revS; done(); } break;
            case RT_line_sensor_test:
                for (int v : p.qre) { r.res[0] = std::min(r.res[0], static_cast<double>(v)); r.res[1] = std::max(r.res[1], static_cast<double>(v)); }
                if (el >= 2000) { int worst = 0, wr = 1 << 30; for (size_t k = 0; k < p.qre.size() && !qreHist_.empty(); ++k) { int lo = 1 << 30, hi = -1; for (auto &q : qreHist_) { lo = std::min(lo, q[k]); hi = std::max(hi, q[k]); } if (hi - lo < wr) { wr = hi - lo; worst = static_cast<int>(k); } }
                                  r.res[2] = worst; done(); } break;
            case RT_colour_sensor_test:
                for (auto &t : p.tcs) { r.res[0] = std::min(r.res[0], static_cast<double>(t[3])); r.res[1] = std::max(r.res[1], static_cast<double>(t[3])); }
                if (el >= 500) done(); break;
            case RT_battery_test:                                        // 1 s of spin + both wheels: sag vs rest
                if (r.phase < 0) { r.acc[0] = p.packV; r.phase = 0; ioSpin_ = 3.0; }
                r.acc[1] = std::max(r.acc[1], (r.acc[0] - p.packV) * 1000); r.acc[2] = std::fabs(p.cell1 - p.cell2) * 1000;
                if (el >= 1000) { ioSpin_ = -1; r.res[0] = r.acc[1]; r.res[1] = r.acc[2]; done(); } break;
            case RT_slipring_link_test:
                if (r.phase < 0) { r.phase = 0; r.acc[0] = p.slipFrames; r.acc[1] = p.slipCrc; }
                if (el >= 1000) { r.res[0] = p.slipFrames - r.acc[0]; r.res[1] = p.slipCrc - r.acc[1]; done(); } break;
            case RT_full_check: {                                        // count this robot's checks that are failing now
                int pass = 0, fail = 0; for (const auto &d : kDtcs) { const uint8_t s = dtc_status(d.code); if (s & dtcstatus::kTestFailed) ++fail; else if (!(s & dtcstatus::kNotCompletedThisCycle)) ++pass; }
                r.res[0] = pass; r.res[1] = fail; done(); break; }
            case RT_ccd_dark_test: if (el >= 1000) { r.res[0] = p.ccdDark; r.res[1] = p.ccdMad * 10; done(); } break;
            case RT_laser_power_test: if (el >= 1000) { r.res[0] = p.ccdPeak; r.res[1] = E.lastOn ? E.lastOn->det.width : 0; done(); } break;
        }
    }
    uint8_t rt_results(uint16_t id, uint8_t *o, uint16_t cap, uint16_t &len, uint8_t &state) {
        using namespace pd;
        if (rt_.id != id) { state = 0; len = 0; return 0; }
        state = rt_.state; len = 0; if (state != 2) return 0;
        auto P32 = [&](double v) { if (len + 4 <= cap) { put_u32(o + len, static_cast<uint32_t>(static_cast<int32_t>(std::lround(v)))); len += 4; } };
        auto P16 = [&](double v) { if (len + 2 <= cap) { put_u16(o + len, u16(v)); len += 2; } };
        auto P8 = [&](double v) { if (len + 1 <= cap) { o[len++] = static_cast<uint8_t>(std::clamp(std::lround(v), 0L, 255L)); } };
        switch (id) {
            case RT_wheel_encoder_test: for (int k = 0; k < 4; ++k) P32(rt_.res[k]); break;
            case RT_spin_encoder_test: P32(rt_.res[0]); P16(rt_.res[1] * 1000); break;
            case RT_line_sensor_test: P16(rt_.res[0]); P16(rt_.res[1]); P8(rt_.res[2]); break;
            case RT_colour_sensor_test: P16(rt_.res[0]); P16(rt_.res[1]); break;
            case RT_battery_test: P16(rt_.res[0]); P16(rt_.res[1]); break;
            case RT_slipring_link_test: P32(rt_.res[0]); P32(rt_.res[1]); break;
            case RT_full_check: P8(rt_.res[0]); P8(rt_.res[1]); break;
            case RT_ccd_dark_test: P16(rt_.res[0]); P16(rt_.res[1]); break;
            case RT_laser_power_test: P16(rt_.res[0]); P8(rt_.res[1]); break;
        }
        return 0;
    }

    // ------------------------------------------------ gateway + transport
    bool forward(uint8_t dst, const uint8_t *w, size_t n) {
        if (dst != pd::kNode_head) return false;
        if (pl.on("head_link_lost")) return true;                          // sent into the slip ring; nothing comes back (tester times out)
        if (pl.on("slipring_noise") && (++fwdCount_ % 4) == 0) return true; // a corrupted frame: the head drops it
        uint8_t ans[pd::kMaxWire + 4]; const size_t m = head_.handle(w, n, ans, sizeof ans, static_cast<uint32_t>(nowMs_));
        if (m) toSend_.emplace_back(ans, ans + m);
        return true;
    }
    uint32_t fwdCount_ = 0;
    void send(const uint8_t *w, size_t n) {
        if (sock_ == robosim_net::kNoSock || !hasPeer_) return;
        std::string s = "pbdp_rsp "; char h[3];
        for (size_t i = 0; i < n; ++i) { if (w[i] == 0 && i + 1 == n) break; std::snprintf(h, 3, "%02X", w[i]); s += h; }
        sendto(sock_, s.data(), static_cast<int>(s.size()), 0, reinterpret_cast<sockaddr *>(&peer_), sizeof peer_);
    }
    // "pbdp <hex>" payload -> bytes; trailing whitespace (e.g. a newline from nc) is ignored. false = not even-length hex
    uint32_t badHex_ = 0;
    static bool parse_hex(const std::string &s, size_t from, std::vector<uint8_t> &out) {
        size_t end = s.size();
        while (end > from && (s[end - 1] == '\n' || s[end - 1] == '\r' || s[end - 1] == ' ' || s[end - 1] == '\t')) --end;
        if (end < from || (end - from) % 2) return false;
        auto nib = [](char c) -> int { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; };
        out.clear(); out.reserve((end - from) / 2);
        for (size_t i = from; i < end; i += 2) {
            const int hi = nib(s[i]), lo = nib(s[i + 1]);
            if (hi < 0 || lo < 0) return false;
            out.push_back(static_cast<uint8_t>(hi << 4 | lo));
        }
        return true;
    }
    void poll(uint32_t now) {
        if (sock_ == robosim_net::kNoSock) return;
        char buf[8192];
        for (int k = 0; k < 32; ++k) {
            sockaddr_in from{}; robosim_net::socklen_t fl = sizeof from;
            const auto r = recvfrom(sock_, buf, static_cast<int>(sizeof buf - 1), 0, reinterpret_cast<sockaddr *>(&from), &fl);
            if (r <= 0) break;
            buf[r] = 0; peer_ = from; hasPeer_ = true; const std::string msg(buf, static_cast<size_t>(r));
            if (msg.rfind("pbdp ", 0) == 0) {
                std::vector<uint8_t> w;
                if (!parse_hex(msg, 5, w)) { ++badHex_; continue; }   // malformed datagram: drop it (never throw from here)
                while (!w.empty() && w.back() == 0) w.pop_back();
                ++rxFrames_; lastRx_ = nowMs_;
                uint8_t ans[pd::kMaxWire + 4]; const size_t m = main_.handle(w.data(), w.size(), ans, sizeof ans, now);
                if (m) send(ans, m);
            } else if (msg.rfind("fault ", 0) == 0) {
                char key[64]{}; int v = 0;
                if (std::sscanf(msg.c_str() + 6, "%63s %d", key, &v) == 2) for (int i = 0; i < kNumFaults; ++i) if (!std::strcmp(kFaults[i].key, key)) pl.fault[i] = v != 0;
            } else if (msg.rfind("reset ", 0) == 0) pendingReset_ = static_cast<uint8_t>(std::atoi(msg.c_str() + 6));
        }
        while (!toSend_.empty()) { send(toSend_.front().data(), toSend_.front().size()); toSend_.pop_front(); }
    }
};

} // namespace perabots::sim

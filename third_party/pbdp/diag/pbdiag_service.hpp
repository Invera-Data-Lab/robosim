#pragma once
// PBDP diagnostic service (common/diag/PROTOCOL.md) for one node. Board-independent: the board supplies values and
// actions through NodeApp; the service does sessions, security, DTC memory (debounce, status bits, freeze frames,
// extended data, persistence blob), event log, actuator-test timeouts, routines, the gateway and the framing.
// No heap, no exceptions. Same code in the firmware, the SIL simulator and the host test (common/diag/test_service.cpp).

#include <cstddef>
#include <cstdint>
#include <cstring>
#include "diag/pbdiag_codec.hpp"
#include "diag/pbdiag_dict.hpp"

namespace perabots::diag::fw {

// ------------------------------------------------------------------ what a board provides
struct NodeApp {
    // value of a DID in its dictionary encoding (little-endian, fixed size); false = not available on this board
    virtual bool read_did(uint16_t id, uint8_t *out, uint16_t size) = 0;
    virtual uint8_t write_did(uint16_t, const uint8_t *, uint16_t) { return static_cast<uint8_t>(Nrc::RequestOutOfRange); }   // 0 = ok
    virtual bool io_safe(uint16_t) { return true; }
    virtual uint8_t io_adjust(uint16_t, const uint8_t *, uint16_t) { return static_cast<uint8_t>(Nrc::RequestOutOfRange); }
    virtual void io_return(uint16_t) {}
    virtual uint8_t routine_start(uint16_t, const uint8_t *, uint16_t) { return static_cast<uint8_t>(Nrc::RequestOutOfRange); }
    virtual uint8_t routine_stop(uint16_t) { return static_cast<uint8_t>(Nrc::RequestOutOfRange); }
    // state: 0 not started, 1 running, 2 done (results valid), 3 aborted
    virtual uint8_t routine_results(uint16_t, uint8_t *, uint16_t, uint16_t &, uint8_t &) { return static_cast<uint8_t>(Nrc::RequestOutOfRange); }
    virtual void reset(uint8_t) {}
    virtual bool forward(uint8_t, const uint8_t *, size_t) { return false; }     // gateway: send a frame to a sub-node
    virtual void send_event(const uint8_t *, size_t) {}                         // unsolicited frames (periodic data)
    virtual void persist(const uint8_t *, size_t) {}                            // store the DTC memory blob
    virtual size_t restore(uint8_t *, size_t) { return 0; }
    virtual ~NodeApp() = default;
};

// ------------------------------------------------------------------ the service
class Service {
public:
    static constexpr size_t kMaxDtcs = sizeof(kDtcs) / sizeof(kDtcs[0]);
    static constexpr size_t kFreezeBytes = 48, kEvents = 32, kMaxIo = 4, kMaxPeriodic = 8;
    static constexpr uint8_t kResetPowerOn = 0, kResetPin = 1, kResetBrownout = 2, kResetWatchdog = 3, kResetSoftware = 4;

    Service(uint8_t nodeId, uint8_t nodeIndex, NodeApp &app, uint32_t secret) : id_(nodeId), idx_(nodeIndex), app_(app), secret_(secret) {
        for (size_t i = 0; i < kMaxDtcs; ++i) if (on_me(kDtcs[i].nodes)) map_[nd_++] = static_cast<uint8_t>(i);
    }

    // start of an operation cycle (boot): restore the DTC memory, age the status bits, log the reset
    void begin(uint32_t now, uint8_t resetReason) {
        load();
        for (size_t k = 0; k < nd_; ++k) {
            auto &s = st_[k];
            const bool failedLast = s.status & dtcstatus::kFailedThisCycle;
            if (!failedLast && (s.status & dtcstatus::kPending)) s.status &= static_cast<uint8_t>(~dtcstatus::kPending);
            if (!failedLast && s.cyclesSince < 255) ++s.cyclesSince;
            s.status = static_cast<uint8_t>((s.status & ~(dtcstatus::kFailedThisCycle | dtcstatus::kTestFailed)) | dtcstatus::kNotCompletedThisCycle);
            s.failCnt = s.healCnt = 0; s.cycleFailed = false;
        }
        resetReason_ = resetReason; ++mem_.resetCount; dirty_ = true;
        log_event(now, 1, resetReason);
        if (resetReason == kResetWatchdog) report(DTC_WATCHDOG_RESET, true, now, true);
        if (resetReason == kResetBrownout) report(DTC_BROWNOUT_RESET, true, now, true);
    }

    // a monitor's verdict for one check; `immediate` skips the debounce (one-shot events)
    void report(uint32_t code, bool failed, uint32_t now, bool immediate = false) {
        const int k = slot(code); if (k < 0) return;
        auto &s = st_[k]; const auto &d = kDtcs[map_[k]];
        s.status &= static_cast<uint8_t>(~(dtcstatus::kNotCompletedThisCycle | dtcstatus::kNotCompletedSinceClear));
        if (failed) {
            s.healCnt = 0; if (s.failCnt < 255) ++s.failCnt;
            if ((immediate || s.failCnt >= d.fail) && !(s.status & dtcstatus::kTestFailed)) {
                s.status |= dtcstatus::kTestFailed | dtcstatus::kFailedThisCycle | dtcstatus::kPending | dtcstatus::kFailedSinceClear;
                if (s.occ < 0xFFFF) ++s.occ;
                s.last_s = now / 1000; if (s.occ == 1) s.first_s = s.last_s;
                s.cyclesSince = 0;
                if (!s.freezeLen) capture_freeze(k);
                if (!s.cycleFailed) { s.cycleFailed = true; if (s.cyclesFailed < 255) ++s.cyclesFailed; }
                if (s.cyclesFailed >= d.confirm) {
                    s.status |= dtcstatus::kConfirmed;
                    if (d.severity == Severity::Error || d.severity == Severity::Critical) s.status |= dtcstatus::kWarningLamp;
                }
                dirty_ = true; log_event(now, 2, code);
            }
        } else {
            s.failCnt = 0; if (s.healCnt < 255) ++s.healCnt;
            if (s.healCnt >= d.heal && (s.status & dtcstatus::kTestFailed)) {
                s.status &= static_cast<uint8_t>(~(dtcstatus::kTestFailed | dtcstatus::kWarningLamp)); dirty_ = true;
            }
        }
    }

    // housekeeping: session timeout, actuator-test timeouts, periodic data, persistence, a pending reset
    void tick(uint32_t now) {
        if (session_ != session::kDefault && now - lastTester_ > kS3) enter_default();
        for (auto &a : io_) if (a.on && now - a.t0 >= a.maxMs) { app_.io_return(a.id); a.on = false; }
        if (periodicHz_ && now - lastPeriodic_ >= 1000u / periodicHz_) { lastPeriodic_ = now; emit_periodic(); }
        if (dirty_ && now - lastPersist_ > 2000) { save(); lastPersist_ = now; dirty_ = false; }
        if (resetAt_ && static_cast<int32_t>(now - resetAt_) >= 0) { save(); app_.reset(resetType_); resetAt_ = 0; }
    }

    // one received frame (wire bytes without the 0x00). Writes the answer (wire bytes + 0x00) into out; returns its length
    size_t handle(const uint8_t *wire, size_t n, uint8_t *out, size_t cap, uint32_t now) {
        Frame q{};
        if (decode_frame(wire, n, raw_, q) != DecodeError::Ok) { ++badFrames_; return 0; }
        if (q.flags & kFlagResponse) {                                  // an answer from a sub-node (gateway) is not for us
            return 0;
        }
        if (q.dst != id_ && q.dst != 0xFF) {                             // gateway: forward to the sub-node
            if (app_.forward(q.dst, wire, n)) return 0;
            return negative(q, static_cast<uint8_t>(Nrc::NoResponseFromSubnet), out, cap);
        }
        now_ = now; lastTester_ = now;
        len_ = 0; const uint8_t nrc = dispatch(q);
        if (nrc == 0xFF) return 0;                                     // suppressed (TesterPresent 0x80)
        if (nrc) return negative(q, nrc, out, cap);
        Frame r{}; r.flags = kFlagResponse; r.seq = q.seq; r.src = id_; r.dst = q.src; r.sid = static_cast<uint8_t>(q.sid | 0x40); r.len = static_cast<uint16_t>(len_); r.payload = rsp_;
        return encode_frame(r, out, cap);
    }

    // read-only views (tests, OLED)
    uint8_t session() const { return session_; }
    uint8_t dtc_status(uint32_t code) const { const int k = slot(code); return k < 0 ? 0 : st_[k].status; }
    uint32_t bad_frames() const { return badFrames_; }
    uint32_t calib_id() const { return mem_.calibId; }

private:
    struct DtcSt { uint8_t status = dtcstatus::kNotCompletedSinceClear | dtcstatus::kNotCompletedThisCycle; uint8_t failCnt = 0, healCnt = 0, cyclesFailed = 0, cyclesSince = 0;
                   bool cycleFailed = false; uint16_t occ = 0; uint32_t first_s = 0, last_s = 0; uint8_t freezeLen = 0; uint8_t freeze[kFreezeBytes]{}; };
    struct Event { uint32_t t; uint8_t kind; uint32_t data; };
    struct IoActive { bool on = false; uint16_t id = 0; uint32_t t0 = 0, maxMs = 0; };
    struct Mem { uint32_t magic = 0x50424450u, hash = kDictHash; uint16_t resetCount = 0; uint32_t calibId = 0; };   // "PBDP"

    uint8_t id_, idx_; NodeApp &app_; uint32_t secret_;
    uint8_t map_[kMaxDtcs]{}; size_t nd_ = 0; DtcSt st_[kMaxDtcs]{}; Mem mem_{};
    Event ev_[kEvents]{}; uint16_t evCount_ = 0;
    IoActive io_[kMaxIo]{};
    uint16_t periodic_[kMaxPeriodic]{}; uint8_t nPeriodic_ = 0, periodicHz_ = 0; uint32_t lastPeriodic_ = 0;
    uint8_t session_ = session::kDefault; bool unlocked_ = false; uint32_t seed_ = 0, seedCounter_ = 0x1234567u, lockUntil_ = 0; uint8_t badKeys_ = 0;
    uint32_t now_ = 0, lastTester_ = 0, lastPersist_ = 0, resetAt_ = 0; uint8_t resetType_ = 0, resetReason_ = 0;
    bool dirty_ = false; uint32_t badFrames_ = 0;
    uint8_t raw_[kMaxRaw]{}; uint8_t rsp_[kMaxPayload]{}; size_t len_ = 0; uint8_t evWire_[kMaxWire]{};

    bool on_me(uint8_t nodes) const { return nodes == 0xFF || ((nodes >> idx_) & 1u); }
    int slot(uint32_t code) const { for (size_t k = 0; k < nd_; ++k) if (kDtcs[map_[k]].code == code) return static_cast<int>(k); return -1; }
    bool put(const void *p, size_t n) { if (len_ + n > kMaxPayload) return false; std::memcpy(rsp_ + len_, p, n); len_ += n; return true; }
    bool put8(uint8_t v) { return put(&v, 1); }
    bool put16(uint16_t v) { uint8_t b[2]; put_u16(b, v); return put(b, 2); }
    bool put32(uint32_t v) { uint8_t b[4]; put_u32(b, v); return put(b, 4); }
    bool put_dtc3(uint32_t c) { uint8_t b[3]; put_dtc(b, c); return put(b, 3); }

    void log_event(uint32_t now, uint8_t kind, uint32_t data) { ev_[evCount_ % kEvents] = {now / 1000, kind, data}; ++evCount_; }
    void enter_default() {
        for (auto &a : io_) if (a.on) { app_.io_return(a.id); a.on = false; }
        session_ = session::kDefault; unlocked_ = false; periodicHz_ = 0; nPeriodic_ = 0;
    }
    // DID value: the service's own ones first, then the board
    bool did_value(uint16_t id, uint8_t *out, uint16_t size) {
        switch (id) {
            case DID_dict_hash: put_u32(out, kDictHash); return true;
            case DID_uptime: put_u32(out, now_ / 1000); return true;
            case DID_reset_reason: out[0] = resetReason_; return true;
            case DID_reset_count: put_u16(out, mem_.resetCount); return true;
            case DID_calib_id: put_u32(out, mem_.calibId); return true;
            default: return app_.read_did(id, out, size);
        }
    }
    void capture_freeze(int k) {
        auto &s = st_[k]; const auto &d = kDtcs[map_[k]]; size_t o = 0; uint8_t tmp[64];
        for (int i = 0; i < d.nFreeze; ++i) {
            const auto *di = find_did(d.freeze[i]); if (!di || di->size > sizeof tmp) continue;
            if (o + 2 + di->size > kFreezeBytes) break;
            std::memset(tmp, 0, sizeof tmp);
            if (!did_value(di->id, tmp, di->size)) continue;
            put_u16(s.freeze + o, di->id); std::memcpy(s.freeze + o + 2, tmp, di->size); o += 2 + di->size;
        }
        s.freezeLen = static_cast<uint8_t>(o);
    }
    void emit_periodic() {
        len_ = 0; uint8_t tmp[64];
        for (uint8_t i = 0; i < nPeriodic_; ++i) { const auto *di = find_did(periodic_[i]); if (!di || di->size > sizeof tmp) continue;
            std::memset(tmp, 0, sizeof tmp); if (!did_value(di->id, tmp, di->size)) continue; put16(di->id); put(tmp, di->size); }
        if (!len_) return;
        Frame e{}; e.flags = kFlagResponse | kFlagEvent; e.src = id_; e.dst = kNode_tester; e.sid = positive(Sid::PeriodicDid); e.len = static_cast<uint16_t>(len_); e.payload = rsp_;
        const size_t n = encode_frame(e, evWire_, sizeof evWire_); if (n) app_.send_event(evWire_, n);
    }
    size_t negative(const Frame &q, uint8_t nrc, uint8_t *out, size_t cap) {
        const uint8_t p[2] = {q.sid, nrc};
        Frame r{}; r.flags = kFlagResponse; r.seq = q.seq; r.src = id_; r.dst = q.src; r.sid = static_cast<uint8_t>(Sid::Negative); r.len = 2; r.payload = p;
        return encode_frame(r, out, cap);
    }

    // ---- persistence: Mem + all DTC states + CRC-32
    static constexpr size_t kBlob = sizeof(Mem) + sizeof(st_) + 4;
    uint8_t blob_[kBlob]{};                      // static, not on the (small) firmware stack
    void save() {
        uint8_t *b = blob_; std::memcpy(b, &mem_, sizeof mem_); std::memcpy(b + sizeof mem_, st_, sizeof st_);
        put_u32(b + kBlob - 4, crc32(b, kBlob - 4)); app_.persist(b, kBlob);
    }
    void load() {
        uint8_t *b = blob_; if (app_.restore(b, kBlob) != kBlob || crc32(b, kBlob - 4) != get_u32(b + kBlob - 4)) return;
        Mem m; std::memcpy(&m, b, sizeof m); if (m.magic != 0x50424450u || m.hash != kDictHash) return;   // another dictionary: start clean
        mem_ = m; std::memcpy(st_, b + sizeof mem_, sizeof st_);
    }

    // ---- services; returns 0 = positive (payload in rsp_), NRC, or 0xFF = no answer
    uint8_t dispatch(const Frame &q) {
        const uint8_t *p = q.payload; const size_t n = q.len;
        const auto bad = [](Nrc x) { return static_cast<uint8_t>(x); };
        const bool ext = session_ != session::kDefault;
        switch (static_cast<Sid>(q.sid)) {
        case Sid::TesterPresent:
            if (n != 1) return bad(Nrc::IncorrectLength);
            if (p[0] == 0x80) return 0xFF;
            put8(0); return 0;
        case Sid::SessionControl:
            if (n != 1) return bad(Nrc::IncorrectLength);
            if (p[0] == session::kDefault) enter_default();
            else if (p[0] == session::kExtended || p[0] == session::kProgramming) session_ = p[0];
            else return bad(Nrc::SubFunctionNotSupported);
            put8(session_); put16(kP2); put16(kP2Star); return 0;
        case Sid::EcuReset:
            if (n != 1) return bad(Nrc::IncorrectLength);
            if (p[0] != reset::kHard && p[0] != reset::kSoft) return bad(Nrc::SubFunctionNotSupported);
            resetType_ = p[0]; resetAt_ = now_ + 50; if (!resetAt_) resetAt_ = 1;
            put8(p[0]); return 0;
        case Sid::ReadDid: {
            if (n < 2 || n % 2 || n > 16) return bad(Nrc::IncorrectLength);
            size_t found = 0; uint8_t tmp[64];
            for (size_t i = 0; i < n; i += 2) {
                const uint16_t did = get_u16(p + i); const auto *di = find_did(did);
                if (!di || !on_me(di->nodes) || di->size > sizeof tmp) continue;
                std::memset(tmp, 0, sizeof tmp);
                if (!did_value(did, tmp, di->size)) continue;
                if (!put16(did) || !put(tmp, di->size)) return bad(Nrc::RequestOutOfRange);    // answer would not fit
                ++found;
            }
            return found ? 0 : bad(Nrc::RequestOutOfRange);
        }
        case Sid::WriteDid: {
            if (n < 3) return bad(Nrc::IncorrectLength);
            const uint16_t did = get_u16(p); const auto *di = find_did(did);
            if (!di || !di->writable || !on_me(di->nodes)) return bad(Nrc::RequestOutOfRange);
            if (n != 2u + di->size) return bad(Nrc::IncorrectLength);
            if (!ext) return bad(Nrc::ServiceNotSupportedInSession);
            if (!unlocked_) return bad(Nrc::SecurityAccessDenied);
            if (did == DID_calib_id) { mem_.calibId = get_u32(p + 2); dirty_ = true; }
            else if (const uint8_t r = app_.write_did(did, p + 2, di->size)) return r;
            put16(did); return 0;
        }
        case Sid::SecurityAccess:
            if (!ext) return bad(Nrc::ServiceNotSupportedInSession);
            if (n == 1 && p[0] == 0x01) {
                if (static_cast<int32_t>(lockUntil_ - now_) > 0) return bad(Nrc::ExceededAttempts);
                seedCounter_ = seedCounter_ * 1664525u + 1013904223u + now_;
                seed_ = unlocked_ ? 0 : (seedCounter_ | 1u);
                put8(0x01); put32(seed_); return 0;
            }
            if (n == 5 && p[0] == 0x02) {
                if (!seed_) return bad(Nrc::RequestSequenceError);
                if (get_u32(p + 1) != key_for(seed_)) { seed_ = 0; if (++badKeys_ >= 3) { badKeys_ = 0; lockUntil_ = now_ + 10000; } return bad(Nrc::InvalidKey); }
                unlocked_ = true; seed_ = 0; badKeys_ = 0; put8(0x02); return 0;
            }
            return bad(Nrc::SubFunctionNotSupported);
        case Sid::ClearDtc: {
            if (n != 3) return bad(Nrc::IncorrectLength);
            const uint32_t c = get_dtc(p);
            if (c != 0xFFFFFF && slot(c) < 0) return bad(Nrc::RequestOutOfRange);
            for (size_t k = 0; k < nd_; ++k) if (c == 0xFFFFFF || kDtcs[map_[k]].code == c) st_[k] = DtcSt{};
            dirty_ = true; log_event(now_, 3, c); return 0;
        }
        case Sid::ReadDtc: {
            if (n < 1) return bad(Nrc::IncorrectLength);
            const uint8_t sub = p[0]; put8(sub);
            if (sub == readdtc::kCountByMask || sub == readdtc::kByMask) {
                if (n != 2) return bad(Nrc::IncorrectLength);
                put8(0xFF); uint16_t cnt = 0;
                for (size_t k = 0; k < nd_; ++k) if (st_[k].status & p[1]) { ++cnt; if (sub == readdtc::kByMask) { put_dtc3(kDtcs[map_[k]].code); put8(st_[k].status); } }
                if (sub == readdtc::kCountByMask) put16(cnt);
                return 0;
            }
            if (sub == readdtc::kSnapshot || sub == readdtc::kExtData) {
                if (n != 4 && n != 5) return bad(Nrc::IncorrectLength);       // optional UDS record number
                const int k = slot(get_dtc(p + 1)); if (k < 0) return bad(Nrc::RequestOutOfRange);
                const auto &s = st_[k]; put_dtc3(kDtcs[map_[k]].code); put8(s.status);
                if (sub == readdtc::kSnapshot) { put8(1); put(s.freeze, s.freezeLen); }
                else { put16(s.occ); put32(s.first_s); put32(s.last_s); put8(s.cyclesSince); }
                return 0;
            }
            return bad(Nrc::SubFunctionNotSupported);
        }
        case Sid::PeriodicDid:
            if (n < 1) return bad(Nrc::IncorrectLength);
            if (p[0] == periodic::kStop) { periodicHz_ = 0; nPeriodic_ = 0; put8(p[0]); return 0; }
            if (p[0] < 1 || p[0] > 100 || n < 3 || (n - 1) % 2 || (n - 1) / 2 > kMaxPeriodic) return bad(Nrc::RequestOutOfRange);
            nPeriodic_ = 0;
            for (size_t i = 1; i < n; i += 2) { const uint16_t did = get_u16(p + i); const auto *di = find_did(did); if (di && on_me(di->nodes)) periodic_[nPeriodic_++] = did; }
            if (!nPeriodic_) return bad(Nrc::RequestOutOfRange);
            periodicHz_ = p[0]; put8(p[0]); return 0;
        case Sid::IoControl: {
            if (n < 3) return bad(Nrc::IncorrectLength);
            const uint16_t io = get_u16(p); const auto *ii = find_io(io);
            if (!ii || !on_me(ii->nodes)) return bad(Nrc::RequestOutOfRange);
            if (!ext) return bad(Nrc::ServiceNotSupportedInSession);
            if (p[2] == ioctl::kReturnToEcu) {
                app_.io_return(io); for (auto &a : io_) if (a.on && a.id == io) a.on = false;
            } else if (p[2] == ioctl::kAdjust) {
                if (!app_.io_safe(io)) return bad(Nrc::ConditionsNotCorrect);
                IoActive *slotp = nullptr; for (auto &a : io_) if (a.on && a.id == io) slotp = &a;
                if (!slotp) for (auto &a : io_) if (!a.on) { slotp = &a; break; }
                if (!slotp) return bad(Nrc::Busy);
                if (const uint8_t r = app_.io_adjust(io, p + 3, static_cast<uint16_t>(n - 3))) return r;
                *slotp = {true, io, now_, ii->maxMs};
            } else return bad(Nrc::SubFunctionNotSupported);
            put16(io); put8(p[2]); return 0;
        }
        case Sid::RoutineControl: {
            if (n < 3) return bad(Nrc::IncorrectLength);
            const uint8_t sub = p[0]; const uint16_t rid = get_u16(p + 1); const auto *ri = find_routine(rid);
            if (!ri || !on_me(ri->nodes)) return bad(Nrc::RequestOutOfRange);
            if (!ext) return bad(Nrc::ServiceNotSupportedInSession);
            uint8_t r = 0, state = 0; uint16_t rl = 0; uint8_t res[64];
            if (sub == routine::kStart) r = app_.routine_start(rid, p + 3, static_cast<uint16_t>(n - 3));
            else if (sub == routine::kStop) r = app_.routine_stop(rid);
            else if (sub == routine::kResults) r = app_.routine_results(rid, res, sizeof res, rl, state);
            else return bad(Nrc::SubFunctionNotSupported);
            if (r) return r;
            put8(sub); put16(rid); put8(sub == routine::kStart ? 1 : sub == routine::kStop ? 3 : state); if (rl) put(res, rl);
            return 0;
        }
        case Sid::EventLog: {
            if (n != 3) return bad(Nrc::IncorrectLength);
            const uint16_t from = get_u16(p); uint8_t cnt = p[2]; put16(evCount_);
            const uint16_t oldest = evCount_ > kEvents ? static_cast<uint16_t>(evCount_ - kEvents) : 0;
            for (uint16_t i = from < oldest ? oldest : from; i < evCount_ && cnt; ++i, --cnt) { const auto &e = ev_[i % kEvents]; put32(e.t); put8(e.kind); put32(e.data); }
            return 0;
        }
        case Sid::RequestDownload: case Sid::TransferData: case Sid::TransferExit:
            return bad(Nrc::ServiceNotSupported);                       // firmware over PBDP: later (OTA has its own path today)
        default:
            return bad(Nrc::ServiceNotSupported);
        }
    }
public:
    uint32_t key_for(uint32_t seed) const { uint8_t b[8]; put_u32(b, seed); put_u32(b + 4, secret_); return crc32(b, 8); }   // tester computes the same
};

} // namespace perabots::diag::fw

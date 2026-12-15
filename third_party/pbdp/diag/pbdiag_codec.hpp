#pragma once
// PeraBots Diagnostic Protocol (PBDP) - framing + service codes. Hand-written, header-only, freestanding:
// no heap, no exceptions, C++20+. Used by the STM32 firmware (main + head board) and the host tools (studio, RoboSim).
// The data dictionary (IDs, DTCs, routines) is generated into pbdiag_dict.hpp from pbdiag.yaml.  Spec: PROTOCOL.md
//
// Wire format: COBS( ver | flags | seq | src | dst | sid | len_lo | len_hi | payload[len] | crc_lo | crc_hi ) 0x00
// crc = CRC-16/CCITT-FALSE over ver .. payload. Positive response sid = request sid | 0x40;
// negative response sid = 0x7F with payload [request sid, NRC].

#include <cstddef>
#include <cstdint>

namespace perabots::diag {

inline constexpr uint8_t kVersion = 1;
inline constexpr size_t kHeader = 8, kCrc = 2, kMaxPayload = 1024;
inline constexpr size_t kMaxRaw = kHeader + kMaxPayload + kCrc;
inline constexpr size_t kMaxWire = kMaxRaw + kMaxRaw / 254 + 2;   // COBS overhead + delimiter

// flags
inline constexpr uint8_t kFlagResponse = 0x01, kFlagEvent = 0x02;   // event = unsolicited (periodic data, DTC event)

// services (UDS ISO 14229 numbers where the meaning is the same)
enum class Sid : uint8_t {
    SessionControl = 0x10, EcuReset = 0x11, ClearDtc = 0x14, ReadDtc = 0x19, ReadDid = 0x22, SecurityAccess = 0x27,
    PeriodicDid = 0x2A, WriteDid = 0x2E, IoControl = 0x2F, RoutineControl = 0x31,
    RequestDownload = 0x34, TransferData = 0x36, TransferExit = 0x37, TesterPresent = 0x3E,
    EventLog = 0xBA,                  // PBDP: read the reset / fault event log (UDS supplier range 0xBA..0xBE; answer 0xFA)
    Negative = 0x7F,
};
inline constexpr uint8_t positive(Sid s) { return static_cast<uint8_t>(s) | 0x40; }

// sub-functions
namespace session { inline constexpr uint8_t kDefault = 0x01, kProgramming = 0x02, kExtended = 0x03; }
namespace reset   { inline constexpr uint8_t kHard = 0x01, kSoft = 0x03; }
namespace readdtc { inline constexpr uint8_t kCountByMask = 0x01, kByMask = 0x02, kSnapshot = 0x04, kExtData = 0x06; }
namespace routine { inline constexpr uint8_t kStart = 0x01, kStop = 0x02, kResults = 0x03; }
namespace ioctl   { inline constexpr uint8_t kReturnToEcu = 0x00, kAdjust = 0x03; }
namespace periodic { inline constexpr uint8_t kStop = 0x04; }       // else: rate in Hz (1..100)

// negative response codes (UDS)
enum class Nrc : uint8_t {
    GeneralReject = 0x10, ServiceNotSupported = 0x11, SubFunctionNotSupported = 0x12, IncorrectLength = 0x13,
    Busy = 0x21, ConditionsNotCorrect = 0x22, RequestSequenceError = 0x24, NoResponseFromSubnet = 0x25,
    RequestOutOfRange = 0x31, SecurityAccessDenied = 0x33, InvalidKey = 0x35, ExceededAttempts = 0x36,
    UploadDownloadNotAccepted = 0x70, TransferSuspended = 0x71, ProgrammingFailure = 0x72, WrongBlockSequence = 0x73,
    ResponsePending = 0x78, ServiceNotSupportedInSession = 0x7F,
};

// DTC status byte (UDS bit meanings)
namespace dtcstatus {
inline constexpr uint8_t kTestFailed = 0x01, kFailedThisCycle = 0x02, kPending = 0x04, kConfirmed = 0x08,
                         kNotCompletedSinceClear = 0x10, kFailedSinceClear = 0x20, kNotCompletedThisCycle = 0x40, kWarningLamp = 0x80;
}

// timing (ms): P2 = normal response time, P2* = after ResponsePending; S3 = session timeout without TesterPresent
inline constexpr uint16_t kP2 = 50, kP2Star = 2000, kS3 = 5000, kGatewayHop = 20;

// ------------------------------------------------------------------ CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): "123456789" -> 0x29B1
constexpr uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < n; ++i) {
        crc ^= static_cast<uint16_t>(d[i]) << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}
// CRC-32 (IEEE, = zlib.crc32): dictionary hash + firmware images. Chain blocks with crc32(b2, n2, crc32(b1, n1)).
constexpr uint32_t crc32(const uint8_t *d, size_t n, uint32_t prev = 0) {
    uint32_t crc = ~prev;
    for (size_t i = 0; i < n; ++i) { crc ^= d[i]; for (int b = 0; b < 8; ++b) crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1; }
    return ~crc;
}

// ------------------------------------------------------------------ COBS (no zero bytes on the wire; 0x00 ends a frame)
// returns the encoded length (without the delimiter), 0 if out is too small
constexpr size_t cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
    if (cap < n + n / 254 + 1) return 0;
    size_t o = 1, code_at = 0; uint8_t code = 1;
    for (size_t i = 0; i < n; ++i) {
        if (in[i] == 0) { out[code_at] = code; code_at = o++; code = 1; continue; }
        out[o++] = in[i];
        if (++code == 0xFF) { out[code_at] = code; code_at = o++; code = 1; }
    }
    out[code_at] = code;
    return o;
}
// returns the decoded length, 0 on a malformed input (a zero byte inside, or a code running past the end)
constexpr size_t cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
    size_t i = 0, o = 0;
    while (i < n) {
        const uint8_t code = in[i++];
        if (code == 0 || i + code - 1 > n) return 0;
        for (uint8_t k = 1; k < code; ++k) { if (o >= cap || in[i] == 0) return 0; out[o++] = in[i++]; }
        if (code != 0xFF && i < n) { if (o >= cap) return 0; out[o++] = 0; }
    }
    return o;
}

// ------------------------------------------------------------------ frames
struct Frame {
    uint8_t ver = kVersion, flags = 0, seq = 0, src = 0, dst = 0, sid = 0;
    uint16_t len = 0;
    const uint8_t *payload = nullptr;     // decode: points into the caller's raw buffer
};

enum class DecodeError : uint8_t { Ok, Cobs, Short, Version, Length, Crc };

// streaming COBS writer: no temporary buffer (the STM32 stack is small)
struct CobsWriter {
    uint8_t *out; size_t cap, o = 1, codeAt = 0; uint8_t code = 1; bool ok = true;
    constexpr CobsWriter(uint8_t *buf, size_t capacity) : out(buf), cap(capacity) { ok = capacity >= 1; }
    constexpr void put(uint8_t b) {
        if (!ok) return;
        if (b != 0) { if (o >= cap) { ok = false; return; } out[o++] = b; if (++code != 0xFF) return; }
        out[codeAt] = code; codeAt = o++; code = 1; if (o > cap) ok = false;     // zero byte, or a full 254-byte block
    }
    constexpr size_t finish() { if (!ok || codeAt >= cap) return 0; out[codeAt] = code; return o; }
};

// frame -> wire bytes (COBS + trailing 0x00); returns the byte count, 0 if it does not fit
constexpr size_t encode_frame(const Frame &f, uint8_t *wire, size_t cap) {
    if (f.len > kMaxPayload || cap < 2) return 0;
    const uint8_t h[kHeader] = {f.ver, f.flags, f.seq, f.src, f.dst, f.sid, static_cast<uint8_t>(f.len & 0xFF), static_cast<uint8_t>(f.len >> 8)};
    uint16_t c = crc16(h, kHeader); if (f.len) c = crc16(f.payload, f.len, c);
    CobsWriter w(wire, cap - 1);
    for (uint8_t b : h) w.put(b);
    for (size_t i = 0; i < f.len; ++i) w.put(f.payload[i]);
    w.put(static_cast<uint8_t>(c & 0xFF)); w.put(static_cast<uint8_t>(c >> 8));
    const size_t n = w.finish(); if (!n) return 0;
    wire[n] = 0x00;
    return n + 1;
}

// wire bytes of ONE frame (without the 0x00 delimiter) -> frame; `raw` must hold kMaxRaw bytes and outlive f.payload
constexpr DecodeError decode_frame(const uint8_t *wire, size_t n, uint8_t *raw, Frame &f) {
    const size_t m = cobs_decode(wire, n, raw, kMaxRaw);
    if (!m) return DecodeError::Cobs;
    if (m < kHeader + kCrc) return DecodeError::Short;
    f.ver = raw[0]; f.flags = raw[1]; f.seq = raw[2]; f.src = raw[3]; f.dst = raw[4]; f.sid = raw[5];
    f.len = static_cast<uint16_t>(raw[6] | (raw[7] << 8));
    if (f.ver != kVersion) return DecodeError::Version;
    if (f.len > kMaxPayload || kHeader + f.len + kCrc != m) return DecodeError::Length;
    const uint16_t c = static_cast<uint16_t>(raw[kHeader + f.len] | (raw[kHeader + f.len + 1] << 8));
    if (crc16(raw, kHeader + f.len) != c) return DecodeError::Crc;
    f.payload = raw + kHeader;
    return DecodeError::Ok;
}

// stream splitter: feed received bytes one by one; returns true when a whole frame (up to the 0x00) is in buf()
class Deframer {
public:
    bool push(uint8_t b) {
        if (b == 0) { done_ = n_; n_ = 0; overflow_ = false; return done_ > 0; }
        if (n_ < sizeof buf_) buf_[n_++] = b; else overflow_ = true;
        return false;
    }
    const uint8_t *buf() const { return buf_; }
    size_t size() const { return done_; }
    bool overflowed() const { return overflow_; }
private:
    uint8_t buf_[kMaxWire]{}; size_t n_ = 0, done_ = 0; bool overflow_ = false;
};

// little-endian helpers for payloads
constexpr void put_u16(uint8_t *p, uint16_t v) { p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8); }
constexpr void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i)); }
constexpr uint16_t get_u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
constexpr uint32_t get_u32(const uint8_t *p) { return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24); }
// DTC codes are 3 bytes big-endian on the wire (as UDS)
constexpr void put_dtc(uint8_t *p, uint32_t code) { p[0] = static_cast<uint8_t>(code >> 16); p[1] = static_cast<uint8_t>(code >> 8); p[2] = static_cast<uint8_t>(code); }
constexpr uint32_t get_dtc(const uint8_t *p) { return (static_cast<uint32_t>(p[0]) << 16) | (static_cast<uint32_t>(p[1]) << 8) | p[2]; }

} // namespace perabots::diag

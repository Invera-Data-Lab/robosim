#!/usr/bin/env python3
"""PBDP tester (reference client for the studio / scripts): framing, services, dictionary decoding, transports.
    python pbdp.py --sim 47012 identify | dtc | read battery_voltage encoder_l | clear | log
Transports: the SIL simulator's control socket (UDP, "pbdp <hex>"), or any byte stream (USB-CDC / UART) later.
Spec: PROTOCOL.md. Dictionary: pbdiag_dict.json (make gen)."""
import json, socket, struct, sys, time, zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
DICT = json.loads((HERE / 'pbdiag_dict.json').read_text())
DIDS = {d['id']: d for d in DICT['dids']}; DID_BY_NAME = {d['name']: d for d in DICT['dids']}
DTCS = {d['code']: d for d in DICT['dtcs']}
NRC = {0x10: 'generalReject', 0x11: 'serviceNotSupported', 0x12: 'subFunctionNotSupported', 0x13: 'incorrectLength', 0x21: 'busy',
       0x22: 'conditionsNotCorrect', 0x24: 'requestSequenceError', 0x25: 'noResponseFromSubnet', 0x31: 'requestOutOfRange',
       0x33: 'securityAccessDenied', 0x35: 'invalidKey', 0x36: 'exceededAttempts', 0x78: 'responsePending', 0x7F: 'serviceNotSupportedInSession'}
STATUS_BITS = ['testFailed', 'failedThisCycle', 'pending', 'confirmed', 'notCompletedSinceClear', 'failedSinceClear', 'notCompletedThisCycle', 'warningLamp']
MAIN, HEAD, TESTER = 0x01, 0x02, 0xF0


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8): crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for b in data:
        if b == 0: out += bytes([len(block) + 1]) + block; block = bytearray(); continue
        block.append(b)
        if len(block) == 254: out += bytes([255]) + block; block = bytearray()
    return bytes(out + bytes([len(block) + 1]) + block)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]; i += 1
        if code == 0 or i + code - 1 > len(data): raise ValueError('bad COBS')
        out += data[i:i + code - 1]; i += code - 1
        if code != 255 and i < len(data): out.append(0)
    return bytes(out)


def encode(seq, src, dst, sid, payload=b'', flags=0):
    raw = struct.pack('<BBBBBBH', 1, flags, seq, src, dst, sid, len(payload)) + payload
    return cobs_encode(raw + struct.pack('<H', crc16(raw))) + b'\x00'


def decode(wire):
    raw = cobs_decode(wire.rstrip(b'\x00'))
    ver, flags, seq, src, dst, sid, n = struct.unpack_from('<BBBBBBH', raw)
    if ver != 1 or len(raw) != 8 + n + 2 or crc16(raw[:8 + n]) != struct.unpack_from('<H', raw, 8 + n)[0]: raise ValueError('bad frame')
    return dict(flags=flags, seq=seq, src=src, dst=dst, sid=sid, payload=raw[8:8 + n])


class NegativeResponse(Exception):
    def __init__(self, sid, nrc): super().__init__(f'0x{sid:02X} -> NRC 0x{nrc:02X} {NRC.get(nrc, "")}'); self.nrc = nrc


def did_size(t):
    return {'u8': 1, 'u16': 2, 'u32': 4, 'i16': 2, 'i32': 4, 'f32': 4}.get(t) or int(''.join(c for c in t if c.isdigit()))


def did_value(d, raw):
    t = d['type']
    if t.startswith('str'): return raw.split(b'\x00')[0].decode(errors='replace')
    if t.startswith('bytes'): return raw.hex()
    v = struct.unpack('<' + {'u8': 'B', 'u16': 'H', 'u32': 'I', 'i16': 'h', 'i32': 'i', 'f32': 'f'}[t], raw)[0]
    if 'enum' in d: return d['enum'].get(v, d['enum'].get(str(v), v))
    v = v * d.get('scale', 1) + d.get('offset', 0)
    return round(v, 6)


class SimTransport:
    """the SIL simulator's control socket: 'pbdp <hex>' in, 'pbdp_rsp <hex>' out"""
    def __init__(self, port, host='127.0.0.1'):
        self.addr = (host, port); self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.settimeout(0.05)
        self.s.sendto(b'hello', self.addr)
    def exchange(self, wire, timeout):
        self.s.sendto(b'pbdp ' + wire.hex().upper().encode(), self.addr)
        t0 = time.time()
        while time.time() - t0 < timeout:
            try: data, _ = self.s.recvfrom(8192)
            except socket.timeout: continue
            if data.startswith(b'pbdp_rsp '): return bytes.fromhex(data[9:].decode())
        return None


class Client:
    def __init__(self, transport, dst=MAIN, timeout=2.0):
        self.t = transport; self.dst = dst; self.seq = 0; self.timeout = timeout
    def request(self, sid, payload=b'', dst=None):
        self.seq = (self.seq + 1) & 0xFF
        ans = self.t.exchange(encode(self.seq, TESTER, dst or self.dst, sid, bytes(payload)), self.timeout)
        if ans is None: raise TimeoutError(f'no answer to 0x{sid:02X}')
        if not ans: return None                                         # node chose not to answer
        f = decode(ans)
        if f['sid'] == 0x7F: raise NegativeResponse(f['payload'][0], f['payload'][1])
        if f['sid'] != sid | 0x40 or f['seq'] != self.seq: raise ValueError('unexpected answer')
        return f['payload']
    # ---- services
    def session(self, s): return self.request(0x10, [s])
    def read(self, *names):
        ids = [DID_BY_NAME[n]['id'] if isinstance(n, str) else n for n in names]; out = {}
        for k in range(0, len(ids), 8):                                  # max 8 DIDs per request (PROTOCOL.md 4)
            p = self.request(0x22, b''.join(struct.pack('<H', i) for i in ids[k:k + 8])); o = 0
            while o < len(p):
                did = struct.unpack_from('<H', p, o)[0]; d = DIDS[did]; n = did_size(d['type'])
                out[d['name']] = did_value(d, p[o + 2:o + 2 + n]); o += 2 + n
        return out
    def identify(self): return self.read('part_number', 'fw_version', 'fw_hash', 'serial', 'hw_rev', 'calib_id', 'dict_hash', 'uptime', 'reset_reason', 'reset_count')
    def unlock(self, secret):
        seed = struct.unpack_from('<I', self.request(0x27, [1]), 1)[0]
        if seed: self.request(0x27, b'\x02' + struct.pack('<I', zlib.crc32(struct.pack('<II', seed, secret))))
    def dtcs(self, mask=0xFF):
        p = self.request(0x19, [2, mask])
        return [(int.from_bytes(p[i:i + 3], 'big'), p[i + 3]) for i in range(2, len(p), 4)]
    def snapshot(self, code):
        p = self.request(0x19, [4] + list(code.to_bytes(3, 'big')) + [1]); out, o = {}, 6
        while o + 2 <= len(p):
            did = struct.unpack_from('<H', p, o)[0]; d = DIDS[did]; n = did_size(d['type']); out[d['name']] = did_value(d, p[o + 2:o + 2 + n]); o += 2 + n
        return out
    def extended(self, code):
        p = self.request(0x19, [6] + list(code.to_bytes(3, 'big')))
        occ, first, last, since = struct.unpack_from('<HIIB', p, 5); return dict(occurrences=occ, first_s=first, last_s=last, cycles_since=since)
    def clear(self, code=0xFFFFFF): return self.request(0x14, list(code.to_bytes(3, 'big')))
    def io(self, ioid, params=b''): return self.request(0x2F, struct.pack('<HB', ioid, 3) + bytes(params))
    def io_return(self, ioid): return self.request(0x2F, struct.pack('<HB', ioid, 0))
    def routine(self, rid, sub=1, inputs=b''): return self.request(0x31, struct.pack('<BH', sub, rid) + bytes(inputs))
    def present(self): return self.request(0x3E, [0])
    def events(self, start=0, count=32):
        p = self.request(0xBA, struct.pack('<HB', start, count)); total = struct.unpack_from('<H', p)[0]
        return total, [struct.unpack_from('<IBI', p, o) for o in range(2, len(p), 9)]


def status_text(s): return ','.join(n for i, n in enumerate(STATUS_BITS) if s >> i & 1)


def main(argv):
    port = int(argv[argv.index('--sim') + 1]) if '--sim' in argv else 47012
    args = [a for a in argv[1:] if a not in ('--sim', str(port))]
    c = Client(SimTransport(port)); cmd = args[0] if args else 'identify'
    if cmd == 'identify': print(json.dumps(c.identify(), indent=1))
    elif cmd == 'read': print(json.dumps(c.read(*args[1:]), indent=1))
    elif cmd == 'dtc':
        for code, st in c.dtcs(): print(f'{code:06X} {DTCS[code]["name"]:24s} {status_text(st)}')
    elif cmd == 'clear': c.session(3); c.clear(); print('cleared')
    elif cmd == 'log': total, ev = c.events(); [print(f'{t:6d}s kind {k} data 0x{d:X}') for t, k, d in ev]; print('total', total)


if __name__ == '__main__':
    main(sys.argv)

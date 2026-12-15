#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyyaml"]
# ///
"""PBDP dictionary generator: pbdiag.yaml -> pbdiag_dict.hpp (firmware + host C++) + pbdiag_dict.json (studio, RoboSim).
Validates the dictionary first: unique IDs, every reference resolves (freeze DIDs, trees, routines / IO used in trees),
and every 3D part name exists in the robot package (robosim/robots/<name>/robot.json).
    uv run --with pyyaml python gen_pbdiag.py [--check]      (--check: validate only, write nothing)"""
import json, re, sys, zlib
from pathlib import Path
import yaml

HERE = Path(__file__).resolve().parent
ROBOT_JSON = next((p for p in (HERE.parent.parent / 'robosim' / 'robots' / 'design5l' / 'robot.json',      # perabots/common/diag
                               HERE.parents[2] / 'robots' / 'design5l' / 'robot.json') if p.exists()),       # robosim/third_party/pbdp/diag
                  HERE.parent.parent / 'robosim' / 'robots' / 'design5l' / 'robot.json')
TYPES = {'u8': ('U8', 1), 'u16': ('U16', 2), 'u32': ('U32', 4), 'i16': ('I16', 2), 'i32': ('I32', 4), 'f32': ('F32', 4)}
SEV = {'info': 'Info', 'warning': 'Warning', 'error': 'Error', 'critical': 'Critical'}


def tsize(t):
    if t in TYPES: return TYPES[t]
    m = re.fullmatch(r'(str|bytes)(\d+)', t)
    if not m: raise SystemExit(f'unknown type {t}')
    return ('Str' if m[1] == 'str' else 'Bytes'), int(m[2])


def validate(D, raw_text):
    errs = []
    nodes = {n['key']: n['id'] for n in D['nodes']}
    def node_ok(where, k):
        if k != 'all' and k not in nodes: errs.append(f'{where}: unknown node {k}')
    def uniq(items, key, what):
        seen = set()
        for it in items:
            if it[key] in seen: errs.append(f'duplicate {what} {it[key]:#x}' if isinstance(it[key], int) else f'duplicate {what} {it[key]}')
            seen.add(it[key])
    uniq(D['dids'], 'id', 'DID'); uniq(D['dtcs'], 'code', 'DTC'); uniq(D['io'], 'id', 'IO'); uniq(D['routines'], 'id', 'routine')
    uniq(D['dtcs'], 'name', 'DTC name'); uniq(D['dids'], 'name', 'DID name')
    dids = {d['id'] for d in D['dids']}; ios = {i['id'] for i in D['io']}; rts = {r['id'] for r in D['routines']}; trees = set(D['trees'])
    for d in D['dids']: node_ok(f"DID {d['id']:#06x}", d['node']); tsize(d['type'])
    for d in D['dtcs']:
        node_ok(f"DTC {d['name']}", d['node'])
        if d['severity'] not in SEV: errs.append(f"DTC {d['name']}: severity {d['severity']}")
        if not 0 < d['code'] <= 0xFFFFFF: errs.append(f"DTC {d['name']}: code must be 3 bytes")
        for f in d.get('freeze', []):
            if f not in dids: errs.append(f"DTC {d['name']}: freeze DID {f:#06x} unknown")
        if len(d.get('freeze', [])) > 6: errs.append(f"DTC {d['name']}: max 6 freeze DIDs")
        if d.get('tree') and d['tree'] not in trees: errs.append(f"DTC {d['name']}: tree {d['tree']} unknown")
    for i in D['io']: node_ok(f"IO {i['id']:#06x}", i['node'])
    for r in D['routines']: node_ok(f"routine {r['id']:#06x}", r['node'])
    for tid, t in D['trees'].items():
        ids = {s['id'] for s in t['steps']}
        for s in t['steps']:
            if 'routine' in s and s['routine'] not in rts: errs.append(f'{tid}/{s["id"]}: routine {s["routine"]:#06x} unknown')
            if 'io' in s and s['io'] not in ios: errs.append(f'{tid}/{s["id"]}: IO {s["io"]:#06x} unknown')
            if 'read' in s and s['read'] not in dids: errs.append(f'{tid}/{s["id"]}: DID {s["read"]:#06x} unknown')
            need = ('yes', 'no') if 'ask' in s else ('pass', 'fail') if 'routine' in s else ()
            for k in need:
                if k not in s: errs.append(f'{tid}/{s["id"]}: no "{k}" branch (a button that leads nowhere)')
            for k in ('yes', 'no', 'pass', 'fail', 'ok', 'low', 'high'):
                v = s.get(k)
                if v is None: continue
                if v.startswith('go: ') and v[4:] not in trees: errs.append(f'{tid}/{s["id"]}: {k} -> unknown tree {v[4:]}')
                elif not (v.startswith(('repair:', 'info:', 'go: ')) or v in ids): errs.append(f'{tid}/{s["id"]}: {k} -> unknown step {v}')
    # 3D part names + groups must exist in the robot package
    if ROBOT_JSON.exists():
        R = json.loads(ROBOT_JSON.read_text())
        names = {p['name'] for p in R['parts']}; groups = {p.get('group') for p in R['parts']}
        def chk(where, obj):
            for p in obj.get('parts', []):
                if p not in names: errs.append(f'{where}: part "{p}" not in {ROBOT_JSON.name}')
            if obj.get('group') and obj['group'] not in groups: errs.append(f'{where}: group "{obj["group"]}" not in {ROBOT_JSON.name}')
        for n in D['nodes']: chk(f"node {n['key']}", n)
        for d in D['dids']: chk(f"DID {d['name']}", d)
        for d in D['dtcs']: chk(f"DTC {d['name']}", d)
        for i in D['io']: chk(f"IO {i['name']}", i)
        for tid, t in D['trees'].items():
            for s in t['steps']: chk(f'{tid}/{s["id"]}', s)
    else:
        print(f'note: {ROBOT_JSON} not found, part names not checked')
    return errs


def cstr(s): return '"' + str(s).replace('\\', '\\\\').replace('"', '\\"') + '"'


def node_mask(D, k):
    if k == 'all': return '0xFF'
    return f"(1u << {[n['key'] for n in D['nodes']].index(k)})"


def gen_hpp(D, h):
    L = ['#pragma once', '// GENERATED by gen_pbdiag.py from pbdiag.yaml - do not edit. PeraBots Diagnostic Protocol data dictionary.',
         '#include <cstddef>', '#include <cstdint>', '', 'namespace perabots::diag {', '',
         f'inline constexpr uint32_t kDictVersion = {D["version"]};', f'inline constexpr uint32_t kDictHash = 0x{h:08X}u;   // CRC-32 of pbdiag.yaml (DID dict_hash)', '']
    L.append('// nodes (node masks below use bit = index in this list)')
    for i, n in enumerate(D['nodes']): L.append(f"inline constexpr uint8_t kNode_{n['key']} = 0x{n['id']:02X};")
    L += ['', 'enum class Type : uint8_t { U8, U16, U32, I16, I32, F32, Str, Bytes };', 'enum class Severity : uint8_t { Info, Warning, Error, Critical };', '',
          'struct DidInfo { uint16_t id; uint8_t nodes; const char *name; Type type; uint16_t size; float scale, offset, min, max; const char *unit; uint8_t rateHz; bool writable; };',
          'struct DtcInfo { uint32_t code; uint8_t nodes; const char *name; Severity severity; uint8_t fail, heal, confirm; uint8_t nFreeze; uint16_t freeze[6]; };',
          'struct IoInfo { uint16_t id; uint8_t nodes; const char *name; uint32_t maxMs; uint8_t nParams; };',
          'struct RoutineInfo { uint16_t id; uint8_t nodes; const char *name; uint32_t maxMs; uint8_t nResults; };', '']
    L.append('// ---- named IDs')
    for d in D['dids']: L.append(f"inline constexpr uint16_t DID_{d['name']} = 0x{d['id']:04X};")
    for d in D['dtcs']: L.append(f"inline constexpr uint32_t DTC_{d['name']} = 0x{d['code']:06X};")
    for i in D['io']: L.append(f"inline constexpr uint16_t IO_{i['name']} = 0x{i['id']:04X};")
    for r in D['routines']: L.append(f"inline constexpr uint16_t RT_{r['name']} = 0x{r['id']:04X};")
    L += ['', 'inline constexpr DidInfo kDids[] = {']
    for d in D['dids']:
        t, n = tsize(d['type'])
        L.append(f"    {{0x{d['id']:04X}, {node_mask(D, d['node'])}, {cstr(d['name'])}, Type::{t}, {n}, {float(d.get('scale', 1))}f, {float(d.get('offset', 0))}f, "
                 f"{float(d.get('min', 0))}f, {float(d.get('max', 0))}f, {cstr(d.get('unit', ''))}, {int(d.get('rate', 0))}, {'true' if d.get('write') else 'false'}}},")
    L += ['};', '', 'inline constexpr DtcInfo kDtcs[] = {']
    for d in D['dtcs']:
        fz = d.get('freeze', []); db = d.get('debounce', {})
        L.append(f"    {{0x{d['code']:06X}, {node_mask(D, d['node'])}, {cstr(d['name'])}, Severity::{SEV[d['severity']]}, {db.get('fail', 1)}, {db.get('heal', 1)}, {db.get('confirm', 1)}, "
                 f"{len(fz)}, {{{', '.join(f'0x{x:04X}' for x in fz) or '0'}}}}},")
    L += ['};', '', 'inline constexpr IoInfo kIos[] = {']
    for i in D['io']: L.append(f"    {{0x{i['id']:04X}, {node_mask(D, i['node'])}, {cstr(i['name'])}, {i.get('max_ms', 5000)}, {len(i.get('params', []))}}},")
    L += ['};', '', 'inline constexpr RoutineInfo kRoutines[] = {']
    for r in D['routines']: L.append(f"    {{0x{r['id']:04X}, {node_mask(D, r['node'])}, {cstr(r['name'])}, {r.get('max_ms', 5000)}, {len(r.get('results', []))}}},")
    L += ['};', '',
          'template <class T, size_t N> constexpr const T *find_by(const T (&a)[N], uint32_t id) { for (const auto &x : a) if (static_cast<uint32_t>(x.id) == id) return &x; return nullptr; }',
          'constexpr const DidInfo *find_did(uint16_t id) { return find_by(kDids, id); }',
          'constexpr const IoInfo *find_io(uint16_t id) { return find_by(kIos, id); }',
          'constexpr const RoutineInfo *find_routine(uint16_t id) { return find_by(kRoutines, id); }',
          'constexpr const DtcInfo *find_dtc(uint32_t code) { for (const auto &x : kDtcs) if (x.code == code) return &x; return nullptr; }',
          'constexpr bool on_node(uint8_t nodes, size_t nodeIndex) { return (nodes >> nodeIndex) & 1u; }', '',
          '} // namespace perabots::diag', '']
    return '\n'.join(L)


class Yaml11NoNorway(yaml.SafeLoader):
    """YAML 1.1 reads yes / no / on / off as booleans: the repair-tree branches (yes:, no:) and the power_switch
    parameter (on) must stay strings. Only true / false are booleans here."""
Yaml11NoNorway.yaml_implicit_resolvers = {k: [r for r in v if r[0] != 'tag:yaml.org,2002:bool'] for k, v in yaml.SafeLoader.yaml_implicit_resolvers.items()}
Yaml11NoNorway.add_implicit_resolver('tag:yaml.org,2002:bool', __import__('re').compile(r'^(?:true|True|TRUE|false|False|FALSE)$'), list('tTfF'))


def main():
    src = HERE / 'pbdiag.yaml'; text = src.read_text(encoding='utf-8')
    D = yaml.load(text, Loader=Yaml11NoNorway)
    errs = validate(D, text)
    if errs:
        print('pbdiag.yaml has errors:'); [print('  -', e) for e in errs]; sys.exit(1)
    h = zlib.crc32(text.encode('utf-8')) & 0xFFFFFFFF
    print(f"pbdiag.yaml ok: {len(D['nodes'])} nodes, {len(D['dids'])} DIDs, {len(D['dtcs'])} DTCs, {len(D['io'])} actuator tests, "
          f"{len(D['routines'])} routines, {len(D['trees'])} repair trees, hash 0x{h:08X}")
    if '--check' in sys.argv: return
    (HERE / 'pbdiag_dict.hpp').write_text(gen_hpp(D, h), encoding='utf-8')
    D['hash'] = f'0x{h:08X}'
    (HERE / 'pbdiag_dict.json').write_text(json.dumps(D, indent=1), encoding='utf-8')
    print('wrote pbdiag_dict.hpp, pbdiag_dict.json')


if __name__ == '__main__':
    main()

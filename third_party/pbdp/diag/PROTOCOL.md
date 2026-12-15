# PeraBots Diagnostic Protocol (PBDP) v1

A workshop-style diagnostic + repair interface for PeraBots robots, modelled on how car diagnostics work
(Mercedes-Benz XENTRY on UDS ISO 14229 + an ODX data dictionary): every board answers a fixed set of services, and
everything robot-specific (values, fault codes, tests, repair steps) lives in one data file, `pbdiag.yaml`.

| file | |
|---|---|
| `pbdiag.yaml` | the data dictionary: nodes, data IDs, fault codes, actuator tests, routines, repair trees. **Source of truth.** |
| `gen_pbdiag.py` | validates it and generates `pbdiag_dict.hpp` (C++, firmware + host) and `pbdiag_dict.json` (tools) |
| `pbdiag_codec.hpp` | framing, CRC, COBS, service + error codes (hand-written, no heap / exceptions) |
| `test_pbdiag.cpp` | host test |
| `make gen / check / test / test-service / test-sim / fw-check` | regenerate / validate / codec test / firmware-service test / end-to-end on the SIL simulator / compile for the STM32H7 |
| `pbdp.py` | Python reference tester (client library + CLI) |
| `stm32h7/app/diag/pbdiag_service.hpp` | the node service (sessions, security, DTC memory, IO, routines, gateway) |
| `stm32h7/app/diag/pbdiag_kati.hpp` | KATI main board glue (values, wheel IO, encoder routine + monitors) |

## 1. Nodes and routing
| id | node | link |
|---|---|---|
| 0x01 | main board (STM32H743) | USB-CDC to the PC; ESP-NOW dongle (wireless). **Gateway** |
| 0x02 | LiDAR head board (STM32H743) | UART through the slip ring to the main board |
| 0xF0 | tester (studio, RoboSim, scripts) | |

The tester sends every request to the main board. A frame whose `dst` is not the main board is forwarded unchanged
over the slip-ring UART and the answer is forwarded back (like a car's central gateway). If the head board does not
answer within `kGatewayHop` + P2, the main board answers `0x7F <sid> 0x25` (NoResponseFromSubnet).
`dst = 0xFF` = functional broadcast (TesterPresent, ClearDtc to all).

### Transports today
* **ST-Link mailbox** (no extra wiring; the studio already talks to the firmware over OpenOCD): the main board has
  `g_pbdp_req[]`, `g_pbdp_req_len`, `g_pbdp_req_seq` and `g_pbdp_rsp[]`, `g_pbdp_rsp_len`, `g_pbdp_rsp_seq` in RAM.
  The tester writes the frame bytes and the length, then changes `g_pbdp_req_seq`; the firmware answers within one
  main-loop pass and sets `g_pbdp_rsp_seq` to the same value (`g_pbdp_rsp_len = 0` = no answer). Addresses from
  `arm-none-eabi-nm` on the ELF, like `g_mot_cmd`.
* **SIL simulator**: UDP control port (`SIM_CTRL_PORT`, default 47012): send `pbdp <hex>`, receive `pbdp_rsp <hex>`.
* **Byte stream** (USB-CDC on Design 5L, a UART): the same frames back to back, each ended by 0x00 (`Deframer`).
* Python reference client: `pbdp.py` (`python pbdp.py --sim 47012 identify | dtc | read <names> | clear | log`).

## 2. Frames
```
COBS( ver | flags | seq | src | dst | sid | len (u16 LE) | payload[len] | crc16 (LE) )  0x00
```
* `ver` = 1. `flags`: bit0 response, bit1 event (unsolicited: periodic data, DTC event).
* `seq`: the tester counts 0..255; a response carries the request's `seq` (match answers, drop duplicates).
* `crc16` = CRC-16/CCITT-FALSE over `ver .. payload`. COBS makes 0x00 a pure frame delimiter, so a receiver re-syncs on
  the next 0x00 after any noise. Max payload 1024 bytes.
* Multi-byte values are little-endian, except DTC codes (3 bytes big-endian, as UDS).
* Live status lines that exist today (`$PB,...`, `@D{...}`) may continue on the same link: a PBDP receiver only acts on
  0x00-terminated frames that decode with a good CRC.

## 3. Responses, timing
* Request SIDs are below 0x40 or in 0xBA..0xBE (so `sid | 0x40` is always a distinct answer). Positive response: `sid | 0x40`. Negative: sid `0x7F`, payload `[request sid, NRC]` (UDS NRC values, see codec).
* P2 = 50 ms. A node that needs longer (routines, flash erase) answers `0x7F <sid> 0x78` (ResponsePending) at least
  every 2 s (P2*) and then the real answer.
* Sessions: **default** (read only), **extended** (actuator tests, routines, writes, clear), **programming**
  (firmware). A non-default session falls back to default after S3 = 5 s without TesterPresent (0x3E); actuator
  tests are stopped and outputs returned to the firmware at that moment.

## 4. Services
| sid | service | request payload | positive response |
|---|---|---|---|
| 0x10 | SessionControl | `[session]` 1 default, 2 programming, 3 extended | `[session, P2 u16, P2* u16]` |
| 0x11 | EcuReset | `[1 hard / 3 soft]` | `[type]`, then the node resets |
| 0x14 | ClearDtc | `[dtc 3B]` (0xFFFFFF = all) | `[]` |
| 0x19 | ReadDtc | `0x01 mask` count / `0x02 mask` list / `0x04 dtc3` snapshot / `0x06 dtc3` extended | count `u16` / list `(dtc3, status)*` / freeze-frame values / `[occurrences u16, first_s u32, last_s u32, cycles_since u8]` |
| 0x22 | ReadDid | `did u16 *` (max 8) | `(did u16, value)*` |
| 0x27 | SecurityAccess | `0x01` seed / `0x02 key u32` | `[0x01, seed u32]` / `[0x02]` |
| 0x2A | PeriodicDid | `[rate Hz or 0x04 stop], did u16 *` | `[]`; then event frames `(did, value)*` at the rate |
| 0x2E | WriteDid | `did u16, value` (writable DIDs, extended + security) | `[did u16]` |
| 0x2F | IoControl | `io u16, 0x03 adjust, params...` / `io u16, 0x00 return` | `[io u16, status]` |
| 0x31 | RoutineControl | `0x01 start / 0x02 stop / 0x03 results, routine u16, inputs...` | `[sub, routine u16, state]` (+ results for 0x03) |
| 0x34/36/37 | firmware download | address, size / block counter + data / CRC-32 | per block ack |
| 0x3E | TesterPresent | `[0x00]` (`0x80` = no answer) | `[0x00]` |
| 0xBA | EventLog (supplier-specific range, answer 0xFA) | `[from u16, count u8]` | `(time_s u32, kind u8, data u32)*` (resets, brownouts, DTC set/clear) |

Values are encoded as the DID's type in `pbdiag.yaml`; the physical value = raw x scale + offset, unit as listed.
`dict_hash` (0xF1A5) = CRC-32 of `pbdiag.yaml` the firmware was built with: the tester warns if it differs from its own.

## 5. Fault codes (DTC)
* Code 3 bytes `0xSSNNNN`: SS = system (01 LiDAR, 02 drive, 03 power, 04 floor sensors, 05 comms, 06 camera, 07 system).
* Status byte = UDS bits (testFailed, failedThisCycle, pending, confirmed, notCompletedSinceClear, failedSinceClear,
  notCompletedThisCycle, warningLamp).
* Debounce per code (`debounce` in the yaml): `fail` bad checks in a row set testFailed + pending; `heal` good checks
  clear testFailed; `confirm` operation cycles with a failure set confirmed (stored). An operation cycle = power-on
  to power-off.
* On the first failure the node stores the **freeze frame** (the code's `freeze` DIDs, max 6) and keeps occurrence
  count + first / last time (extended data). Confirmed codes, freeze frames and the event log are kept in flash.
* Severity: info (log only), warning (LED amber), error (feature disabled), critical (robot stops, LED red).

## 6. Actuator tests and routines
* Actuator tests (IoControl) run only in the extended session, only when the dictionary's `safe` condition holds,
  and are automatically returned to the firmware after `max_ms` or S3 (no tester).
* Routines are self-tests with typed results and a pass criterion (`pass`, with the simulator's expected values).
  `full_check` runs every routine that needs no fixture and sets DTCs for failures.

## 7. Security
Writes, firmware and calibration need SecurityAccess level 1: key = CRC-32(seed bytes || workshop secret). This stops
accidents (a wrong script writing calibration), not a determined attacker; the robot has no secrets worth more.

## 8. Guided repair (repair trees)
Each DTC points at a tree (`tree: T_...`). A tree is a list of steps; each step does one thing and branches:
* `ask` - a question for the technician (`yes` / `no`), optionally after an actuator test (`io`) so they can watch,
* `routine` - run a self-test (`pass` / `fail`),
* `read` - read a DID and compare with its min / max (`ok` / `low` / `high`).

A branch target is another step id, `go: T_OTHER` (jump to another tree), `repair: ...` or `info: ...` (leaves).
`parts` names the parts to highlight in the 3D model (robot package part names, checked by the generator).

## 9. Tools
* **Studio** (`studio/`, the existing serial tool): a Diagnostics page - identify all nodes, read / clear DTCs with
  freeze frames, live data (periodic DIDs, graphs), actuator tests, routines, guided repair with the 3D part shown,
  session log saved per robot serial.
* **RoboSim** (`robosim/`): a virtual node that answers PBDP from the simulation (with fault injection), so the
  diagnostics can be built and tested without hardware, and the 3D view for "where is this part".
* Firmware: one PBDP service module per board using `pbdiag_codec.hpp` + `pbdiag_dict.hpp`.

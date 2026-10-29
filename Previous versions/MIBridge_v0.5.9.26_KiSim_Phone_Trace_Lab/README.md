# VAGbit MIBridge v0.5.9.26 — KiSim Phone BAP Trace Lab

Based on v0.5.9.25 OEM C1 GetAll Test. **This is an experimental diagnostics release, not a verified fix for the Phone menu.**

## Changes
- Passive LSG `0x2B` request inspector on PQ CAN ID `0x67C`, showing opcode, function ID, full raw bytes, timestamp, time since previous request and counters. Segmented continuation frames are shown individually; they are **not** yet reconstructed into complete logical messages.
- `pqphone trace on|off|reset|status` serial commands.
- Activating the opt-in `pqphone session on` now also enables the detailed trace.
- OEM C1 response, C2/C3/C4 and D7 session laboratory retained from v0.5.9.25; unchanged unknown-function responses are deliberately **not** synthesized.
- `pqphone session off` restores the 0x66F OEM replay group automatically, along with normal music replay flags. Existing 0x66C/0x67D replay code is unchanged.

## Important: KiSim roles
KiSim (tmbinc/kisim) emulates the INSTRUMENT CLUSTER (BAP consumer). MIBridge emulates the opposite side, a BAP provider. KiSim's outgoing CAN 0x67C commands are **requests to recognize**, not provider frames to copy onto CAN 0x66F. The KiSim project demonstrates handshake order and screen functions 0x10–0x17 but does not establish matching provider payloads for this car.

## Recommended first test — passive only, preserve NAVI
1. Confirm the working setup: `pqphone session off`, `pqmusic on`, `pqmusic auto on`.
2. Enable tracing: `pqphone trace on`.
3. Perform an ignition cycle, observe the MFA menu and optionally make/receive a phone call while parked.
4. `pqphone trace status` then save the Serial log.
5. `pqphone trace off` to reduce output.

For an optional C1 test (CAN traffic changes, may affect the MFA menu): `pqphone session on` and ignition cycle. Restore with `pqphone session off`, `pqmusic on`, `pqmusic auto on` and ignition cycle.

## Known limitations
- No address-77 diagnostic module or CAN network management / OEM presence emulation added.
- The Phone menu is **not proven working**. KiSim integration in this version is a request-oriented trace and analysis aid; no unvalidated 0x10–0x17 phone status payloads are transmitted.
- This sketch has **not** been compiled against the ESP32 board package or tested on hardware. Use on a stationary vehicle / test bench; keep the confirmed working release available.

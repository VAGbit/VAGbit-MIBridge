# MIBridge v0.5.9.23 — Phone Session Lab

Experimental, opt-in Passat secondary-display BAP session based on observed `0x66F/0x67C` frames. Derived from v0.5.9.22; current-street reassembly and Terminal-15 fix retained.

## Test

1. Use isolated PQ bus with no original radio / Phone BAP provider transmitting; ignition on, stationary.
2. Send `pqphone session on`. This pauses legacy `0x66F` music FunctionList replay; the `0x66C` audio metadata provider stays active.
3. Cycle ignition off/on (or reboot the cluster) and test MFA menu.
4. Send `pqphone session status`. Record `[PQ PHONE SESSION RX/TX]` and the cluster result.
5. Revert: `pqphone session off`, `pqmusic on`, `pqmusic auto on`; then normal ignition cycle.

## What is / isn't implemented

Handles observed `0x67C` requests `1A C2`, `1A C3`, `1A C4`, `0A D7` with captured `0x66F` config, FunctionList, heartbeat and D7 frames; periodic heartbeat at 900 ms. `GetAll` currently uses an **experimental config/list proxy** — not a validated StatusAll implementation. No telephone UDS diagnostic identity, genuine address 77 emulation, full Bluetooth state, dialer or phonebook. **An instrument-cluster U1121 / telephone communication DTC does not prove a BAP fault or prove that the menu can be created by CAN alone.**

This is a firmware lab build, not compile/hardware validated. Back up the working v0.5.9.22 version. Do not test while driving.

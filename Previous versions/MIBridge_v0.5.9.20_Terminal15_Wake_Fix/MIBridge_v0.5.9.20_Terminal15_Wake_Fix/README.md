# MIBridge v0.5.9.20 — Terminal 15 / Lighting Wake Fix (test build)

Based on **v0.5.9.19 Phone Probe**. The working audio recovery, media BAP, phone probe and NAVI code are preserved.

## Observed PQ25 mapping

- `0x531[0] == 0x00`: contact OFF candidate.
- `0x531[0] == 0xC1`: lighting-only / transitional status; **never starts** MQB simulation.
- `0x531[0] == 0x01` or `0x03`: confirmed ON candidate after 3 consecutive frames.
- Unknown bit7-bearing states: do not cause ON.

## Engine start protection

Once ignition ON has been accepted, a bit7-bearing transition holds the accepted state. A following `0x00` must persist for 750 ms and pass a 1500 ms transition guard before shutdown. **Actual engine-cranking CAN sequence is not yet captured**, so this is a conservative test mechanism, not a verified production fix.

## Testing (stationary, well ventilated)

1. Contact off, lighting off: `pqwake status` → ignition 0, gateway 0.
2. Contact off, lighting on: `0x531 = C1`; MIB2 must remain off.
3. Contact on, lighting on: `0x531 = 01/03`; MIB2 starts.
4. Start engine: MIB2 should remain on; capture `pqmonitor all` around cranking.
5. Motor stopped, then actual contact off: stable `00` should stop gateway.
6. Verify Phone Probe (`pqphone status`) and media audio after ignition cycle.

Watch `[PQ TERM]`, `[PQ] IGNITION`, `[PQ WAKE DIAG]` and CAN TX ERROR lines. In case of unexpected behavior, turn ignition off and revert to known-good firmware.

Not compiled or hardware validated.

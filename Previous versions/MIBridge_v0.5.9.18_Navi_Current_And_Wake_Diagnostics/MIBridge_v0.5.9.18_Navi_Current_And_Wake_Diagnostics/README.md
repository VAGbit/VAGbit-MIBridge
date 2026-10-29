# MIBridge v0.5.9.18 — Current street and wake diagnostics

Based directly on v0.5.9.17 Audio Recovery Lab; audio code kept.

- Decode MQB segmented Navigation_SD 0x93 as current road, and 0x94 as next road.
- Forward only 0x93 as PQ current street (0x13); next road is cached but not sent as a speculative payload.
- Validate length-prefixed ASCII data and avoid confusing destination text with current street.
- Clear both road caches at ignition OFF.
- Wake diagnostics: `pqwake status` and `[PQ WAKE DIAG]` when the light changes while ignition is OFF/UNKNOWN.
- Road diagnostics: `pqnavi roads`.

### Important
Lighting issue is **not claimed fixed**. Ignition is still inferred from PQ 0x531 byte0 bit0. A light-only wake may involve a different 0x531 value, a brief terminal transition, or a physical MIB wake wire. Capture `pqwake status` with contact OFF, lights OFF and lights ON, plus `[PQ TERM]` and `[PQ WAKE DIAG]` messages. Do not block real ignition until the input is verified.

Flash only with car stationary and no OEM PQ radio attached to the BAP TX bus. Not compiled or hardware-tested.

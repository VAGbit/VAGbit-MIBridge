# MIBridge v0.5.9.22 — NAVI current street reassembly fix

Based on v0.5.9.21 Phone BAP Initialization; Terminal 15 wake fix and phone initialization preserved.

## Bug fixed

MQB navigation BAP long messages with class 0x4C, function 0x93 (CURRENT street) were finalized after their *first fragment*, because the segmented-transfer retention check only included 0x94 and 0xAE. This caused `MQB 93 incomplete/invalid bytes=4` and an empty street on PQ MFA.

Now 0x93 is held until continuation frames arrive, with the same timeout / next-transfer completion as 0x94. The 0x94 NEXT street remains separate; it is **not** used as CURRENT street. Invalid payloads now print up to 24 bytes of hex for diagnosis.

## Test

1. Load firmware with vehicle stationary, ignition on, MIB2 fully awake.
2. With MIB navigation displaying a current street, observe `[PQ NAVI ROAD] MQB 93 CURRENT='...'`, then `[PQ NAVI LIVE] street='...' delivered`.
3. Run `pqnavi roads` to compare current(93), next(94), transmitted count.
4. If 0x93 still logs `incomplete/invalid`, capture the new `raw=` hex; the assumption that 0x93 has a length-prefixed ASCII payload may need revisiting. The actual 0x93 protocol semantics remain to be verified.

Phone init from v0.5.9.21 is unchanged. Old `pqphone on` probe may emit extra phone frames; prefer leaving it off during the NAVI test.

Not compiled or tested on real hardware.

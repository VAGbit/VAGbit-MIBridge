# MIBridge v0.5.9.9 – PQ NAVI Maneuver Demo

Bench/test-only experimental release built from v0.5.9.8, retaining the MQB metadata buffer fix and PQ Audio redundancy.

## Test

Open Serial Monitor at 921600 baud, switch ignition on, then run:

- `pqnavi demo`
- `pqnavi demo status`
- `pqnavi demo off` (stops the pending demo queue, does not clear the MFA)

The demo sends Volkswagen Navigation_SD (LSG 0x32) over PQ CAN 0x67D:

| Function | Payload | Meaning |
| --- | --- | --- |
| 0x11 RG_Status | `01` | Active |
| 0x12 DistanceToNextManeuver | `00 00 0B B8 00 01 32 01` | 300 m, bargraph 50%, valid |
| 0x17 ManeuverDescriptor | `0D C0 00 00 00 00 00 00 00 00 00 00` | Turn right (first maneuver), others no symbol |
| 0x10 CompassInfo | `0A 00 E1` | SW; test value |
| 0x13 CurrentPositionInfo | length-prefixed UTF-8 | VAGbit Demo Straat |
| 0x14 TurnToInfo | two length-prefixed strings | Demo Afslag Rechts |

Functions 0x12 and 0x17 are added to the v0.5.9.8 demo. Existing audio decoder, CAN TX and other functions unchanged. The BAP field formats are based on VW Navigation_SD v2.80 and remain **unverified on this specific Polo cluster**. Do not use while driving. The firmware has not been Arduino-compiled or hardware-tested. A successful CAN TX alone does not mean MFA display acceptance.

If compass/street works but turn arrow does not, a missing BAP FunctionList capability, platform-specific feature support, ASG request/response session, display screen-selection state, or BAP transport issue may still be involved. Capture `monitor rx` / `monitor tx` for follow-up.

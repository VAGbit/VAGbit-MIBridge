# MIBridge v0.5.9.8 – PQ NAVI demonstration (EXPERIMENTAL)

Based on 0.5.9.7 redundant Audio delivery; existing music decoder and NAVI probe preserved.

Commands (Serial 921600):
- `pqnavi demo` – send one demo sequence over PQ 0x67D (requires ignition and PQ TX).
- `pqnavi demo status` – report queued, sent, error frames.
- `pqnavi demo off` – stop pending sends; cannot undo frames already delivered.
- `pqmonitor filter 67D` then `pqmonitor all` – optionally monitor PQ 0x67D.

Fixed sample values, NOT live route/position:
- VW Navigation_SD LSG 0x32 fct 0x11 RG_Status=1 (route guidance active)
- fct 0x10 CompassInfo: symbolic SW=0x0A, Direction_Angle=225 (0x00E1), big endian (0=N,90=W,180=S,270=E).
- fct 0x13 CurrentPositionInfo string: `VAGbit Demo Straat`
- fct 0x14 TurnToInfo string: `Demo Afslag Rechts`, blank SignPost.

CAN: 0x67D. Short BAP 0x4C|0x8x, segmented same framing as existing audio. Transmission is paced 20ms and deferred while other BAP queues are active.

Source: VW `LAH V2.80 Function Catalogue – Navigation_SD`, functions 0x10, 0x11, 0x13, 0x14. Note that this document defines the BAP application payload, not the specific instrument cluster compatibility or actual presentation. Testing is required.

CAUTION: bench use only, not while driving. One-shot demo sends synthetic route-active status; stop command cannot clear previously received state. Reset ignition / device if the MFA remains in the demo view. Arduino compile and real CAN device test were not available.

# VAGbit MIBridge v0.5.9.27 — OEM Phone Menu Replay Lab

Source: v0.5.9.26 + original Polo PQ25 capture `Geplakte tekst(20261026-130141).txt`.

## Purpose

Replays **24 original 0x66F CAN frames** from the original OEM BT module start session: C2, D3, C1 GetAll (7 segments), D0, D1, D2, D4 'Please switch on Bluetooth'. Replay runs one time, after native BAP FunctionLists are sent and no active boot/replay group remains.

This is a **test**, not a guaranteed functional Phone menu. The captured session belongs to the original module; phone display may need active acknowledgement and follow-up screen interaction. We have not compiled or hardware-tested this version.

## Test

1. Flash code. Verify normal NAVI and audio first with `pqphone session off`, `pqmusic on`, `pqmusic auto on`.
2. With ignition ON and native boot completed, run `pqphone trace on`, then `pqphone oem on`.
3. Wait until `Replay complete`, observe MFA Phone menu. Run `pqphone oem status` and `pqphone trace status`.
4. If MENU does not appear, compare 0x67C responses and enable raw log; do not enable old session.
5. To stop: `pqphone oem off`. To restore: `pqphone session off`; `pqmusic on`; `pqmusic auto on`; ignition cycle.

**Safety:** old `pqphone session on` is blocked to prevent proven NAVI regression. This experiment does not fake installation-list/UDS module 77. Do not connect two active phone providers on same bus. Test stationary. If NAVI is still affected, return to proven v0.5.9.22.

Known limitation: the capture includes `D4` screen display but the implementation is a one-shot bootstrap, not yet a fully responsive ongoing phone menu state machine. Some additional messages may be required.

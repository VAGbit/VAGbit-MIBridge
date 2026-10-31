# MIBridge v0.5.9.27 — OEM Phone Capture Lab

**Experimental, not hardware-validated.** Builds on v0.5.9.26.

The user-provided 2026-10-30 Polo PQ25 telephone log was parsed into OEM 0x66F-only capture stages.
The staged laboratory replay is **manually triggered** to avoid misleading unconditional radio/phone playback. No other CAN IDs are transmitted by the new stage handler.

## Use

1. Connect only to a safe isolated PQ25 test bus, with the OEM radio disconnected.
2. `pqphone session on`; ignition OFF/ON.
3. `pqphone session status`.
4. Optionally trigger OEM provider phases one by one:
   - `pqphone oem menu`
   - `pqphone oem connecting`
   - `pqphone oem connected`
   - `pqphone oem calls`
   - `pqphone oem dial`
   - `pqphone oem hangup`
   - `pqphone oem stop`
5. Observe MFA and capture logs.

To recover NAVI/audio: `pqphone session off`; `pqmusic on`; `pqmusic auto on`; cycle ignition.

## Implemented

- Existing 7-frame `4A C1` GetAll; C2/C3 response logic kept.
- Exact captured OEM `0x66F` frame sequences divided by recorded marks.
- BAP segmented transfers and periodic frames preserved in relative order during each manually initiated phase.
- `D0`/`D1`/`D3` baseline replies use recorded OEM payloads instead of echoing request payload.
- Existing `0x66C` audio and `0x67D` NAVI transmit functions untouched.

## Limits

- This is a deterministic **capture replay laboratory**, not a fully dynamic telephone state machine.
- Stages include user-specific contact/call text captured in the supplied log; avoid public sharing without sanitizing.
- Timings are clamped to 12–250 ms between provider frames for replay; not exact original wall-clock duration.
- BAP request/ack flow control for stage replay is not yet complete, so segmented transfers may need more pacing/ack handling.
- Dynamic MQB phone data to PQ BAP mapping and independent D4/D5/D6 implementations are not complete.
- No compile or ESP32 hardware test performed; test carefully.

Captured provider frame counts by phase: {'boot': 0, 'menu': 43, 'connecting': 9, 'connected': 53, 'calls': 98, 'dial': 65, 'hangup': 80}.

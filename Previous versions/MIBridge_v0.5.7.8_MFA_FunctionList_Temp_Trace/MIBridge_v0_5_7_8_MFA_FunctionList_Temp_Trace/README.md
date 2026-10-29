# MIBridge v0.5.7.8 — MFA FunctionList / Temperature TX experiment

Based on v0.5.7.7. Existing VCDS bridge, ignition, shutdown, lighting, PQ media and BAP config handler preserved.

## New experimental feature: original PQ radio FunctionList replay

When MFA sends `0x67C: 1A C1`, `1C 41` or `1C 81`, respond with the **original captured segmented FunctionList** on `0x66F`, `0x66C` or `0x67D`. Captured in `Geplakte tekst(20261026-131346).txt` from a PQ OEM radio. One segmented transfer at a time, 20 ms inter-frame pacing, sent only if original PQ radio disconnected. **Not verified on physical MFA.** This is a snapshot, not a stateful transport layer or live music metadata implementation. Confirm whether MFA changes from `Volkswagen Navigation`.

Commands: `pqmusic on` (default), `pqmusic off`, `pqmusic status`; `pqbap on` for TX/response logs; `pqmonitor off` to avoid flooding serial.

## New MQB temperature TX trace

The `0x6B7` Kombi_02 scheduler frame prints its entire 8-byte outgoing payload at most once per second, together with decoded PQ ambient temperature, original raw byte and age. Output: `[MQB TEMP TX] 6B7 dlc=8 data=... temp=... PQraw=... age=...`.

Commands: `mqbtemp on` (default), `mqbtemp off`, `mqbtemp status`, `pqtemp status`.

**Note:** This is the payload *attempted* on MQB; TX success/ACK is not established from the print alone. Use `canstats` and an independent MQB bus logger to check physical delivery. Current `0x6B7` payload initializes non-temperature bytes mostly as zero; actual MIB compatibility still needs validation against genuine Polo 6C capture.

## Safety and limits

- Use one provider per CAN ID: do not connect the original PQ radio while the replay is enabled.
- Test with vehicle stationary and reversible settings. `pqmusic off` disables added segmented responses without disabling the earlier boot replay.
- The U1121 telephone-control-unit DTC is not proof of a music function-list problem; both require separate validation.
- Code not compiled on ESP32 Arduino toolchain or hardware-tested here.

# MIBridge v0.5.8.0 — Automatic diagnostics

Built from v0.5.7.9. Existing CAN bridge, BAP replay, and ignition/shutdown logic are left intact.

## Behavior at boot

- Compact automatic diagnostic stream is **ON**. No need to type `pqbap on` or `pqmonitor all`.
- `[PQ MUSIC AUTO]` reports scheduling of the three function lists at ignition ON.
- `[PQ MUSIC TX]` reports every successfully submitted PQ-CAN segment for `0x66F`, `0x66C`, `0x67D`.
- `[AUTO MUSIC ERROR]` reports failures (first and every tenth to avoid log floods).
- `[MQB TEMP TX]` reports the complete `0x6B7` payload once per second (already existing functionality).
- `[AUTO DIAG]` every 10 seconds summarizes total and newly submitted music segments, failures, and `0x6B7` TX queue acceptances/failures.

## Commands

`autodiag status`, `autodiag on`, `autodiag off`. Detailed BAP logs remain optional with `pqbap on`; full bus capture with `pqmonitor all` is **not** automatically enabled to avoid serial overload.

## Collecting a session

Keep a serial terminal or capture program at 921600 baud with logging to a file enabled. Arduino Serial Monitor does not automatically save a permanent log simply because firmware prints it. Record boot, ignition OFF->ON, radio active, MFA display, and after 15 seconds the summary output. The firmware does not persist a trace to flash/SD.

## Limitations

Counters reflect calls accepted by CAN-controller transmission queues, not an externally verified successful CAN frame reception. This version improves logging; it does not change the Music BAP mappings or MQB temperature payload. Arduino compilation and hardware testing remain to be done.

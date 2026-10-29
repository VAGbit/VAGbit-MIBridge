# MIBridge v0.5.9.29 — Phone Screen State Machine test

## Changes from v0.5.9.28

- Fixes recorded transport ordering: **D2 start -> D2 C0 continuation -> D4 start**, rather than interleaving D4 before D2 C0. The bytes are preserved; the relative order is corrected for a legal segmented transfer.
- Reduces D3 FE / D5 screen refresh delay from 1700 ms to 450 ms and limits refreshes to 4 (experimental).
- Defers **only** scheduled 0x66F FunctionList replays for 6.5 s after complete OEM replay. 0x66C audio and 0x67D navigation are still transmitted. Previously queued 66F group resumes afterward.
- Logs D3 FF explicitly as a state transition, **not** conclusively as an exit.
- Original `pqphone session on` remains blocked. No invented OEM payloads.

## Testing (stationary / bench, no real OEM phone provider in parallel)

```
pqphone session off
pqmusic on
pqmusic auto on
pqphone trace on
pqphone hold on
```

Complete ignition cycle. Confirm NAVI/audio, then run:

```
pqphone oem on
```

Inspect whether Phone screen/text stays on for >=6 seconds and whether NAVI/audio remain.

```
pqphone hold status
pqphone oem status
pqmusic status
```

To stop repeat:

```
pqphone hold off
pqphone oem off
```

## Limitations

This is a focused hypothesis test, **not verified working** on Polo MFA. `D3 FE`, `D3 FF`, and `D5` semantics are inferred. The historical raw replay source was captured on the PQ25 bus but may require responsive state negotiation beyond this test. Check serial log for `[PQ PHONE SCREEN]`. No Arduino build or hardware flash performed here.

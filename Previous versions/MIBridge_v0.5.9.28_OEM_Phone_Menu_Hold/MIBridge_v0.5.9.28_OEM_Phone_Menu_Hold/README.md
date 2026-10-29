# VAGbit MIBridge v0.5.9.28 — OEM Phone Menu Hold (experimental)

Based on v0.5.9.27. Preserves normal 0x66F/0x66C/0x67D replay and old `pqphone session on` remains blocked.

## What changes

- Observes actual MFA `0x67C 0A D5 01` screen acknowledgment and `0x67C 2A D3 FE 00 00 00 03 FF` selection/status.
- **Only after both have been observed**, on later D3 requests, sends the original **D4 screen transfer (9 frames: indices 15..23)**, without repeating C1/C2/D0/D1.
- A quiet interval of 1700 ms and a **hard maximum of 12 refreshes** prevent bus flooding. This is a bounded diagnostic hold, not proof that the menu is persistent.
- Serialized with existing replay and state queues to avoid interleaving segmented D4 with FunctionLists. Does not emulate live calls yet.

## Test while stationary

1. Verify NAVI and audio: `pqphone session off`, `pqmusic on`, `pqmusic auto on`, ignition cycle.
2. Enable trace: `pqphone trace on`.
3. `pqphone hold on` then `pqphone oem on`. The first 24-frame bootstrap is unchanged.
4. Check whether Phone menu stays displayed longer, and run `pqphone hold status` and `pqphone oem status`.
5. Look for `[PQ PHONE HOLD] MFA D5 screen ACK`, `D3 select -> D4 refresh queued`, and `D4 refresh done`.
6. Stop future refreshes with `pqphone hold off`; `pqphone oem off` stops the initial replay. If any screen regression occurs, return to original settings and proven firmware.

**Not tested/compiled against the user's ESP32 environment.** D3 `FE` semantics are inferred from the observed trace. Unlike real phone sessions, this uses bounded screen replay as a hypothesis test. A real interactive menu will require request-driven screen data and states.

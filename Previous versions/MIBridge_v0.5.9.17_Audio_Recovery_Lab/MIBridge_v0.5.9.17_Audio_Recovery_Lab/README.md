# MIBridge v0.5.9.17 — Audio Recovery Lab

Source: user-provided Arduino sketch (v0.5.9.13 header). **Uncompiled, untested**.

## Changes
- `pqAudioHasMetadata` starts false and means a complete title+artist+album triplet, not just any title.
- Standalone title is held for 3 seconds before fallback display; full triplet takes priority.
- Refresh every 1800ms after a valid title even if artist/album never arrive.
- Title-only output uses three-string BAP framing with placeholders (`" "`) for missing artist/album. Hardware behavior remains experimental.
- After 12 seconds without full metadata, replays *PQ-side* captured Audio and Radio FunctionLists. Up to 3 attempts, 20 seconds apart. Does not reset ESP32 or force MIB2 awake.
- Reset recovery state on actual ignition off and on.
- Existing NAVI and other functionality unchanged.

## Important limitation
PQ FunctionList retries cannot force the MQB MIB2 to re-send its source metadata. If no full triplet appears on the MQB bus, recovery can only refresh the PQ display/session or show the known title. Investigate MQB BAP requests/response sequences separately; do not inject speculative requests into live vehicle bus.

## Test
Use serial monitor at 921600. Keep `monitor off` for best capture performance, then compare the logs `[PQ AUDIO RADIO TRIPLET]`, `[PQ AUDIO META]`, `[PQ AUDIO RECOVERY]`, `[PQ AUDIO REFRESH]`, `[PQ MUSIC TX]`, and `[PQ AUDIO TX DONE]` over contact OFF/ON cycles. Test only while stationary or on bench.

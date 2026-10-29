# MIBridge v0.5.9.5 — Metadata Source Diagnostics

Based on v0.5.9.4. Preserves proven PQ Audio BAP 0x66C encoder, CAN pinout and NAVI code.

## Findings from the 2026-10-28 log

Complete metadata decoded for `Close to You`, `All Good Things`, `We Can Escape`, `i feel like i'm drowning`. Other songs arrived only as `0x4C/0x55` title, such as `Miracles`, `Follow Me` and `Funeral Song`. No artist/album for those appears in this *serial* capture. Cannot infer whether MIB emitted it elsewhere without RAW MQB capture.

## Changes

- Accept up to 95-byte raw station/title name in 0x55 messages; previously names longer than 23 bytes were discarded. Trim to 31 visible characters at the PQ destination (existing buffers).
- Fix byte addition overflow in bounds check for long name.
- Explicit `[PQ AUDIO SOURCE 55]` and length/truncation log to separate title-only messages from full triplets.
- Keep 350 ms title fallback and immediate upgrade to three fields when full triplet arrives.

## How to test

Check startup banner says v0.5.9.5, then switch tracks and copy `[PQ AUDIO SOURCE 55]`, `[PQ AUDIO RADIO TRIPLET]`, `[PQ AUDIO TRIPLET MISS]`, `[PQ AUDIO LIVE]` lines. For a track producing only 0x55, no unsupported artist/album are invented. To investigate other missing titles we will need a raw MQB CAN capture.

Not Arduino-compiled or hardware tested.

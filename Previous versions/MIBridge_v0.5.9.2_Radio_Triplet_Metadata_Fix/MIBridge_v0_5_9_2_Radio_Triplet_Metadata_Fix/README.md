# MIBridge v0.5.9.2 — Radio Triplet Metadata Fix

The MIB2 radio BAP 0x4C / 0x55 fallback can carry **three length-prefixed metadata fields**, e.g. title `Come As One - Brennan Heart Remix` (0x21 bytes), artist `G-Town Madness, The Viper, Brennan Heart` (0x28 bytes), and album. v0.5.9.1 only printed `[RADIO] Text` without applying it.

This test build parses the three fields from the original byte payload (not the formatted log), updates the existing audio metadata state, cancels the stale track candidate and loading placeholder, and schedules the **unchanged verified PQ BAP Audio encoder**. If the frame is incomplete/unrecognized it is left alone and the existing decoder paths remain active.

Expected: `[PQ AUDIO RADIO TRIPLET]`, `[PQ AUDIO LIVE]`, `[PQ AUDIO TX DONE]`. A received triplet is not proof of display reception, and firmware compile / hardware acceptance have not yet been verified.

All other firmware features and Navi probes retained from 0.5.9.1.

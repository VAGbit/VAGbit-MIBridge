# MIBridge v0.5.9.4 — Metadata Parser Correction

Based on v0.5.9.3. Fixes incorrect field-marker positions in `pqDecodeRadioTriplet()` to match already proven `tryPrintMediaMetadata()` grammar: `[title-length][title] 48 00 00 [artist-length][artist] 49 [album-length][album] 4A`.

When a radio payload fails validation, prints `[PQ AUDIO TRIPLET MISS]` followed by raw bytes (up to 96). A valid complete triplet prints `[PQ AUDIO RADIO TRIPLET]` and preempts a pending title-only candidate. Existing KiSim 0x66C transport, NAVI and gateway remain unchanged.

**Note:** If the MIB2 sends only a station/title field, album and artist cannot be reconstructed; the fallback still displays the title. No Arduino build or hardware test was performed.

Test on a stationary vehicle. Capture logs with `[RADIO] Text`, `[PQ AUDIO RADIO TRIPLET]`, `[PQ AUDIO TRIPLET MISS]`, `[PQ AUDIO LIVE]`.

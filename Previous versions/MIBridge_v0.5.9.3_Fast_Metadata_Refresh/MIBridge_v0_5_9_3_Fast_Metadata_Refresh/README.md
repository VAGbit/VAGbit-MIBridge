# MIBridge v0.5.9.3 - Fast Metadata Refresh

- The uploaded log reports v0.5.9.0, and shows `Gravity` transmitted through title-only fallback. Confirm firmware banner displays **v0.5.9.3** after flashing.
- Title-only fallback delay reduced from 1100ms to 350ms. This improves speed but does NOT invent missing artist/album.
- Complete `[MEDIA UPDATE]` and the experimental `[PQ AUDIO RADIO TRIPLET]` decoder from v0.5.9.2 can still replace fallback with real artist and album immediately.
- PQ Audio minimum update spacing reduced 300ms -> 160ms. On enqueue failure, retry after 250ms instead of 2000ms; retains busy-queue arbitration to avoid collision.
- Replayed MFA requests retransmit after >1200ms rather than >5000ms.
- Ignore `Not Provided` as track metadata.
- No BAP encoder, bus speed, hardware pin or NAVI changes.

### Verify
1. Flash and confirm `[MFA 0.5.9.3]` in Serial Monitor.
2. Switch tracks: `[PQ AUDIO CANDIDATE]`, `[PQ AUDIO FALLBACK]`, `[PQ AUDIO LIVE]`, `[PQ AUDIO TX DONE]`.
3. A valid complete metadata frame should instead show `[PQ AUDIO META]` or `[PQ AUDIO RADIO TRIPLET]` with artist and album.
4. If those never appear for `Gravity`, the MIB2 has not yet supplied a verified complete triplet; don't substitute stale data.

Not Arduino compiled or hardware verified.

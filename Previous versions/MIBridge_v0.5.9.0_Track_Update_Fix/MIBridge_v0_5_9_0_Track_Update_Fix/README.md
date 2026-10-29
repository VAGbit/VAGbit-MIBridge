# MIBridge v0.5.9.0 – Track Update Fix (test build)

Based on v0.5.8.9. The new log shows that `[RADIO] Station: The Indoor Main` arrives after the initial `MEDIA UPDATE`, but no new PQ update follows. The condition `!pqAudioHasMetadata` previously blocked all later station/title updates.

Changes:
- A different RADIO Station/title is held for 1100 ms to wait for a complete MQB metadata triplet.
- If no new triplet arrives, it becomes the current track title and is queued through unchanged working 0x66C / BAP 0x15 transport; artist/album from previous track are cleared.
- A complete metadata triplet always takes precedence and cancels the pending fallback.
- `LOADING MEDIA` is only used until current media/title metadata has arrived.
- `[PQ AUDIO TX DONE]` confirms all fragments were sent to the MCP2515; it does **not** prove the MFA accepted them. `[PQ AUDIO TX FAIL]` logs failed fragments and schedules a retry.
- NAVI, diagnosed CAN bridge and KiSim encoding are unchanged.

Test: boot, watch LOADING disappear when first metadata arrives, skip track. Expect `[PQ AUDIO CANDIDATE]`, then `[PQ AUDIO META]` OR `[PQ AUDIO FALLBACK]`, then `[PQ AUDIO LIVE]` and `[PQ AUDIO TX DONE]`.

Not compiled on Arduino or verified on hardware.

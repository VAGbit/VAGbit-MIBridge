# MIBridge v0.5.8.9 — Conditional Loading Media

Built from v0.5.8.8. This release changes only the loading placeholder eligibility.

- LOADING MEDIA is queued on ignition only when `pqAudioHasMetadata == false`.
- In `updatePqAudioLive`, any pending loading placeholder is superseded by actual metadata.
- Valid metadata from the existing complete `[MEDIA UPDATE]` parser remains higher priority.
- Existing BAP encoder, other audio sources and NAVI functionality are otherwise unchanged.

Note: `pqAudioHasMetadata` becomes true after a complete valid media title is decoded and resets on ignition OFF. A radio station alone does not count as a complete media metadata triplet.

This is a source patch; compilation and on-device validation are not yet confirmed.

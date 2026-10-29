# VAGbit MIBridge v0.5.9.6 — Extended MQB Metadata Buffers

## Root cause discovered

The original MQB emulator decoder was reused with a 56-byte dedicated media buffer and a 96-byte segmented BAP buffer. A long title + artist + album may exceed either buffer; the first decoder silently resets and the second truncates. This produces the observed `SOURCE 55` title-only fallback even if a full message exists.

## Changes

- Media assembly buffer **56 → 224 bytes**, using 16-bit length tracking.
- Radio/Phone/NAVI segmented BAP assembly buffer **96 → 224 bytes**, using 16-bit length tracking.
- Update triplet parser length and printable debug helper to 16-bit lengths.
- Add `[PQ AUDIO MQB OVERFLOW]` diagnostics.
- Preserve existing 350ms title fallback and full metadata priority; no changes to verified PQ 0x66C CAN encoder or NAVI CAN replies.

## Important limits

- **This is a concrete parser defect fix, but not proof** that every MIB2 track contains all metadata. Different media sources can emit only an 0x55 label or a different function. The source emulator itself had the same small buffers.
- PQ display strings are still truncated to 30 bytes by the existing KiSim encoder, which is separate from MQB input length.

## Test

Flash and verify `[MFA 0.5.9.6]`; change 10 tracks. Compare `[PQ AUDIO RADIO TRIPLET]`, `[MEDIA UPDATE]`, `[PQ AUDIO SOURCE 55]` and `[PQ AUDIO MQB OVERFLOW]`. If it still sends only title, record raw MQB CAN traffic for the affected track to identify the alternate function, rather than guessing its artist or album.

Not compiled with Arduino or hardware-tested.

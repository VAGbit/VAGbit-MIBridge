# MIBridge v0.5.9.32 - OEM Phone Bootstrap

Built from the original v0.5.9.21 Phone BAP Initialization sketch, not from the experimental v0.5.9.30/31 phone-session branch.

## What is retained

- Original 13-frame `pqphone init` OEM phone bootstrap, including the captured `D4` Bluetooth message.
- Existing `pqmusic` C1 GetAll (7-frame), 66C audio, 67D navigation and LOADING MEDIA behavior.
- Existing radio boot and PQ ignition detection.

## OEM log additions

- Exact 0x66F replies to 0x67C requests `2A D0 00 03`, `2A D1 01 00`, `2A D3 ...`, `0A D7 01`, taken from 2026-10-30 original Polo capture. D3 is currently the logged startup state only; do not treat it as a live call emulator.
- Deferred CAN writes and one owner for these new responses, avoiding multipart interleaving.
- Logging of matched requests and complete transmitted reply bytes.

## Automatic operation

- On each confirmed ignition ON, the 13-frame phone bootstrap is automatically armed and starts after the original radio/audio/NAVI init queues clear.
- `pqphone auto on` (default), `pqphone auto off`, `pqphone oem status`.
- Manual `pqphone init` remains available, but is not required.
- If the old phone menu does not appear, compare the serial log and CAN traffic; this is a capture-based test, not a verified complete BAP phone emulator.

## Cautions

- Bench/test CAN only, never alongside the original telephone module at ID 0x66F.
- No automatic dialing and no live MQB call-data translation.
- Not hardware-tested or compiled against the actual project toolchain.
- For clean fallback use `pqphone auto off`, then `pqmusic replay`. Reboot/ignition cycle if necessary.

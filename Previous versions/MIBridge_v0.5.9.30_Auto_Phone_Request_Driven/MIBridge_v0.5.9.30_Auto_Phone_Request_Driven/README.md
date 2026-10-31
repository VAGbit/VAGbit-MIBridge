# MIBridge v0.5.9.30 - Auto Phone Request Driven (experimental)

Phone Session is enabled from cold firmware startup (no serial command required).

Behavior:
- Respond to MFA 0x67C phone requests on 0x66F.
- 1A C1 triggers the seven original OEM GetAll fragments.
- 1A C2/C3/C4 trigger configuration / function list / heartbeat replies.
- 2A D0/D1/D3 and 0A D7 use captured baseline responses.
- Does not automatically start OEM phase capture replay or fake Bluetooth pairing.
- Phone responses no longer wait for radio boot, audio/navi replay masks, or music-auto queue to clear. Ongoing segmented audio transmission is still serialized.
- Preserve existing 0x66C audio and 0x67D navigation code.

Testing: Flash, power cycle ESP32, then ignition OFF/ON. No `pqphone session on` command is necessary. `pqphone session status` for counters. If display disappears: `pqphone session off`, `pqmusic on`, `pqmusic auto on`, `pqmusic replay` followed by ignition cycle.

IMPORTANT: Not compiled or tested with hardware. Not yet a full OEM Bluetooth phone implementation. Keep the 0.5.9.22 backup.

# MIBridge v0.5.9.16 — PQ RGI Bench Test

Based on v0.5.9.15. Audio progressive refresh, MQB street 0x93, next road 0x94, compass 0x90, and 0x5F0 shutdown dim fix retained.

## Serial commands (921600 baud)
- `pqnavi rgi start`: temporarily suspend live NAVI and NAVI property output; send repeated standalone PQ route-guidance test on 0x67D.
- `pqnavi rgi status`: check send counters.
- `pqnavi rgi stop`: restore previous NAVI live/property settings.
- `pqbap on`: enable PQ BAP RX/TX tracing to inspect cluster requests.

## Test sequence
- Navigation_SD LSG 0x32, `ActiveRgType (0x27)=0` (RGI)
- `RG_Status (0x11)=1` (active)
- `DistanceToNextManeuver (0x12)`: 300 m, bargraph on, 50%, valid; segmented
- `ManeuverDescriptor (0x17)`: candidate right turn, two empty records; segmented

**Experimental:** PQ short/segmented status transport uses the existing firmware convention. ManeuverDescriptor candidate structure and acceptance by Polo MFA have not been verified. This mode intentionally isolates the test from MQB road traffic. Intended for supervised bench testing only. Do not use displayed instructions for driving. No ESP32 hardware compilation performed.

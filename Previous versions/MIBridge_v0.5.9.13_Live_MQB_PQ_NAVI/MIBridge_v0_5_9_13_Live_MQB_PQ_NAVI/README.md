# MIBridge v0.5.9.13 — Live MQB to PQ Navigation_SD experimental bridge

Based on v0.5.9.12. Preserves audio progressive refresh and display-brightness shutdown fix.

- MQB road/street BAP fct `0x94` (captured text) -> PQ Navigation_SD CurrentPositionInfo `0x13` on `0x67D`, using the same segmented format that displayed VAGbit Demo Straat.
- MQB NAVI fct `0x90` on extended CAN `0x17333210` / `0x17333211`: forward the three bytes after `4C 90` *unchanged* as PQ CompassInfo fct `0x10` via short frame `4C 90 xx xx xx`. No endian conversion, heading scale or direction mapping: this is an intentional experiment for verifying the encoding. Invalid symbols or unexpected directions can occur.
- Latest street periodically resent every 3 s; heading every ~700 ms while recent (<10s). Nonblocking scheduler prioritizes active PQ frames.
- `pqnavi live on`, `pqnavi live off`, `pqnavi live status`. Enabled by default for bench testing. Contact OFF clears in-flight state.

Test: check MIB compass and MFA compass side-by-side. Record `[PQ NAVI LIVE] compass MQB90 raw=` and exact directions. Street must update when the MIB outputs `0x94`. Do not use experimental compass output while driving.

Not compiled or hardware tested.

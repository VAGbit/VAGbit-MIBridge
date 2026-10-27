VAGbit MIBridge v0.5.6 — Standalone PQ TX / Polo 6C Kombi_02 experiment
======================================================================

IMPORTANT: EXPERIMENTAL FIRMWARE. UNCOMPILED/UNTESTED. Use on an isolated bench
or a controlled PQ infotainment setup with the ORIGINAL RADIO DISCONNECTED.
Never use concurrent 0x66C radio transmitters. Do not connect this emulator
to a real MQB gateway that already transmits these same CAN frames.

Changes relative to v0.5.5
-------------------------
- MCP2515 on PQ CAN A / 100kbps enters NORMAL mode automatically at boot;
  pqTxEnabled is set TRUE only after successful MCP2515 initialization.
- pqMediaEnabled and pqRadioReplayEnabled default TRUE. All function
  schedulers remain independent of a USB/Serial connection.
- Previous commands pqtx, pqmedia and pqradio remain for manual override.
- 32-frame experimental PQ radio boot capture is now non-blocking (one frame
  every 25ms); the heartbeat continues every 2s while gateway is ON.
- Media BAP message fragmentation is now non-blocking: queued and sent one
  CAN frame at a time every ~3ms. A second transfer arriving while the first
  is busy is counted as a reject; nothing is silently overwritten.
- No interleaving between radio boot replay and media fragment transfer.
- High-volume PQ monitor remains OFF by default; logging guard added.
- Live outside temperature from PQ 0x527 byte[5] remains enabled as in v0.5.5.
- MQB 0x6B7 temperature quality bit (bit55) set to 0 for a direct controlled
  comparison with the recorded Polo 6C trace. This bit's semantics are NOT
  conclusively determined. This is NOT confirmed to fix MIB display.

Polo 6C log 11.5 deg C display
-------------------------------
File: session_415048400(1).mqblog, MQLG v1 binary, 82261 CAN frames,
~181.44 seconds, 117 frames with CAN 0x6B7. All 117 have:
   Byte[5] = 0x1C (fuel raw 28)
   Byte[6] = 0x00 (quality bit 55 = 0)
   Byte[7] = 0x7C => with factor 0.5 and offset -50 => 12.0 C
The display was reported to show 11.5 C; 0.5 C discrepancy not explained.
A decoding mismatch, display rounding/filtering, or another source remains
possible. The payload observed in first trace sample is:
  0x6B7 3C 49 A3 CE 02 1C 00 7C

Note: Our emulator leaves other 0x6B7 bytes as before (zeros). This is
not a complete capture-matched 0x6B7 frame. If temperature remains absent,
compare instrument-cluster presence, message content and timing. Do not
assume setting the quality bit to 0 alone is sufficient.

Recommended test
----------------
1. Remove OEM PQ radio and hardware MQB gateway from the respective buses.
2. Power up MIBridge and 5F. No USB connection required.
3. Turn on PQ ignition and check PQ/MQB behavior.
4. Optional serial at 921600: pqstats; pqmedia status; pqradio status;
   pqtemp status; pqbap on; pqbap status.
5. To disable PQ TX immediately for troubleshooting: pqtx off.
6. CAN TX mode remains NORMAL even with no USB. USB connection does not
   change the startup behavior.

Limitations
-----------
- PQ radio/phone/nav BAP emulation remains incomplete; this does NOT
  guarantee restored MFA menus. The 32-frame capture is a laboratory replay.
- The exact original PQ 0x66C media payload encoding is unverified.
- No Arduino/ESP32 toolchain compile or hardware validation performed.

# MIBridge v0.5.9.31 - Phone TX Isolation Diagnostics

## Scope
This is a focused regression diagnostic build based on v0.5.9.30. It is NOT a complete phone menu emulator.

- Phone Session is armed automatically from power-on. No serial command is required.
- Cancels the legacy pqmusic phone FunctionList group (0x66F) when phone session is active.
- Prevents the legacy pqmusic sender from transmitting 0x66F even if a group was already active.
- Preserves the existing 0x66C audio and 0x67D navigation paths and replay commands.
- Logs every received 0x67C frame as [PQ PHONE RAW RX], including all payload bytes.
- Logs every successfully sent 0x66F frame as [PQ PHONE RAW TX].
- Avoids re-queuing C1 during an ongoing seven-frame C1 transmission.

## Test
Flash, then reset ESP32 before switching ignition on. Observe Phone, Navi, LOADING MEDIA and obtain serial log covering ignition cycle. `pqphone session status` and `pqmusic status` show internal state. Compare raw RX and TX with OEM log. If Navi disappears, use:

    pqphone session off
    pqmusic on
    pqmusic auto on
    pqmusic replay

If CAN TX ERROR storms occur on other IDs, test bus/transceiver connectivity separately and stop transmitting on a live vehicle until diagnosed.

## Limitations
Untested on target ESP32 and uncompiled in Arduino IDE. D2, D4, D5 and D6 handling remain incomplete. The code does not guarantee that the MFA phone menu will appear. Other code paths may still issue 0x66F frames outside the legacy pqmusic sender; raw TX diagnostic logs help identify this.

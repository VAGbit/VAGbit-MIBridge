# VAGbit MIBridge v0.2 — Developer COM

A direct-USB-COM developer build based on the v0.1 dual-CAN bridge and the user's MQB Emulator v1.1.14 BAP Lab.

## Differences from v0.1
- Removed the `VAGbitDeviceProtocol.h` include, instance, initialization and serial command interception.
- All commands now go directly to original `processCommand()`.
- Serial baud **921600**, newline termination (Arduino IDE Serial Monitor); USB CDC on boot may need enabling for ESP32-S3 depending on board settings.
- Disables WiFi, Web UI and OTA at startup (`MIBRIDGE_DEV_COM_ONLY=1`). Code is retained but inactive, so Arduino core WiFi libraries are still included.
- Prints received commands back with `[COM] >`.

## CAN wiring (LILYGO T-2CAN V1.0)
- CAN B/TWAI GPIO7 TX/GPIO6 RX: isolated MQB CAN at 500 kbit/s.
- CAN A/MCP2515 SPI (CS10, SCK12, MOSI11, MISO13, RESET9): PQ via fault-tolerant LS-CAN to normal CAN converter; **both sides at 100 kbit/s**.
- Use proper common signal reference and correct termination on each physical bus. Verify polarity, transceiver type and actual board revision.
- PQ TX starts **disabled/listen-only**. `pqtx on` allows writing validated frames and CAN ACK; BAP media/navigation auto-send is **not implemented**.

## Commands
- `pqstats` — PQ status counters
- `pqtx on` / `pqtx off` — PQ TX allowed or listen-only
- `pqauto on` / `pqauto off` — PQ ignition auto mapping
- Existing MQB emulator commands remain available. Enter `help` for its command listing.

## Dependencies
- ESP32 Arduino core (ESP32-S3)
- autowp `arduino-mcp2515` library (`mcp2515.h`)
- **No VAGbitDeviceProtocol.h required.**

## Testing caution
- No hardware/Arduino build performed here; exact LILYGO board/library options still need testing.
- First test isolated MIB2 bus; then PQ RX in listen-only mode. Leave PQ TX disabled while validating converter wiring.
- The existing gateway and bus management code is inherited; this is not a production safety-certified adapter. Do not connect duplicate gateways on same CAN segment.

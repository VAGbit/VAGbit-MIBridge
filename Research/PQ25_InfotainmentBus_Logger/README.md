# VAGbit PQ Event Logger v1.5.0

## Stability improvements
- CAN frames are received before any serial work and buffered in a 512 frame queue.
- All serial output (frames, stats, INPUT, EVENT, warnings) is queued in a 32 KB TX ring and only sent when Serial.availableForWrite indicates capacity. Runtime has no Serial.print/printf/println.
- Frame output reserves 1024 bytes for metadata, but USB/host can still fall behind: dropped_frames and dropped_tx counters make data loss visible. No firmware can guarantee lossless unlimited streaming when the host is disconnected or too slow.
- Windows recorder stores raw serial bytes directly to an on-disk `.log` file. Avoid Arduino Serial Monitor for high-rate logging.
- Firmware marks every line typed over serial as `# INPUT,<millis>,<exact_text_escaped>`, including unrecognized text. Recognized commands produce an additional `# EVENT,<millis>,...`. It logs complete submitted lines, not keystrokes while composing.
- The Windows logger writes `# HOST_INPUT,<UTC_ISO>,<text>,sent=<command>` to disk **before** sending, so typed text survives even if ESP serial output is stopped. Shortcut digits 1..7 map to commands; any other text is sent unchanged.

## Installation
Arduino ESP32 board with GPIO17/18 and TWAI 100 kbps, LISTEN_ONLY. Open `VAGbit_PQ_Logger_v1_5_0.ino` in Arduino IDE and upload.
On Windows close Arduino Serial Monitor, run `start_logger.cmd`, enter the COM port. Python 3 and `pyserial` required. After recording type `/quit`.

## Commands
`ON`, `OFF`, `VOLUP`, `VOLDOWN`, `NEXT`, `PREV`, `VOICE`, `MFSW NEXT`, `MFSW VOLUP DOWN`, `MARK free comment`, `S`, `P`, `H`. Any other text is preserved as an INPUT record but does not produce an EVENT.

For precise MFSW detection: type a command **before** pressing the button, then press. Wait ~2s between presses. Input timestamps are not physical button timestamps.

## Output
`timestamp_ms,can_id,extended,dlc,data` frames, `# INPUT` all serial lines, `# EVENT` recognized actions, `# STATS` every 10 seconds, `# HOST_INPUT` all Windows typed text. Free text is preserved with escaping. If `dropped_frames>0` or `dropped_tx>0`, capture fidelity was lost because downstream link was too slow.

## Electrical safety
This firmware is listen-only. Keep the correct physical low-speed fault-tolerant to high-speed CAN interface for this vehicle and do not connect a standard HS transceiver directly to a low-speed fault-tolerant CAN pair.

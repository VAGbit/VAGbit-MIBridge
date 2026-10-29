# MIBridge v0.5.9.21 — Phone BAP Initialization (experimental)

Based on v0.5.9.20 Terminal15 Wake Fix, preserved as-is. Includes the working existing audio/media and NAVI pathways.

## Source
Original Polo/PQ25 CAN capture `Geplakte tekst(20261026-130141).txt` near 20,304–21,003 ms, from an OEM system with Phone menu active; BAP reverse-engineering reference PDF (BAP_Telefon_04, CAN 0x66F, LSG 0x2B).

## Run (bench / vehicle stationary only)
- Verify the original radio/phone BAP provider is not simultaneously transmitting on PQ CAN; this firmware is NOT a transparent multi-provider merger.
- Enable ignition, allow full initial media bootstrap.
- Send `pqphone init` (or `pqphone on`) via Serial Monitor.
- `pqphone status` to inspect progress.
- Observe whether the Phone menu is visible and whether it contains `Please switch on Bluetooth.`
- Probe is **one-shot**. Issue `pqphone init` again to retry. `pqphone off` aborts queued transfer.

## Frames
Verbatim from original 100 kbit/s PQ25 capture: 0x66F Config 0A C2..., 2-frame FunctionList 3A C3..., 2-frame D2..., and 8-frame D4 display text. Original audio FunctionList 4A C1... continues being sent by the previously implemented music replay (not duplicated here).

## Limitations
This is an experimental replay, not a complete telephone protocol emulator. Some clusters may demand specific 0x67C Get/GetAll replies or coding changes. No phone calls or false paired-state emulation. Not hardware compiled/tested. PQ BAP transmissions temporarily defer the existing media TX path only during the ~325 ms Phone transfer.

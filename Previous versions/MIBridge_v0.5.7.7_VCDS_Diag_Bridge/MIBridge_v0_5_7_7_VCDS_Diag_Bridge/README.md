# VAGbit MIBridge v0.5.7.7 — Diagnostic forwarding / F197 spoof

Based on v0.5.7.6 (light switch shutdown fix).

## Changes
- By default, forwards **standard 11-bit diagnostic CAN IDs 0x700–0x7FF** PQ -> MQB and MQB -> PQ, preserving DLC and 8-byte payload. This transparently forwards ISO-TP single/multi-frame traffic and flow-control frames without reassembly.
- The diagnostic bridge is independent of MQB gateway simulation and ignition state; do not connect it to a live vehicle until diagnostics and routing are validated.
- `diagspoof` defaults ON and intercepts **only** PQ-side 5F DID F197 (`0x773`, request `03 22 F1 97`). It replies on PQ `0x7DD` as `MQB-PQ-BRIDGE`. The intercepted request and subsequent tester flow control are NOT forwarded to MQB, avoiding conflicting real 5F and spoof replies.
- Other diagnostic requests, including other DIDs on `0x773`, are forwarded to the real MIB and its `0x7DD` replies forwarded to PQ.

## Commands (921600 baud)
```text
diagbridge status
diagbridge on
diagbridge off
diagspoof
diagspoof on
diagspoof off
```
`diagbridge status` shows forwarded frames in each direction, errors and suppressed F197 frames.

## Scope / limitations
- The ID range is deliberately limited. **This is not a universal OBD/VCDS gateway.** Vehicle gateways may route requests via other IDs, extended 29-bit IDs, K-Line, or require address translation, CAN FD, timing handling or security access. These are not implemented.
- Do not bridge ordinary vehicle control frames between PQ (100 kbit/s) and MQB (500 kbit/s).
- This implementation assumes the PQ tester uses the same 11-bit diagnostic arbitration IDs as the MIB. If PQ gateway routing differs, a capture from both buses is required.
- If the real MIB sends any unsolicited `0x7DD` during the short F197 suppression window, that frame is suppressed too.
- For bench testing only; both buses must be correctly terminated and the MQB 5F must be powered and ACKing CAN.
- Not compiled or hardware-verified; validate VCDS Advanced ID, F197, DTCs, measuring values and clear-fault operations one at a time.

## Smoke test
1. Bench setup, original PQ radio disconnected. Connect CAN interfaces correctly.
2. Boot and run `diagbridge status`; verify `bridge=1 spoofF197=1`.
3. With VCDS, address 5F. Verify DID F197 is spoofed.
4. Read an **unspoofed** DID or ECU identification and verify the real response returns. Observe forwarding counters.
5. `diagspoof off` and repeat F197 to verify the real MIB identity returns; then switch it back on.

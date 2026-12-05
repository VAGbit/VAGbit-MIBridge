# MIBridge

**Bridging generations of VAG electronics.**

MIBridge is an **experimental ESP32-S3 dual-CAN gateway, infotainment emulator and reverse-engineering project** in the **VAGbit** product line. Its current purpose is to integrate an MQB-based **Volkswagen MIB2 / address 5F** into a **PQ25 vehicle such as a Volkswagen Polo 6R**, translating vehicle signals and recreating the services the original PQ radio and MQB gateway would normally provide.

> **Current development build:** `mibridge-t2can-0.5.9.65` (5 December 2026). **Release comparison baseline:** `v0.5.9.38`. This README combines historical CAN research with reported development and vehicle-test results. The latest firmware source has not been independently diffed or compiled for this documentation update. Historical pin assignments, payloads, commands and timings are retained as reference material, not guaranteed current-build specifications. This is not a production-ready release.

## Contents

- [At a glance](#at-a-glance)
- [Release highlights: v0.5.9.38 to v0.5.9.65](#release-highlights-v05938-to-v05965)
- [PQ Phone integration and Recent Calls](#pq-phone-integration-and-recent-calls)
- [Architecture and hardware](#architecture-and-hardware)
- [Current feature matrix](#current-feature-matrix)
- [PQ25 CAN research and mappings](#pq25-can-research-and-mappings)
- [MQB CAN emulation and signals](#mqb-can-emulation-and-signals)
- [PQ radio / MFA BAP reverse engineering](#pq-radio--mfa-bap-reverse-engineering)
- [MIB2 BAP and text decoding](#mib2-bap-and-text-decoding)
- [Outside temperature investigation](#outside-temperature-investigation)
- [Serial commands and logging](#serial-commands-and-logging)
- [Firmware lifecycle and standalone operation](#firmware-lifecycle-and-standalone-operation)
- [Known problems and next experiments](#known-problems-and-next-experiments)
- [Logs and reproducible research](#logs-and-reproducible-research)
- [Building and safety](#building-and-safety)
- [Roadmap, contributing and license](#roadmap-contributing-and-license)

## At a glance

### Confidence labels

| Label | Meaning |
|---|---|
| **Observed** | Directly present in one or more recorded vehicle CAN captures. |
| **Decoded** | Interpreted successfully from traffic; may not have been used to drive a display. |
| **Implemented** | Code path exists in the referenced firmware; runtime effect still needs separate verification. |
| **Bench-tested** | A connected module or cluster exhibited the described behavior. |
| **Experimental** | Plausible mapping or emulator response; not validated end-to-end. |
| **Planned** | Proposed feature, not currently implemented in the referenced firmware. |

### Current project milestone

The PQ Phone menu is available on the Polo 6R MFA with an MQB MIB2 head unit. Live connected-phone information, Bluetooth icon display, call notifications and active call duration have been developed. Ending a call using the steering-wheel OK button was reported working. MQB recent-call retrieval was successfully demonstrated during development on 4 December 2026.

**v0.5.9.65 is relatively stable, but not fully validated:** the MFA can temporarily return to standard trip data during Phone menu navigation or while the Phone screen is idle. The Recent Calls screen can be reached, but reliable scrolling remains unresolved.

### Historical project milestone

**The Polo 6R MFA Radio/Media menu reappeared with v0.5.6.1 standalone PQ transmission enabled.** However, it remained stuck showing **“Volkswagen Navigatie”**, the apparent radio-startup placeholder, instead of live media title/source. v0.5.7 adds three captured BAP-config responses to investigate that missing session state; its effect on the MFA has **not yet been reported**.

**MQB-side MIB2 outside-temperature display remains unresolved**, even though the PQ temperature is decoded and forwarded into the `Kombi_02` frame builder.

## Release highlights: v0.5.9.38 to v0.5.9.65

| Area | Development progress since the baseline | Validation |
|---|---|---|
| PQ Phone provider | OEM-compatible menu initialization and session handling | Menu visible in vehicle tests; intermittent loss of focus remains |
| Live MQB Phone data | Connected device name and Bluetooth state forwarded to the PQ MFA | Reported working |
| Phone icons | Bluetooth glyph and battery-level research/integration | Bluetooth icon observed; battery and signal-level rendering not fully verified |
| Call display | Incoming/active call screens and active call duration | Reported working during development |
| Call control | Steering-wheel OK handling and MQB call-control integration | Hangup confirmed; answering requires separate confirmation |
| Recent Calls | MQB call-history retrieval and dedicated PQ MFA list view | Retrieval demonstrated; screen accessible |
| List navigation | UP/DOWN transitions and selection/dial handling under development | Scrolling and end-to-end dial selection not validated |
| Session stability | Iterative provider, frame and focus handling changes | Temporary fallback to standard MFA data remains |

This is a development-history comparison, not a byte-for-byte Git diff. Exact introduction revisions and current implementation details require source verification.

## PQ Phone integration and Recent Calls

MIBridge acts as a PQ-side Phone provider for the instrument cluster while consuming Phone data from the actual MQB MIB2. The goal is OEM-style interaction without the original PQ telephone module or radio acting as a competing provider.

```text
MQB MIB2 Phone service <--> MIBridge <--> PQ instrument cluster / MFA
                                  ^
                                  |
                           MFSW user input
```

### Phone screen

- Display the connected Bluetooth device name rather than a fixed bridge label.
- Show Bluetooth connection information; the cluster Bluetooth glyph used in development is Unicode `U+F7FE` (UTF-8 `EF 9F BE`).
- Support incoming and active call information, caller/contact data and elapsed call duration.
- Handle steering-wheel OK for call control; hangup has been demonstrated. Answering remains to be verified independently.
- Battery level and network signal display are development targets; do not assume every icon or level is validated on every cluster.

### Recent Calls screen

The intended interface uses DOWN from the main Phone screen to enter a larger call-history view without the main screen's status icons. UP/DOWN should navigate call records and OK should dial the selected number. Returning to the main Phone screen must preserve the provider session.

MQB recent-call retrieval has been demonstrated. The development approach uses BAP array requests and segmented response decoding. The exact supported function IDs, array layout, record limits, refresh intervals and dial payloads must be verified against the current firmware and source captures before publishing them as protocol specifications.

### Current stability investigation

The latest reported v0.5.9.65 behavior includes intermittent fallback to normal MFA trip data, both during menu transitions and while remaining on the Phone screen. The Phone menu subsequently becomes available again. This suggests a possible provider availability, timeout, message acceptance or focus/state synchronization issue; it does not establish a root cause.

Next experiment: capture complete bidirectional PQ Phone traffic during a stable idle period, the fallback event and recovery. Compare heartbeat/status cadence, configuration and function-list requests, frame acknowledgments, focus transitions and segmented transport against the original OEM provider. Correlate with CAN TX errors and queue latency. The [BAP_RE repository](https://github.com/MIGINC/BAP_RE) is a useful research reference, but platform and function-version compatibility must be established before applying its definitions.

## Architecture and hardware

```text
      VW Polo 6R / PQ25                 MQB MIB2 / 5F head unit
      100 kbit/s infotainment CAN       500 kbit/s infotainment CAN (bench)
      low-speed fault-tolerant          high-speed ISO 11898-2
                   |                         ^
                   v                         |
           +----------------------------------------+
           |           VAGbit MIBridge              |
           | ESP32-S3 / LILYGO T-2CAN V1.0          |
           |                                        |
           | CAN-A: MCP2515 SPI + suitable LSFT     |
           | CAN-B: internal TWAI + HS transceiver  |
           |                                        |
           | - PQ RX + selected PQ TX               |
           | - MQB gateway/state frames             |
           | - PQ / MQB BAP decoders and providers  |
           | - USB serial diagnostics (optional)    |
           +----------------------------------------+
```

### Reference pin assignment (v0.5.7 firmware)

| Interface | Signal | ESP32-S3 GPIO | Status |
|---|---|---:|---|
| MQB internal TWAI / CAN-B | TX | **7** | Code configuration |
| MQB internal TWAI / CAN-B | RX | **6** | Code configuration |
| PQ MCP2515 / CAN-A | CS | **10** | Code configuration |
| PQ MCP2515 / CAN-A | SCK | **12** | Code configuration |
| PQ MCP2515 / CAN-A | MOSI | **11** | Code configuration |
| PQ MCP2515 / CAN-A | MISO | **13** | Code configuration |
| PQ MCP2515 / CAN-A | RESET | **9** | Code configuration |
| PQ MCP2515 | Oscillator | **16 MHz** | Code assumption |

**Do not copy GPIO values from older ESP32/T-2CAN revisions.** Older VAGbit logger builds used GPIO17/18; the historical MIBridge v0.5.7 reference targets GPIO7/6 for internal TWAI. CAN controller logic and physical-layer compatibility are separate: an SN65HVD230/MCP2551 high-speed transceiver must **not** be wired directly to a VW 100 kbit/s fault-tolerant PQ infotainment bus. Use a suitable TJA1054/TJA1055 interface or a properly verified LSFT-to-HS adapter. An external CANbridge-1054B was investigated as an adapter; its successful use is not documented here as validated.

### CAN buses

| Bus | Typical bitrate | VAGbit endpoint | Scope |
|---|---:|---|---|
| PQ25 powertrain | 500 kbit/s | Separate logger / experimental connection | Engine-related reverse engineering, **not** the primary MIBridge PQ interface |
| PQ25 infotainment/comfort | **100 kbit/s** | CAN-A / MCP2515 | Ignition, illumination, steering buttons, clock, temperature and radio/MFA BAP |
| MQB infotainment | **500 kbit/s** in reference bench | CAN-B / TWAI | MIB2 wake/sleep, vehicle state, BAP decoding and generated gateway/cluster frames |

## Current feature matrix

Historical non-Phone results below are retained from v0.5.7 research; they have not been revalidated on v0.5.9.65. Phone rows reflect the latest reported development tests.

| Capability | Status | Evidence / limitation |
|---|---|---|
| Basic MIB2 startup and vehicle network emulation | **Bench-tested, partial** | 5F boots and several decoded MQB functions are present |
| PQ ignition `0x470` → MQB ignition lifecycle | **Implemented; logs observed** | Debounced five consecutive frames; terminal state toggles gateway simulation |
| Ignition-off grace / MIB shutdown | **Implemented; logs observed** | Terminal 15 falls, short network-management grace then TX stops |
| PQ lighting / dimming → MQB `Dimmung_01` | **Implemented; bench-observed** | Day/night and separate display/button brightness handling |
| PQ steering wheel → MIB2 | **Implemented; some actions observed** | Volume and track button mapping; not every MFA control mapped |
| PQ clock `0x65D` → MQB clock | **Implemented; decoded** | Hours/minutes/seconds extracted and used by emulated clock |
| PQ temperature `0x527` decoded | **Decoded and implemented** | Raw index 5 maps to degrees C; received ~16.5–17.0 C in October bench log |
| MIB2 outside temperature visible | **Not working** | Generated `Kombi_02` `0x6B7` not yet accepted/displayed by MIB2 |
| MQB radio/media decoding | **Decoded; tested through Serial** | Station, frequency, preset, media text/context |
| MQB phone decoding | **Decoded; vehicle-tested in part** | Live phone name, call state and call information |
| PQ MFA Phone menu | **Vehicle-tested, partial** | Available; intermittent fallback to trip data |
| Bluetooth icon | **Vehicle-tested** | OEM-style glyph observed |
| Battery / network indicators | **Experimental / partial** | Full level mapping and display acceptance require verification |
| Active call duration | **Reported working** | Call timer displayed in development tests |
| MFSW call control | **Partial** | OK-to-hangup demonstrated; answering not independently confirmed |
| MQB recent-call retrieval | **Reported working** | Call-history data recovered during development |
| PQ MFA Recent Calls list | **Partial** | Screen accessible; reliable scrolling and dialing unresolved |
| MQB navigation decoding | **Decoded; tested through Serial** | Road/street and route state; fields still under study |
| PQ MFA Radio/Media menu availability | **Bench-tested, partial** | Menu restored by standalone PQ TX / boot replay in v0.5.6.1 |
| Live media text on PQ MFA | **Not working yet** | MFA still shows “Volkswagen Navigatie” |
| PQ radio boot BAP replay | **Implemented; experimental** | 32 captured `0x66C` frames, non-blocking scheduler |
| PQ BAP config request replies | **Implemented in v0.5.7; untested** | Three request-specific TX replies to `0x66F`/`0x66C`/`0x67D` |
| MQB BAP BC provider | **Implemented, experimental** | BAP config/function-list/heartbeat emitted; repeated MIB requests seen |
| MFA vehicle-status / trip screens | **Incomplete** | Trip/BC mapping, function support and acceptance still under investigation |
| Climate UI | **Experimental / incomplete** | MIB2 may show “Function currently unavailable” |
| Park distance control (PDC) | **Research / planned** | Target 5QA 919 283 C; no complete working OPS integration demonstrated |
| Diagnostic / VCDS identity spoof | **Experimental** | Diagnostics response gating and identity testing; not certified |
| USB serial dependency | **No for core loop** | CAN continues without attached monitor; serial controls/logs optional |
| Wi-Fi, Web UI, OTA | **Disabled in historical Developer COM build** | Old code/comments may still mention networking; follow the active `setup()` implementation |

## PQ25 CAN research and mappings

**CAN ID values below are hexadecimal. Byte offsets use zero-based indices** (byte 0 is the first payload byte). A CAN frame observed on the vehicle is not automatically suitable for direct transmission by an emulator.

| ID | Source / role in captures | Decoding / handling | Confidence |
|---|---|---|---|
| `0x470` | PQ ignition + illumination state | **Byte 0 bit 7** used as ignition candidate; **byte 2** used for dimming. Debounce 5 matching messages. | Implemented, correlated with ignition |
| `0x527` | PQ instrument/temperature-related status | **Byte 5**, temperature `T = (raw − 100) / 2` °C. `0x85` = 16.5 °C, `0x86` = 17.0 °C. | Decoded / implemented |
| `0x5C1` | PQ multifunction steering wheel | Byte 0 button code, byte 2 = `0x01` press. Deduplicates held button. | Decoded / implemented |
| `0x65D` | PQ date/time | Time fields decoded with packed little-endian bit extraction: hour bits 44–48, minute 49–54, seconds 55–60; bit 63 marks stale. | Decoded / implemented |
| `0x67C` | MFA-side radio/BAP requests | `1A C2`, `1C 42`, `1C 82` and other initialization/function requests. | Observed; handlers for 3 cases |
| `0x66C` | PQ radio BAP provider | Configuration, function list, media/radio status and segmented text (including `4C 55`). | Original-radio captured; partially emulated |
| `0x66F` | PQ auxiliary BAP provider | Captured `0A C2` config and `4A C1` segmented function list; other media/phone-related traffic under investigation. | Observed; 1 response emulated |
| `0x67D` | PQ additional BAP traffic | Captured `0C 82` config, `4C 81` segmented function list; **not simply a generic request channel**. | Observed; 1 response emulated |
| `0x672` | Separate PQ BAP-like dialogue | Observed `36 82`, `36 83`, `36 84`, `36 8F` messages; identity/role unproven. | Raw observed only |
| `0x6DA` | Separate PQ BAP-like dialogue | Observed `32 82` and `42 82` configuration-like data. | Raw observed only |

### Ignition `0x470` (reference traces)

```text
Ignition ON / vehicle awake:  0x470 C0 00 5E 5E 10 00 00 1F
Ignition OFF transition:     0x470 40 00 00 5E 10 00 00 1F
```

The **high bit in byte 0** is the implemented terminal-15 candidate. The firmware waits for five matching samples before changing state. If `0x470` disappears, the firmware holds the last state and marks ignition unknown; absence alone is not proof of ignition OFF. Additional terminal, accessory and lighting bits require further validation.

### PQ illumination

Observed `0x470` changes include byte 2 (`0x5E` to `0x00`) around illumination changes. The code supports separately adjustable **display brightness** (`58xd`) and **button backlighting** (`58xs`) and preserves dimming during the shutdown sequence. Wheel calibration in the current code uses recorded PQ raw endpoints **20–94** with configurable display/button output limits. This is a calibration, not a universal specification for every PQ variant.

### Steering-wheel key map

| PQ `0x5C1` byte 0 | MIBridge action | Current MQB command code |
|---|---|---|
| `0x06` | Volume up | `MFSW_VOLUME_UP` |
| `0x07` | Volume down | `MFSW_VOLUME_DOWN` |
| `0x02` | Next track | `MFSW_NEXT` |
| `0x03` | Previous track | `MFSW_PREVIOUS` |
| `0x2A` | Voice | `MFSW_VOICE` |

An active press is accepted only if byte 2 is `0x01`; repeated identical pressed frames are suppressed. Logs confirmed volume-up forwarding and corresponding MIB2 volume changes. This historical mapping does not include the newer Phone/MFA navigation handling; exact newer key codes require current-source verification.

## MQB CAN emulation and signals

The ESP32 sends multiple scheduled vehicle/network messages to make address 5F behave as if installed on an MQB vehicle. These are generated **CAN states**, not necessarily exact OEM recordings from a particular model/year.

| ID | DBC / working name | Role in MIBridge | Notes |
|---|---|---|---|
| `0x30B` | `Kombi_01` | Cluster state, speed and parking-brake-related data | Scheduled in firmware (nominal 50 ms) |
| `0x6B7` | `Kombi_02` | Fuel content and filtered outside temperature | Scheduled in firmware (nominal 1000 ms) |
| `0x5F0` | `Dimmung_01` | Backlighting, dimming and day/night-related data | Emulated; verify bus output |
| `0x3C0` | Cluster/vehicle terminal state (firmware mapping) | Vehicle-state simulation | TX startup errors appeared in a test log |
| `0x5BF` | MFSW format used by current MQB build | Simulated steering-wheel button events | Mapped PQ presses; TX startup errors appeared |
| `0x121`, `0x3DC`, `0x30B`, `0x3DA`, `0x3DB`, `0x3EA`, `0x663`, `0x3D5`, `0x3BE`, `0x107` | Additional generated frames | Various MQB vehicle/status/diagnostic-related scheduler traffic | Specific signal assignment requires inspecting each encoder / DBC; **do not treat this row as a decoded signal map** |
| `0x1B000010` | Extended 29-bit CAN frame | Network / extended vehicle simulation | Distinct from an 11-bit identifier |

**Why TX diagnostics matter:** an earlier v0.5.6.1 Serial trace contained errors for several MQB IDs immediately after ignition ON. Those errors prove that transmit attempts failed at that moment, **not** that every later frame failed. The MIB2 temperature problem should be debugged with an independent MQB RX logger and bus/queue/error counters.

### MQB Kombi_02 `0x6B7` — outside temperature

From the DBC mapping used in this project, byte 7 contains the filtered outside-temperature raw value:

```text
outside_temp_C = (data[7] * 0.5) - 50.0
raw = round((outside_temp_C + 50.0) * 2.0)
```

Examples: `0x7B` = 11.5 °C; `0x7C` = 12.0 °C; `0x81` = 14.5 °C; `0x85` = 16.5 °C; `0x86` = 17.0 °C; `0x8C` = 20.0 °C.

The 2026-10-27 Polo 6C `.mqblog` captured **117 identical** `0x6B7` frames:

```text
0x6B7  3C 49 A3 CE 02 1C 00 7C
```

The car was reported to show **11.5 °C** at the time, while the captured byte decodes to **12.0 °C**. A display filter / lag / rounding effect is possible but **not proven**. Captured byte 6 was `0x00`. Previous firmware had set its bit 7 to 1; v0.5.6+ matches the captured bit value of 0 as a test. **The Q-bit/validity semantics have not been proven from this single temperature state.**

## PQ radio / MFA BAP reverse engineering

### The four crucial CAN IDs

```text
MFA / cluster requests                  PQ original radio/provider responses
0x67C  -->  1A C2                  -->    0x66F  0A C2 ...
0x67C  -->  1C 42                  -->    0x66C  0C 42 ...
0x67C  -->  1C 82                  -->    0x67D  0C 82 ...

Additional OEM function-list traffic exists on 0x66F, 0x66C and 0x67D.
```

**CAUTION:** `0x67D` carries provider-like replies in the captured startup sequence. Source/destination labels depend on BAP service; don't assume every frame on one ID travels exclusively from the MFA to the radio.

### Exact OEM configuration payloads and experimental v0.5.7 replies

| MFA request on `0x67C` | Original-radio response CAN ID | Original response bytes | v0.5.7 |
|---|---|---|---|
| `1A C2` | `0x66F` | `0A C2 03 00 2B 00 03 01` | Implemented response |
| `1C 42` | `0x66C` | `0C 42 03 00 31 00 03 01` | Implemented response |
| `1C 82` | `0x67D` | `0C 82 03 00 32 00 03 00` | Implemented response |

From the original radio trace `20261026-130141`:

```text
20.293  67C  1C 42
20.315  66C  0C 42 03 00 31 00 03 01
20.311  67C  1A C1
20.331  67C  1C 81
20.344  66C  80 3E 4C 41 03 00 31 00  ... function-list fragment start
20.345  66F  80 2C 4A C1 03 00 2B 00  ... other provider list
20.354  67D  A0 3F 4C 81 03 00 32 00  ... other function-list start
```

These are **chronological correlations**; request latency does not by itself prove every segment belongs to one specific request when several BAP conversations overlap.

From the original radio trace `20261026-131346`, the MFA requests `1A C2`, `1C 42` and `1C 82` in sequence, and matching config payloads appear on `0x66F`/`0x66C`/`0x67D` shortly afterwards.

### New MFA polling trace — 27 October 2026

During the test without complete BAP request handling, `0x67C` repeated:

```text
344747  67C  1A C2
344847  67C  1C 82
345247  67C  1A C2
345347  67C  1C 82
345747  67C  1A C2
345847  67C  1C 82
```

Additional `1C 42` bursts occurred after ignition transitions, including a period where the three requests are approximately 50 ms apart. This regularity is consistent with a polling/retry or initialization cycle; it does **not** by itself identify a missing heartbeat. It is now possible to test the three response handlers against this sequence.

### Startup replay, function list and media text

The v0.5.7 firmware retains the captured **32-frame replay on CAN `0x66C`**. It includes:

| Captured packet prefix | Meaning / research status |
|---|---|
| `0C 42 ...` | Configuration response; correlated with `1C 42` |
| `80 2D 4C 41 ...` followed by `C0..C5` | Segmented function list / capabilities, not completely decoded |
| `3C 42 ...` | Additional config/status form |
| `3C 44 0A` | Heartbeat-related config/status, repeated periodically in current firmware |
| `3C 4E`, `3C 4F`, `3C 50`, `4C 4E..54`, `4C 58`, `4C 5A`, `4C 5C`, `4C 5D` | Captured function/status messages; exact business meanings not fully verified |
| `80 06 4C 55 ...` | Media-info function, initial/default payload |
| `90 05 3C 56 ...` | Radio/source-related function |

**Transport framing:** the OEM logs contain segmented starts in both `0x80...`/`0xC0...` and `0x90...`/`0xD0...` families; other `0xA0`/`0xE0` families are also present. Do not interpret the very first transport byte as the BAP function byte. The raw media function `4C 55` can contain multiple length-marked ASCII text fields; in the firmware, three strings (artist, title, tentative third field) are assembled with a trailer and fragmented on `0x66C`. The field ordering and trailing bytes are **not yet proven equivalent to every OEM radio mode**.

An example original `0x66C` media message:

```text
90 23 4C 55 0B 46 72 65
D0 71 75 65 6E 63 65 72
D1 7A 09 54 68 65 20 4E
D2 69 67 68 74 09 54 68
D3 65 20 4E 69 67 68 74
```

A reassembler must concatenate fragment data first and only then decode field lengths and text; `D0..D3` are transport sequence bytes rather than characters.

### v0.5.7 request handler mechanics

The new response handler is **enabled at startup**, sees incoming `0x67C` requests, and queues a response for approximately **12 ms later**. It suppresses repeats of the same request within **250 ms**, waits until the 32-frame replay or a segmented media transfer has completed, and uses the regular `sendPqFrame()` output path. A successful TX is available in `pqbap on` trace. `pqbapreply off` disables this experimental functionality for A/B testing; `pqbapreply on` restores it. **No automatic reply to `1A C1` / `1C 41` / `1C 81` has been added yet.**

## MIB2 BAP and text decoding

On the MQB side, MIBridge listens to the actual 5F traffic and reconstructs selected text fields. This is a **decoder** rather than proof that data can be injected into the factory MFA.

| Area | Data recovered from real logs | Validation |
|---|---|---|
| **RADIO** | FM station name, frequency, preset/index, contextual function `0x56`, longer radio text | Serial output observed (e.g. `1LIVE`, `106.7 MHz`) |
| **MEDIA** | Track/title/artist text and source context in supported cases | Multi-frame data decoded; PQ display TX unresolved |
| **PHONE** | Telephone call state (`0x16`), transitions (`0x19`), caller/contact ASCII, idle/active | Serial output observed, including connected phone label |
| **NAVI** | Road/street text, route state (`0x95`), state/reset (`0x91`), destination-area fields in earlier research | Serial output observed; full routing semantics not proven |
| **BC_MFA / trip** | `0x27` BAP config, function list, heartbeat; `0x0F` research captures | Provider implemented experimentally; complete vehicle status unavailable |
| **Climate** | Startup/menu BAP traffic partly recognized | Screen may still report unavailable |
| **PDC** | Reverse-related signals, module 5QA 919 283 C target | No completed message mapping to live OPS yet |

### Representative decoded Serial output

```text
[RADIO] Station: 1LIVE
[RADIO] Frequency: 106.7 MHz
[RADIO] Text: "106.7 " | "1LIVE"
[PHONE] Call state 0x16 = 0x00
[PHONE] Call state idle
[PHONE/TEXT] "S22 van Albert_jan"
[NAVI] Route state 0x95 = 0x00
[NAVI] Route guidance appears stopped
[NAVI] Road/street text update
```

The development decoder has also reconstructed ASCII strings such as phone number/contact and navigation street/city/postal code from other sessions; the exact CAN transport segmentation and field identifiers should be cross-referenced with the specific source logs before publishing a normative DBC mapping.

### BC_MFA and trip computer

Research includes **LSG `0x0F` BC_MFA** and a legacy/emulated **`0x27` provider**. The MIB2 has repeatedly requested `0x27` BAP config via `19 C2`; the ESP32 emitted `39 C2 03 00 27 00 03 03`, `39 C4 0A` and a function list. Seeing TX and the request in the log is not equivalent to a complete functional trip computer.

The intended display domains include since start, since refuel, long-term, average/instant consumption, range, trip time, distance, average speed, fuel quantity and total mileage. **These are target fields, not all confirmed working signals.** No fully validated trip data CAN-ID/payload table is claimed.

## Outside temperature investigation

1. **PQ RX works:** `0x527` byte 5 is decoded, e.g. `0x86` → **17.0 °C**, `0x85` → **16.5 °C**. The state is stored in `benchData.outsideTemperatureC` and the regular MQB `0x6B7` encoder uses it. No USB session is required to update that variable.
2. **MQB `0x6B7` is generated:** in the current code `Kombi_02` runs approximately every **1000 ms**, with CAN data byte 7 encoding the temperature.
3. **A real Polo 6C reference exists:** `3C 49 A3 CE 02 1C 00 7C` was captured repeatedly while the displayed outside temperature was reported as 11.5 °C. The decoded byte is 12.0 °C, so the discrepancy is unresolved.
4. **The MIB2 still does not show temperature:** no independent confirmation yet that the MIB receives and accepts the generated entire frame in the real installation. Check physical bus TX, scheduling, validity bits, cluster/gateway prerequisites, and 5F adaptations rather than blindly changing byte 7.
5. **Timeout:** PQ freshness threshold in the sketch is **5000 ms**; check `pqtemp status` for received count, raw value, age and freshness.

## Serial commands and logging

### Phone development commands

The following commands were used during the Phone development sequence. Availability, defaults and syntax in v0.5.9.65 should be checked with `help`.

| Command | Purpose |
|---|---|
| `pqphone ui legacy` | Select legacy PQ Phone UI behavior |
| `pqphone oem on` | Enable OEM Phone provider behavior |
| `pqphone icons on` | Enable Phone icon handling |
| `mqblive on` | Enable live MQB data integration |
| `pqphone calls demo incoming` | Simulate incoming call display |
| `pqphone calls demo active` | Simulate active call display |
| `pqphone calls demo end` | Simulate call end |
| `pqphone calls demo off` | Disable call demo mode |

### Historical general commands

**921600 baud** on the development USB serial port. Commands are for testing/diagnostics; the core CAN loop does **not** wait for Serial Monitor to open.

| Command | Purpose |
|---|---|
| `pqmonitor all` | Log all *received* standard PQ frames as `PQCSV` |
| `pqmonitor changes` | Log only changed received payloads |
| `pqmonitor filter <hexid>` | Restrict PQ RX monitoring to one 11-bit CAN ID |
| `pqmonitor filter off` | Clear filter |
| `pqmonitor off` | Stop raw PQ stream |
| `pqbap on` / `pqbap off` | Enable/disable BAP RX/TX trace for `0x66C/66F/67C/67D` |
| `pqbap status` | BAP trace statistics and most recent request |
| `pqbapreply on` / `off` / `status` | Experimental 3-request config reply state and counters |
| `pqradio on` / `off` / `replay` / `status` | Radio replay control, trigger and statistics |
| `pqmedia on` / `off` / `status` | PQ media text transport and counts |
| `pqtx on` / `off` | Enable/disable PQ transmission via MCP2515 |
| `pqtemp on` / `off` / `status` | Follow PQ outside temperature and inspect last raw value |
| `pqdimlog on` / `off` | Detailed changes in PQ `0x470` dimming data |
| `simulategateway on` / `off` | Override MQB gateway emulation (test only) |
| `canstats` / `state` / `messages` | CAN/runtime counters, vehicle and scheduler information |
| `monitor all` / `rx` / `tx` / `diag` / `off` | MQB-side monitoring modes (implementation-dependent) |
| `bcprov on` / `off` | Experimental MQB BC provider |
| `bap0f on` / `off` / `status` | Experimental Polo 6C `0x0F` observations |
| `diagspoof on` / `off` | Diagnostic emulation toggle |
| `help` | In-firmware command list |

**Important distinction:** `pqmonitor all` monitors MCP2515 **RX** traffic and does **not** guarantee echo of locally transmitted `0x66C/66F/67D` frames. Use `pqbap on` for instrumented TX calls, and an independent second CAN logger to prove the wire-level TX was seen. Extensive logging itself may interfere with real-time processing and overflow serial buffers; keep long stress captures brief or use filtered IDs.

Example records:

```text
PQCSV,344747,67C,2,1A C2
PQBAP,344747,RX,67C,2,1A C2,SHORT,bap=1A,fn=C2
PQBAP,344759,TX,66F,8,0A C2 03 00 2B 00 03 01,SHORT,bap=0A,fn=C2
```

The last line is an **expected example of the new v0.5.7 trace**, not a confirmed captured v0.5.7 test result.

## Firmware lifecycle and standalone operation

### Evolution

| Revision | Milestone |
|---|---|
| v0.5.3 | Basic PQ radio replay / MQB emulation research; several PQ TX features disabled until serial activation |
| v0.5.4 | Captured 32-frame PQ radio startup replay and first media transport experiment |
| v0.5.5 | Live PQ `0x527` temperature input and four-ID BAP diagnostics |
| v0.5.6 | Standalone automatic PQ CAN normal-mode TX, radio replay and non-blocking fragment scheduler |
| v0.5.6.1 | Fixed declaration-order compilation error for queued media state; **MFA media menu reappeared** in user test |
| v0.5.7 | Added dynamic replies to `1A C2`, `1C 42`, `1C 82`, with rate limiting, TX queue and trace; historical test outcome pending |
| v0.5.9.38 | Baseline for the current Phone integration release comparison |
| v0.5.9.39–0.5.9.64 | Iterative Phone provider recovery, live device data, icons, call display/control and Recent Calls development |
| **v0.5.9.65** | Current development reference; Phone and Recent Calls screens accessible, with remaining MFA session/navigation instability |

### Runtime properties (historical v0.5.7 reference)

- On reference hardware, MCP2515 CAN-A starts in **normal TX mode**, and PQ media and radio replay features are **enabled by default**.
- MQB CAN-B uses ESP32-S3 internal TWAI and starts independently of an attached USB terminal.
- Incoming PQ `0x470` frames govern gateway ignition state; on shutdown, the firmware stops simulated MQB transmissions after its grace sequence.
- PQ boot replay and media transport are **non-blocking scheduled operations** rather than long chains of `delay()` calls.
- BAP config replies are queued and delayed until the radio boot replay or media segmentation is not active.
- Debug printing still occurs in a few event paths; unconditional serial prints should be minimized in later real-time hardening. Serial attachment is **not** a functional prerequisite.
- The historical Developer COM build explicitly reports **Wi-Fi/WebUI/OTA disabled**. Legacy source comments may say otherwise; running initialization code is authoritative.

## Known problems and next experiments

| Priority | Symptom | Evidence | Next concrete check |
|---|---|---|---|
| **High** | Phone menu disappears temporarily / MFA returns to trip data | Reported on v0.5.9.65 during navigation and idle | Correlate full PQ Phone RX/TX with provider availability, heartbeat, ACK, focus and scheduler timing |
| **High** | Recent Calls scrolling not reliable | List screen reachable but records cannot be reliably scrolled | Compare OEM list navigation and frame/focus behavior; validate selection and dialing separately |
| Medium | Button backlighting may remain on after ignition OFF | Reported during recent development | Verify shutdown illumination state and timing |
| **High (historical)** | MFA says “Volkswagen Navigatie” instead of track | Menu visible with v0.5.6.1; original OEM radio BAP request/reply captures available | Test v0.5.7 `pqbapreply on` vs `off`, record `0x67C` and response TX timings |
| **High** | No outside temperature on MIB2 | PQ `0x527` decoded; `0x6B7` builder present | Capture MQB `0x6B7` on wire via a second interface, compare all 8 bytes, verify 5F coding |
| **High** | Some MQB CAN TX failures on ignition ON | Serial trace shows intermittent failed frames at gateway startup | Record controller state, TX error counter, retry patterns, bus termination and scheduler load |
| Medium | Radio/phone/navi BAP incomplete | Multiple function lists / BAP service channels observed | Stateful request/response scheduler, reassemble message families and map service capabilities |
| Medium | PQ media field format tentative | OEM `4C 55` messages vary and can use different segmented transport families | Reassemble complete OEM transfers and compare bytes to emulator output |
| Medium | MIB2 Vehicle Status / BC incomplete | `0x27` repeated config requests; `0x0F` still researched | Validate provider LSG identity, function list and data types |
| Medium | Climate menu says unavailable | Climate-related BAP not complete | Record working BCM/HVAC/5F baseline and response chain |
| Later | OEM PDC/OPS | Target module `5QA 919 283 C` identified | Capture reverse / PDC module / MIB exchange |

## Logs and reproducible research

Important study material (file names as captured; these are not automatically distributed with this README):

Recent Phone development traces include `20261204-204604` (successful recent-call retrieval milestone), `20261204-205811` (MFA scrolling issue), and `20261205-082331` / `20261205-083428` (menu fallback and stability investigation). These references identify prior development sessions; raw traces were not independently reanalyzed for this README update.

| File / set | Purpose |
|---|---|
| `20261026-130141` original PQ radio log | Radio/MFA BAP startup, configs and function list |
| `20261026-131346` original PQ radio log | Grouped requests `1A C2`, `1C 42`, `1C 82` and provider answers |
| `20261027-161517` v0.5.6.1 Serial log | Standalone TX, PQ temperature, MQB radio/phone/navigation decoded data, CAN TX errors |
| `20261027-162019` PQ all-frames log | Contact-cycle MFA request frequency and shutdown behavior |
| `session_415048400(1).mqblog` | Real Polo 6C MQB data, including `0x6B7` outside-temperature reference |
| `vw_mqb.dbc` | MQB signal database reference; check version and signal definitions |
| VAGbit PQ mapping workbooks/log-analyses | Further candidates that must be marked as observed vs validated before use |

For every new contribution include: vehicle, model year, platform (PQ25/PQ35/MQB), gateway, radio/5F part number and software version, capture location, bus bitrate, direction if known, start/stop states, actions performed and expected displayed result. **Do not share raw VINs, phone numbers or personal contact information in public recordings.**

## Building and safety

### Build

Use Arduino IDE or PlatformIO with the appropriate **ESP32-S3** board configuration, ESP32 Arduino Core, TWAI support and the required MCP2515/CAN libraries for your current sketch. This documentation update **does not assert a successful local toolchain compile or hardware qualification of v0.5.9.65**. Verify the current sketch against the historical GPIO map above, actual board revision, MCP2515 clock, CAN-A physical transceiver and MQB bus termination.

### Safety

This is an **experimental CAN transmitter**. It is set to transmit PQ BAP messages automatically on startup. Use a bench harness or a carefully controlled stationary vehicle with the **original radio disconnected**; never allow two providers to transmit the same radio/BAP IDs. Do not connect HS-only transceivers to LSFT wiring. Do not test experimental vehicle-signal injection while driving. Avoid interacting with safety-critical ECUs and verify power, fusing and ground reference before applying 12 V.

## Roadmap, contributing and license

1. Stabilize the PQ Phone provider session and eliminate unexpected MFA fallback during idle and navigation.
2. Complete Recent Calls scrolling, selection and dialing; validate answer/hangup and icon state transitions.
3. Capture TX and RX simultaneously and validate historical BAP config answers against the real MFA display.
4. Implement accurate BAP initialization state, function lists, requests and segmented media status for the PQ cluster.
5. Make live outside temperature appear on MIB2, validated by a full 8-byte reference comparison.
6. Complete BC_MFA / Wagenstatus signal maps (trip, since start/refuel/long term, fuel/range/status).
7. Improve climate and PDC integrations with real OEM traces.
8. Harden diagnostics and CAN scheduling; support multiple PQ25/PQ35 vehicle variants and configurable translation maps.
9. Evolve VAGbit configuration tooling and controlled firmware update processes.

MIBridge is developed independently as part of **VAGbit**. It is **not affiliated with Volkswagen AG, Audi AG, SEAT/CUPRA or Škoda Auto**. All respective trademarks belong to their owners. **No license is granted by default** unless the repository contains an explicit license file. Use of the experimental firmware remains at the operator's risk.

---

**VAGbit MIBridge** · *Bridging generations of VAG electronics.*

# MIBridge

**MIBridge** is an ESP32-based CAN bridge and emulator designed to integrate newer Volkswagen Group MQB infotainment systems into older PQ-platform vehicles.

The project focuses on making MQB MIB units behave as naturally as possible in vehicles such as the Volkswagen Polo 6R, while preserving access to vehicle diagnostics and translating or emulating data that is normally provided by an MQB gateway.

MIBridge is developed as part of the **VAGbit** product line.

---

## Overview

Modern MQB infotainment systems expect a vehicle network that differs significantly from older PQ25 and PQ35 vehicles.

Simply connecting an MQB MIB head unit to a PQ infotainment CAN bus is therefore not enough. The radio may boot, but many functions remain unavailable because expected CAN messages, gateway states and BAP services are missing.

MIBridge acts as an interface between these two environments.

```text
PQ Vehicle CAN
     |
     |
     v
+-------------+
|             |
|   MIBridge  |
|             |
+-------------+
     |
     |
     v
MQB Infotainment CAN
     |
     v
    MIB
```

Depending on the hardware configuration, MIBridge can:

- Listen to PQ CAN traffic
- Translate selected PQ messages into MQB-compatible messages
- Generate missing MQB gateway messages
- Emulate vehicle states
- Forward selected CAN traffic
- Provide diagnostic identity spoofing
- Decode selected infotainment data
- Log raw CAN traffic for reverse engineering
- Provide experimental BAP services

---

## Project Goals

The main goal of MIBridge is to make MQB infotainment systems usable in older VAG vehicles without replacing the complete vehicle electronics architecture.

Target functionality includes:

- MIB startup and shutdown
- Ignition state
- Terminal status
- Vehicle status
- Trip computer data
- Steering wheel controls
- Radio information
- Navigation information
- Telephone information
- Climate integration
- Parking sensor integration
- Diagnostic access
- Gateway emulation
- BAP communication

Not every function is implemented yet.

---

## Supported Platforms

MIBridge is primarily being developed for:

### Vehicle platforms

- PQ25
- PQ35

Examples include:

- Volkswagen Polo 6R / 6C
- Volkswagen Golf 5 / Golf 6
- Volkswagen Scirocco
- Volkswagen Touran
- Volkswagen Caddy
- SEAT Ibiza 6J
- Skoda Fabia
- Other vehicles using compatible PQ CAN architectures

Actual compatibility depends on the vehicle gateway, infotainment CAN architecture and installed control modules.

### Infotainment

The primary development target is:

- Volkswagen MIB2
- MQB-based infotainment systems

Support for individual MIB generations and software versions may vary.

---

## Hardware

The current development platform is based around an ESP32-S3.

Development hardware includes:

- LILYGO T-2CAN
- ESP32-S3
- CAN transceivers
- Fault-tolerant CAN interface for PQ infotainment CAN
- High-speed CAN interface for MQB infotainment CAN

Some PQ infotainment networks use fault-tolerant low-speed CAN and therefore require an appropriate CAN transceiver.

A standard high-speed CAN transceiver such as an SN65HVD230 should not be connected directly to a fault-tolerant CAN network.

One possible setup is:

```text
PQ Fault-Tolerant CAN
        |
        v
     TJA1054
        |
        v
     MIBridge
        |
        v
   High-Speed CAN
        |
        v
       MIB
```

An external converter such as a TJA1054-to-standard-CAN bridge can also be used during development.

---

## CAN Architecture

A typical installation consists of two separate CAN networks.

```text
Vehicle
PQ Infotainment CAN
        |
        v
+-------------------+
|                   |
|     MIBridge      |
|                   |
|  PQ CAN     MQB   |
|    RX/TX     CAN  |
|                   |
+-------------------+
        |
        v
MQB Infotainment CAN
        |
        v
       MIB
```

MIBridge can selectively translate, generate or forward CAN frames between both buses.

The exact architecture may differ depending on the hardware revision.

---

## Current Features

### MQB Gateway Emulation

MIBridge can generate a basic set of messages normally provided by an MQB gateway.

This allows the infotainment system to detect vehicle states that would otherwise be missing.

Gateway simulation can be enabled or disabled through firmware configuration or runtime commands.

---

### Ignition / Terminal Simulation

MIBridge can emulate vehicle ignition states required by the MIB.

This includes functionality related to:

- Ignition ON
- Ignition OFF
- Terminal states
- MIB wake-up
- MIB shutdown

Correct wake and shutdown behaviour is important because an incorrect CAN state can cause the MIB to repeatedly reboot or remain partially powered.

---

### CAN Monitoring

MIBridge contains CAN monitoring functionality intended for development and reverse engineering.

Depending on firmware version, supported modes include:

- Monitor all frames
- Monitor changed frames
- Filter CAN identifiers
- Observe suspected BAP traffic
- Serial logging

The logger is used extensively while comparing PQ and MQB vehicle behaviour.

---

### Diagnostic Spoofing

Experimental diagnostic identity emulation is available.

The goal is to allow diagnostic tools such as VCDS to communicate with the MIB in configurations where the original MQB gateway is not present.

Possible spoofed information includes:

- Gateway presence
- Control module identity
- Advanced identification information
- Diagnostic responses

This functionality is still experimental.

---

### Radio Data

MIBridge can identify and decode selected radio information.

Examples include:

- FM station information
- Station names
- Infotainment state

---

### Telephone Data

Selected telephone data can be decoded from the infotainment CAN traffic.

Examples include:

```text
PHONE
THUIS
+31xxxxxxxxx
```

The decoder is still being improved to correctly reconstruct multi-frame text messages.

---

### Navigation Data

Selected navigation destination data can be decoded.

Example:

```text
NAVI

Am Bericher Holz 1
Edertal
34549
```

This functionality is primarily intended for reverse engineering and future display integration.

---

### Climate Integration

Experimental climate support is available.

Firmware configuration can include:

```cpp
#define CLIMATE_INSTALLED true
```

MIBridge can generate or emulate selected climate-related messages.

Climate integration is still under development and some MIB units may continue to display:

```text
Function currently unavailable
```

Additional CAN and BAP traffic is still being investigated.

---

## BAP Support

A major part of the MIBridge project is reverse engineering Volkswagen's BAP communication used by the infotainment system.

Current research focuses heavily on:

```text
BC_MFA
LSG 0x0F
```

This service is believed to be responsible for vehicle computer / MFA information.

Target data includes:

- Since Start
- Since Refuel
- Long Term
- Average fuel consumption
- Current fuel consumption
- Range
- Trip distance
- Trip time
- Average speed
- Fuel level
- Total distance

BAP support is currently experimental.

---

## Parking Sensors

Future versions are intended to support MQB parking sensor modules such as:

```text
5QA 919 283 C
```

Development includes investigating the CAN messages required to:

- Wake the PDC module
- Provide ignition state
- Provide reverse gear state
- Provide vehicle speed
- Display parking information on the MIB

---

## Configuration

Several features can be configured at compile time.

Example:

```cpp
#define SIMULATE_GATEWAY true
#define CLIMATE_INSTALLED true
#define ENABLE_DIAG_SPOOF true
```

The exact configuration parameters depend on the firmware version.

---

## Serial Interface

Development firmware provides a serial command interface.

Typical functionality includes:

```text
simulateGateway on
simulateGateway off

monitor all

bcprov on

diagspoof on
diagspoof off
```

Available commands may differ between firmware versions.

Serial communication is also used by the VAGbit Config Tool.

---

## VAGbit Config Tool

A Windows configuration application is being developed alongside MIBridge.

The VAGbit Config Tool is intended to provide:

- Serial connection
- Device information
- CAN configuration
- Firmware settings
- Firmware upload
- Device diagnostics
- Future CAN database management

The long-term goal is to allow CAN definitions and translation rules to be changed without manually editing the firmware.

---

## Logging

MIBridge can be used together with the VAGbit logging ecosystem.

Logs may contain:

- CAN identifier
- Timestamp
- DLC
- Payload
- Bus
- Direction
- Decoded information

Example:

```text
timestamp_ms,can_id,extended,dlc,data
123456,0x123,0,8,01 02 03 04 05 06 07 08
```

Binary `.mqblog` logging is also used in other VAGbit development tools.

---

## Development Status

MIBridge is currently an experimental development project.

Working or partially working functionality includes:

- MIB boot
- Gateway simulation
- Ignition simulation
- MIB shutdown behaviour
- CAN monitoring
- Selected radio decoding
- Selected telephone decoding
- Selected navigation decoding
- Diagnostic spoofing
- Experimental climate support
- Experimental BAP analysis

Still under development:

- Full vehicle status
- MFA / trip computer
- Complete BAP provider
- Climate control
- Parking sensors
- Steering wheel integration
- Production-ready configuration
- Automatic CAN translation database

---

## Project Structure

A typical repository structure may look like:

```text
MIBridge/
|
|-- firmware/
|   |-- MIBridge.ino
|   |-- can/
|   |-- bap/
|   |-- diagnostics/
|   `-- config/
|
|-- tools/
|   |-- VAGbit Config Tool/
|   `-- converters/
|
|-- logs/
|
|-- docs/
|   |-- CAN.md
|   |-- BAP.md
|   `-- Hardware.md
|
|-- hardware/
|
|-- LICENSE
`-- README.md
```

The actual repository layout may change while the project is being developed.

---

## Building

The firmware is currently developed for ESP32.

Typical requirements:

- Arduino IDE or PlatformIO
- ESP32 Arduino Core
- ESP32-S3 target
- TWAI / CAN support

Select the correct board and CAN GPIO configuration before compiling.

Example configuration:

```cpp
#define CAN_TX_PIN 17
#define CAN_RX_PIN 18
```

Pin assignments depend on the hardware revision and should not be copied blindly.

---

## Safety

MIBridge interacts directly with automotive CAN networks.

Incorrect CAN messages can cause unexpected behaviour in control modules.

During development:

- Use bench setups whenever possible
- Avoid testing experimental messages while driving
- Use listen-only mode during initial CAN analysis
- Verify CAN bitrate before transmitting
- Use the correct CAN transceiver for the target network
- Ensure the device cannot unintentionally flood the CAN bus

MIBridge should not be used for safety-critical vehicle functions.

---

## Disclaimer

This project is an independent research and development project.

It is not affiliated with, endorsed by, or supported by Volkswagen AG, Audi AG, SEAT, CUPRA, Skoda Auto or any other Volkswagen Group company.

All trademarks belong to their respective owners.

Use this software and hardware at your own risk.

The developers are not responsible for damage to vehicles, control modules, infotainment systems or other equipment resulting from the use of this project.

---

## Roadmap

Planned development includes:

- Stable dual-CAN hardware
- Native fault-tolerant PQ CAN interface
- Improved gateway emulation
- BC_MFA BAP provider
- Trip computer emulation
- Full vehicle status
- Climate data
- PDC integration
- Steering wheel controls
- Configurable CAN translation rules
- CAN database editor
- Firmware configuration through VAGbit Config Tool
- OTA firmware updates
- Improved diagnostic emulation

---

## Contributing

MIBridge relies heavily on CAN research.

Useful contributions include:

- MQB CAN logs
- PQ CAN logs
- BAP captures
- Known CAN identifiers
- Gateway captures
- MIB boot logs
- Trip computer captures
- Climate captures
- Parking sensor captures

When submitting CAN logs, please describe:

```text
Vehicle:
Platform:
Model year:
Gateway:
Infotainment unit:
CAN bus:
CAN bitrate:
Action performed:
```

For example:

```text
Vehicle: Volkswagen Golf 7
Platform: MQB
Model year: 2015
Infotainment: MIB2
CAN bus: Infotainment
Action: Ignition ON -> Open Vehicle Status -> Open Trip Data
```

This makes comparing captures considerably easier.

---

## VAGbit

MIBridge is developed under the **VAGbit** brand.

VAGbit focuses on electronics, CAN integration, diagnostics and custom modules for Volkswagen Group vehicles.

---

## License

License information will be added as the project matures.

Until a license is explicitly added, redistribution or commercial use of the source code should not be assumed to be permitted.

---

**MIBridge**

*Bridging generations of VAG electronics.*
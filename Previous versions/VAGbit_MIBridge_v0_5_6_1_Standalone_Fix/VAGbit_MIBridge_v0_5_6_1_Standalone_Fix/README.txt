VAGbit MIBridge v0.5.6.1 compile hotfix

Fix: moved pqMediaPending and the other PQ media queued TX variables before updatePqRadioReplay() declaration/definition.

The original v0.5.6 incorrectly declared pqMediaPending after updatePqRadioReplay(), causing a C++ undeclared identifier error.

No CAN mapping, BAP functionality, automatic PQ TX settings, or timing changed.

Rename .ino or put in a matching Arduino sketch folder as appropriate.
Firmware not hardware compiled here; no Arduino toolchain in environment.
IMPORTANT: standalone PQ TX is enabled; don't connect alongside an OEM radio transmitting identical IDs.

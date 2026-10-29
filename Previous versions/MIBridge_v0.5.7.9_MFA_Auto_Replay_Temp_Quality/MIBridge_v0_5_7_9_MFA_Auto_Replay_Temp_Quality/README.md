# VAGbit MIBridge v0.5.7.9 — MFA Auto Replay + MQB Temperature Quality Test

Experimental firmware based on the prior v0.5.7.8 version; pre-existing diagnostic bridge, ignition logic and shutdown handling retained.

## MFA PQ BAP
On each confirmed PQ ignition ON, a one-shot automatic playback of three captured OEM BAP function lists is scheduled. It waits until the existing radio boot replay and current PQ media traffic finish before sending, so segmented transfers are not mixed. IDs / start frames:

- `0x66F` audio: `80 2C 4A C1 ...`
- `0x66C` radio: `80 2D 4C 41 ...`
- `0x67D` navigation: `80 32 4C 81 ...`

All captured continuation frames are retained. Dynamic replies to actual MFA requests are preserved. This is an experimental replay and **not a confirmed music-display fix**. The existing radio boot sequence also uses `0x66C`, so follow serial TX logs to check for unexpected interactions.

Serial monitor (921600 baud):

```text
pqmonitor off
pqbap on
pqmusic status
pqmusic auto on
pqmusic auto off
pqmusic replay
pqmusic on
pqmusic off
```

The `pqmusic replay` command manually queues all three lists (requires gateway ON). `pqmusic auto` defaults ON. Turning `pqmusic off` disables replay transmission; `auto off` disables only the ignition-triggered enqueue.

## MQB outside temperature — 0x6B7
Open source `vw_mqb.dbc` identifies `KBI_Aussen_Temp_gef` as byte 7 (`raw * 0.5 - 50`) and `KBI_QBit_Aussen_Temp_gef` as byte 6 bit 7. Previous version always cleared the quality bit. This experimental firmware sets it when the PQ 0x527 measurement is recent, or clears it if stale. Quality test defaults ON.

```text
mqbtemp status
mqbtemp on
mqbtemp off
mqbtemp quality on
mqbtemp quality off
pqtemp status
```

The `[MQB TEMP TX]` trace logs full frame, raw temperature, age and qbit. `quality off` reverts quality bit to zero without changing temperature. On-bus ACK and MIB acceptance require testing. Note: the reference Polo 6C frame observed previously had bit 7 clear; therefore this is an A/B test rather than proven OEM behavior on this particular MIB.

## Test
Flash with genuine radio disconnected. Switch ignition OFF → ON, use `pqbap on` and inspect `[PQ MUSIC AUTO]` and `[PQ MUSIC TX]` logs and MFA display. Try a second cycle. For temperature compare `mqbtemp quality on` vs `off` while checking MIB display. All TX modifications are intended for controlled stationary testing.

No Arduino compile or hardware test was possible in this environment.

# ESP32-S3 BLE link controller: listening

What `esp-soc/src/ble/link_controller/listening.rs` reproduces, and where it comes from.

Measured on 1 January 2027 on one ESP32-S3 rev v0.2 at 240 MHz (a LilyGO T-Watch Ultra), with ESP-IDF v5.5.5's controller library and NimBLE in a passive scan. The probe and its logs are in the T-Watch Ultra emulator repository: `firmware/probes/engine-ble-link-controller` and `docs/evidence/ble-scan`. Core 1 polled the block and the event table, about every 2 us, while the controller ran on core 0. Three runs of four scans, 66 complete windows. The logs hold no device address.

| Behaviour | Measured | Model |
| --- | --- | --- |
| Identity, feature word, interrupt source, exchange-memory table in ROM | as on the C3 (`09001b00`, `0f22d0b0`, source 8) | shared with the C3 |
| Register values out of reset | 23 registers other than 0 | `RESET` |
| Block in reset, or with its domain powered down and isolated | every register reads 0 | `update_ble_gates` (`esp32s3/src/ble_lc.rs`) |
| Clock | 2.0000 half microseconds per us; starts again at a reset of the block | the same |
| Clock reading (`+01c` bit 31) | 97 to 138 CPU cycles, polled every 38 | 120 cycles |
| Reset request (`+000` bit 31) | clear at 607 cycles, not at the previous poll | 600 cycles |
| Request bit of `+100` | reads 0 at once; the entry goes to state 1 within 1.1 us | at once |
| Entry goes to state 2 | 147.7 to 150.8 us before the programmed time | 150 us before |
| START (bit 4 of `+014`; the library leaves it masked) | at the programmed time | the same |
| END, state 3 | 94.2 to 97.4 us before the programmed time plus the window's length, for 10, 30 and 100 ms | 97 us before |
| Channel in the control structure (`+16`, bit 15 set) | moves 37, 38, 39, 37 with END, by hardware | the same |
| Library writes 1 to the length at `+20` of a running window | END within 2 us | at the next device step |
| Alarm | within 2 us of the programmed time | at the programmed time |

Inferred, not measured:

- Format 9 (active scan) runs as format 8 (passive). An active scanner transmits only in answer to an advertiser, and the model has none.
- The bits of WIFI_CLK_EN that the block needs are the ones checked on the C3.
- Bit 24 of `+000` reads 0 as soon as it is written. On the chip it read 0 when it was next looked at, tens of milliseconds later.

Left out: the cause field of `+2d8` keeps the last cause after the queue empties; the library looks only at the count. Registers that change when packets arrive (`+104` to `+110`, `+2cc`, `+308` and above) stay 0, as they do on a silent air until the first packet.

The model reports the following through `Misc::unmodelled`, which stops a strict run: events that are not a scan (advertising, connections), windows that do not hop or whose length is not in 625 us units, an event programmed while another runs, one programmed less than 150 us ahead, an alarm in the past, writes to registers the library does not use, and reads at `+600` and above.

`enable_ble_full` mounts the model. Without it, and while the block has no clock or power, nothing is ticked and a strict run stops at the first access, as before.

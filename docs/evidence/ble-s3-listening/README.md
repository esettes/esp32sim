# ESP32-S3 BLE link controller: listening

What `esp-soc/src/ble/link_controller/listening.rs` reproduces, and where it comes from.

Measured on 1 January 2027 on one ESP32-S3 rev v0.2 at 240 MHz (a LilyGO T-Watch Ultra), with ESP-IDF v5.5.5's controller library and NimBLE, in two sessions: passive scans, and passive and active ones. The probe and its logs are in the T-Watch Ultra emulator repository: `firmware/probes/engine-ble-link-controller` and `docs/evidence/ble-scan`. Core 1 polled the block and the event table, about every 2 us, while the controller ran on core 0. The first session has three runs of four passive scans, 66 complete windows. The second has six runs of twelve scans, eight of them active, with 459 timed active windows in which nothing was received. The logs hold no device address.

| Behaviour | Measured | Model |
| --- | --- | --- |
| Identity, feature word, interrupt source, exchange-memory table in ROM | as on the C3 (`09001b00`, `0f22d0b0`, source 8) | shared with the C3 |
| Register values out of reset | 23 registers other than 0 | `RESET` |
| Block in reset, or with its domain powered down and isolated | every register reads 0 | `update_ble_gates` (`esp32s3/src/ble_lc.rs`) |
| Resets in `60026018h` (bits 3, 9 to 13, one at a time) | only bit 11 (`SYSTEM_RW_BTMAC_REG_RST`) hides the registers and clears them | the same |
| Clocks in `60026014h` (each bit that the controller leaves set, one at a time) | only bit 16 matters: without it writes are lost, and reads still work. Bits 11 and 17 change neither | the same |
| Bit 24 of `+000` | reads 0 at the first poll, 98 cycles after it was written | reads 0 at once |
| Clock | 2.0000 half microseconds per us; starts again at a reset of the block | the same |
| Clock reading (`+01c` bit 31) | 97 to 138 CPU cycles, polled every 38 | 120 cycles |
| Reset request (`+000` bit 31) | clear at 607 cycles, not at the previous poll | 600 cycles |
| Request bit of `+100` | reads 0 at once; the entry goes to state 1 within 1.1 us | at once |
| Entry goes to state 2 | 147.7 to 150.8 us before the programmed time | 150 us before |
| START (bit 4 of `+014`; the library leaves it masked) | at the programmed time | the same |
| END, state 3 | 94.2 to 97.4 us before the programmed time plus the window's length, for 10, 30 and 100 ms | 97 us before |
| The same two in an active scan that receives nothing | 147.1 to 149.7 us and 90.8 to 98.0 us before | the same as in a passive one |
| Channel in the control structure (`+16`, bit 15 set) | moves 37, 38, 39, 37 with END, by hardware | the same |
| Library writes 1 to the length at `+20` of a running window | END within 2 us | at the next device step |
| Alarm | within 2 us of the programmed time | at the programmed time |

Not modelled, because nothing in the library reads it back:

- `+134h`, which the library writes at start-up only, comes out of an active scan with other values in bits 6:3, even when nothing was received. Its meaning is not known. The model keeps what was written.
- `+124h` (written as `00010001` when an active scan starts) changes in active scans that heard advertisers other than the test one. It did not in the scans that heard nobody.

Not measured: what losing the clock, or a reset other than bit 11, does to a controller that is running. The model stops with the clock, ignores the reset, and reports either.

What a reception looks like was recorded for later and has no model. A received packet raises bit 2 of `+014`, a transmission raises nothing; a scan request leaves 150 us after the advertisement and the response starts 475 to 480 us after it (the specification's 150 + 176 + 150). A window in which a packet is still arriving ends up to about 0.6 ms later. The receive ring has ten descriptors of 20 bytes: halfword 0 bit 15 filled, 1 status (`9800h`), 2 the PDU's header, 3 channel and RSSI, 4 to 6 the time, 9 the buffer.

Left out: the cause field of `+2d8` keeps the last cause after the queue empties; the library looks only at the count. Registers that change when packets arrive (`+104` to `+110`, `+2cc`, `+308` and above) stay 0, as they do on a silent air until the first packet.

The model reports the following through `Misc::unmodelled`, which stops a strict run: events that are not a scan (advertising, connections), windows that do not hop or whose length is not in 625 us units, an event programmed while another runs, one programmed less than 150 us ahead, an alarm in the past, writes to registers the library does not use, and reads at `+600` and above.

`enable_ble_full` mounts the model. Without it, and while the block has no clock or power, nothing is ticked and a strict run stops at the first access, as before.

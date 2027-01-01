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

## Receiving

`BleLc::set_nearby` (through `SocBus::ble_nearby`) puts invented advertisers around the chip, described as `--ble-nearby` does. `link_controller/air.rs` decides when each one transmits; `listening.rs` delivers what the window hears. Without it the air is silent and nothing above changes.

Measured in the second session's last three runs, the ones whose recorder kept up with the packets (`link-controller-active-watch-2.log.xz`):

| Behaviour | Measured | Model |
| --- | --- | --- |
| Receive descriptor, 20 bytes in a ring, head at `+024` | halfword 0 link and bit 15 filled, 1 status, 2 the PDU's header, 3 channel in the high byte and RSSI as a signed low byte, 4 to 6 the time, 9 the buffer | the same |
| Status | `1000h`; `1800h` in a window that only hears the accept list. The library sets bit 15 when it frees the descriptor | the same |
| Descriptor and interrupt (bit 2 of `+014` and of the queue) after the packet's last bit | about 5 us (the time in the descriptor is the packet's, 40 + 4 us after its first bit; the descriptor shows a median 1.4 us after that time plus the data) | 5 us |
| `+024` | moves to the next free descriptor when the window ends, not with each packet | the same |
| Scan request | no interrupt and no descriptor | none |
| End of an advertisement to the start of its response | median 477 us | 476 us (150 + 176 + 150) |
| A response still to come when the window should end | the window ends 4.5 to 5.5 us after the response's descriptor, in the 12 windows where it happened | 5 us after |
| An advertisement still on the air when the window should end | none was delivered: all 12 windows that ran late ended with a response | lost |
| Accept list | bit 8 of halfword 10 of the control structure asks for it (`0141h` against `0041h`) | the same |

Not measured:

- **The accept list's entries**, at `0C00h` of the exchange memory: 12 entries of a flags halfword (bit 15 in use, bit 14 random address, bit 1 on the accept list) and the address. Read in the code of `r_lld_white_list_add` and `lld_wl_search`. The library's own lists work with it.
- **When the receiver begins to hear.** The earliest packet began 138 us after state 2, 12 us before START. The model hears from START.
- **The advertisers.** They send ADV_SCAN_IND every 100 ms plus 0 to 10 ms, a fixed sequence per address, on channels 37, 38 and 39, as the specification says; the 300 us between channels are a choice. The air is ideal: no noise, no collision (the packet that starts first wins), and every request is answered. On the watch, 542 of 639 scannable advertisements got a response.

A packet for which the ring has no free descriptor is reported and stops a strict run: what the chip does then was not seen. Nothing but ADV_SCAN_IND and SCAN_RSP is sent, and nothing can connect.

## Left out

The cause field of `+2d8` keeps the last cause after the queue empties; the library looks only at the count. Registers that change when packets arrive (`+104` to `+110`, `+2cc`, `+308` and above) stay 0. Nothing in the library was seen to depend on them: its scans work.

The model reports the following through `Misc::unmodelled`, which stops a strict run: events that are not a scan (advertising, connections), windows that do not hop or whose length is not in 625 us units, an event programmed while another runs, one programmed less than 150 us ahead, an alarm in the past, writes to registers the library does not use, and reads at `+600` and above.

`enable_ble_full` mounts the model. Without it, and while the block has no clock or power, nothing is ticked and a strict run stops at the first access, as before.

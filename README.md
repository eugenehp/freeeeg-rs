# freeeeg

Rust driver for the **FreeEEG32**, **FreeEEG128** and **IronBCI32** EEG boards
over USB serial (board ids 17, 52, 65): 921 600 baud,
`0xC0 0xA0`-separated packages, big-endian 24-bit samples scaled by
`2.5 V / (2^23 - 1) / 8 * 1e6` µV, and a fixed row layout.

```rust
use freeeeg::prelude::*;

let params = InputParams { serial_port: "/dev/ttyACM0".into(), ..Default::default() };
let mut board = FreeEeg::new(FreeEegBoard::FreeEeg32, params);
board.prepare_session()?;
board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
// …
let data = board.get_board_data(None, Preset::Default)?; // one row per channel
```

`cargo run --example stream -- /dev/ttyACM0 freeeeg32`

The API is one `Board` trait: `prepare_session`, `start_stream`,
`get_board_data` / `get_current_board_data`, `insert_marker`, `stop_stream`,
`release_session`. Data comes back as one `Vec<f64>` per row of the board
descriptor (`descr::FREEEEG32` etc.).

Streamers: pass `file://<path>:w`,
`streaming_board://<multicast ip>:<port>` or `plotjuggler_udp://<ip>:<port>` to
`start_stream`, or add and remove them with `add_streamer` / `delete_streamer`.

With the `rlsl-013` feature, `lsl://<name>:<group>` streams a preset to a Lab
Streaming Layer outlet (through [`rlsl`](https://crates.io/crates/rlsl), re-exported
as `freeeeg::rlsl`). `rlsl` is GPL-3.0, so a build with that feature is GPL-3.0.

MIT licensed.

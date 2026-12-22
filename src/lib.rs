//! # freeeeg
//!
//! A Rust driver for the FreeEEG32, FreeEEG128 and IronBCI32 EEG boards over
//! USB serial: framing, scaling and a fixed row layout (board ids 17, 52 and
//! 65).
//!
//! ```no_run
//! use freeeeg::prelude::*;
//!
//! # fn main() -> freeeeg::Result<()> {
//! let params = InputParams { serial_port: "/dev/ttyACM0".into(), ..Default::default() };
//! let mut board = FreeEeg::new(FreeEegBoard::FreeEeg32, params);
//! board.prepare_session()?;
//! board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
//! std::thread::sleep(std::time::Duration::from_secs(1));
//! let data = board.get_board_data(None, Preset::Default)?; // one row per channel
//! let d = board.descr(Preset::Default).unwrap();
//! println!("{} samples on channel 1", data[d.eeg_channels[0]].len());
//! board.release_session()?;
//! # Ok(())
//! # }
//! ```

pub mod board;
pub mod core;
pub mod descr;
#[cfg(feature = "lsl")]
mod lsl;

pub use crate::core::{Error, Result};

/// The `rlsl` the LSL outlets are built on (feature `rlsl-013`). Use it from
/// here rather than depending on `rlsl` yourself, so both stay one version.
#[cfg(feature = "rlsl-013")]
pub use rlsl;

pub mod prelude {
    pub use crate::board::{FreeEeg, FreeEegBoard};
    pub use crate::core::{Board, InputParams, DEFAULT_BUFFER_SIZE};
    pub use crate::descr::{BoardDescr, Preset};
}

//! The FreeEEG32 / FreeEEG128 / IronBCI32 driver.
//!
//! The boards stream over USB serial at 921 600 baud. A package is the package
//! number followed by one big-endian 24-bit sample per channel, and packages
//! are separated by an end byte (`0xC0`) immediately followed by a start byte
//! (`0xA0`). The exact package length depends on the firmware, so a package is
//! whatever lies between two separators, as long as it is at least
//! `1 + 3 * channels` bytes.

use std::io::Read;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

use crate::core::{cast_24bit_to_int32, timestamp, Board, Buffers, Error, InputParams, Result};
use crate::descr::{self, BoardDescr, Preset};

/// Start byte of a package.
pub const START_BYTE: u8 = 0xA0;
/// End byte of a package.
pub const END_BYTE: u8 = 0xC0;
/// ADS gain the boards run at.
pub const ADS_GAIN: f64 = 8.0;
/// ADS reference voltage.
pub const ADS_VREF: f64 = 2.5;
/// The serial speed the boards stream at.
pub const BAUD_RATE: u32 = 921_600;

/// Volts per count, as microvolts: `vref / (2^23 - 1) / gain * 1e6`.
///
/// Computed in `f32`, so values match the reference to the last bit.
pub fn eeg_scale() -> f64 {
    (ADS_VREF as f32 / ((2f64.powi(23) - 1.0) as f32) / ADS_GAIN as f32 * 1_000_000.0) as f64
}

/// Which board of the family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FreeEegBoard {
    /// FreeEEG32: 32 channels at 512 Hz.
    FreeEeg32,
    /// FreeEEG128: 128 channels at 256 Hz.
    FreeEeg128,
    /// IronBCI32: FreeEEG32's protocol, 32 channels at 512 Hz.
    IronBci32,
}

impl FreeEegBoard {
    pub fn board_id(self) -> i32 {
        match self {
            Self::FreeEeg32 => descr::FREEEEG32_ID,
            Self::FreeEeg128 => descr::FREEEEG128_ID,
            Self::IronBci32 => descr::IRONBCI32_ID,
        }
    }

    pub fn presets(self) -> &'static [(Preset, BoardDescr)] {
        match self {
            Self::FreeEeg32 => descr::FREEEEG32,
            Self::FreeEeg128 => descr::FREEEEG128,
            Self::IronBci32 => descr::IRONBCI32,
        }
    }

    /// The shortest a package can be: the package number plus 3 bytes per
    /// channel.
    pub fn min_package_size(self) -> usize {
        match self {
            Self::FreeEeg32 | Self::IronBci32 => 1 + 32 * 3,
            Self::FreeEeg128 => 1 + 128 * 3,
        }
    }
}

/// Splits the serial byte stream into packages.
///
/// Feed it every byte read; it returns a package (package number first)
/// whenever a separator closes one. The first complete package is dropped,
/// because reading may have started in the middle of one.
#[derive(Debug)]
pub struct Framer {
    min_package_size: usize,
    buf: Vec<u8>,
    first_package_received: bool,
}

/// Longer than any package; a run this long without a separator is discarded.
const MAX_SIZE: usize = 1000;

impl Framer {
    pub fn new(min_package_size: usize) -> Self {
        Self {
            min_package_size,
            buf: Vec::with_capacity(MAX_SIZE),
            first_package_received: false,
        }
    }

    pub fn push(&mut self, byte: u8) -> Option<Vec<u8>> {
        let pos = self.buf.len();
        let prev = if pos == 0 { byte } else { self.buf[pos - 1] };
        if byte == START_BYTE && prev == END_BYTE && pos >= self.min_package_size {
            // The start byte belongs to the next package and is consumed here.
            let package = std::mem::take(&mut self.buf);
            if !self.first_package_received {
                self.first_package_received = true;
                return None;
            }
            return Some(package);
        }
        self.buf.push(byte);
        if self.buf.len() >= MAX_SIZE - 2 {
            log::trace!("no separator within {} bytes, discarding", self.buf.len());
            self.buf.clear();
        }
        None
    }
}

/// One row of the default preset from a package, in the board's layout
/// (timestamp left at 0).
pub fn decode_package(package: &[u8], d: &BoardDescr) -> Vec<f64> {
    let mut row = vec![0.0; d.num_rows];
    if let Some(pn) = d.package_num_channel {
        row[pn] = f64::from(package[0]);
    }
    let scale = eeg_scale();
    for (i, &ch) in d.eeg_channels.iter().enumerate() {
        let off = 1 + 3 * i;
        if off + 3 <= package.len() {
            row[ch] = scale * f64::from(cast_24bit_to_int32(&package[off..off + 3]));
        }
    }
    row
}

/// A FreeEEG-family board on a serial port (`params.serial_port`).
pub struct FreeEeg {
    board: FreeEegBoard,
    params: InputParams,
    buffers: Buffers,
    port: Option<Box<dyn serialport::SerialPort>>,
    keep_alive: Arc<AtomicBool>,
    thread: Option<JoinHandle<Box<dyn serialport::SerialPort>>>,
}

impl FreeEeg {
    pub fn new(board: FreeEegBoard, params: InputParams) -> Self {
        Self {
            board,
            params,
            buffers: Buffers::new(board.presets()),
            port: None,
            keep_alive: Arc::new(AtomicBool::new(false)),
            thread: None,
        }
    }

    pub fn board(&self) -> FreeEegBoard {
        self.board
    }

    fn is_streaming(&self) -> bool {
        self.thread.is_some()
    }
}

impl Board for FreeEeg {
    fn board_id(&self) -> i32 {
        self.board.board_id()
    }

    fn buffers(&self) -> &Buffers {
        &self.buffers
    }

    fn is_prepared(&self) -> bool {
        self.port.is_some() || self.is_streaming()
    }

    fn prepare_session(&mut self) -> Result<()> {
        if self.is_prepared() {
            log::info!("Session already prepared");
            return Ok(());
        }
        if self.params.serial_port.is_empty() {
            return Err(Error::InvalidArguments("serial port is empty".into()));
        }
        log::info!("openning port {}", self.params.serial_port);
        let port = serialport::new(&self.params.serial_port, BAUD_RATE)
            .timeout(Duration::from_millis(1000))
            .open()
            .map_err(|e| Error::UnableToOpenPort(format!("{}: {e}", self.params.serial_port)))?;
        self.port = Some(port);
        Ok(())
    }

    fn start_stream(&mut self, buffer_size: usize, streamer_params: &str) -> Result<()> {
        if self.is_streaming() {
            return Err(Error::StreamAlreadyRunning);
        }
        let mut port = self.port.take().ok_or(Error::BoardNotCreated)?;
        if let Err(e) = self.buffers.prepare(buffer_size, streamer_params) {
            self.port = Some(port);
            return Err(e);
        }
        let _ = port.clear(serialport::ClearBuffer::Input);

        self.keep_alive.store(true, Ordering::SeqCst);
        let keep_alive = Arc::clone(&self.keep_alive);
        let buffers = self.buffers.clone();
        let d = self.buffers.descr(Preset::Default).expect("default preset");
        let mut framer = Framer::new(self.board.min_package_size());
        self.thread = Some(std::thread::spawn(move || {
            let mut byte = [0u8; 1];
            while keep_alive.load(Ordering::SeqCst) {
                match port.read(&mut byte) {
                    Ok(1) => {
                        if let Some(package) = framer.push(byte[0]) {
                            let mut row = decode_package(&package, d);
                            row[d.timestamp_channel] = timestamp();
                            buffers.push_package(&mut row, Preset::Default);
                        }
                    }
                    Ok(_) => {}
                    Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                    Err(e) => {
                        log::error!("serial read failed: {e}");
                        std::thread::sleep(Duration::from_millis(10));
                    }
                }
            }
            port
        }));
        Ok(())
    }

    fn stop_stream(&mut self) -> Result<()> {
        let thread = self.thread.take().ok_or(Error::StreamThreadNotRunning)?;
        self.keep_alive.store(false, Ordering::SeqCst);
        match thread.join() {
            Ok(port) => self.port = Some(port),
            Err(_) => log::error!("reader thread panicked"),
        }
        Ok(())
    }

    fn release_session(&mut self) -> Result<()> {
        if self.is_streaming() {
            let _ = self.stop_stream();
        }
        self.buffers.free();
        self.port = None;
        Ok(())
    }

    fn config_board(&mut self, _config: &str) -> Result<String> {
        Err(Error::Unsupported(
            "FreeEEG doesn't support board configuration".into(),
        ))
    }
}

impl Drop for FreeEeg {
    fn drop(&mut self) {
        let _ = self.release_session();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn package(num: u8, value: [u8; 3], channels: usize) -> Vec<u8> {
        let mut p = vec![num];
        for _ in 0..channels {
            p.extend_from_slice(&value);
        }
        p
    }

    #[test]
    fn scale_is_f32_arithmetic() {
        let expected = (2.5f32 / 8_388_607.0f32 / 8.0f32 * 1_000_000.0f32) as f64;
        assert_eq!(eeg_scale(), expected);
    }

    #[test]
    fn framer_drops_first_package_then_splits_on_separator() {
        let board = FreeEegBoard::FreeEeg32;
        let mut framer = Framer::new(board.min_package_size());
        let mut stream = Vec::new();
        for n in 0..3u8 {
            stream.push(START_BYTE);
            let mut p = package(n, [0x00, 0x00, 0x01], 32);
            p.push(END_BYTE);
            stream.extend_from_slice(&p);
        }
        stream.push(START_BYTE);
        let packages: Vec<Vec<u8>> = stream.into_iter().filter_map(|b| framer.push(b)).collect();
        // Three separators close three packages; the first is dropped.
        assert_eq!(packages.len(), 2);
        assert_eq!(packages[0][0], 1);
        assert_eq!(packages[1][0], 2);
        // Package number, 32 samples, and the end byte.
        assert_eq!(packages[0].len(), 1 + 96 + 1);
    }

    #[test]
    fn short_runs_are_not_packages() {
        let mut framer = Framer::new(FreeEegBoard::FreeEeg32.min_package_size());
        let stream = [
            START_BYTE, 1, 2, END_BYTE, START_BYTE, 3, END_BYTE, START_BYTE,
        ];
        assert!(stream.iter().all(|&b| framer.push(b).is_none()));
    }

    #[test]
    fn decode_puts_samples_where_the_descriptor_says() {
        let d = &descr::FREEEEG32[0].1;
        let p = package(7, [0xFF, 0xFF, 0xFF], 32);
        let row = decode_package(&p, d);
        assert_eq!(row.len(), 35);
        assert_eq!(row[0], 7.0);
        assert_eq!(row[1], -eeg_scale());
        assert_eq!(row[32], -eeg_scale());
        assert_eq!(row[33], 0.0);
    }
}

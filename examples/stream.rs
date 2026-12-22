//! Stream a few seconds from a FreeEEG-family board and print what arrived.
//!
//! cargo run --example stream -- /dev/ttyACM0 [freeeeg32|freeeeg128|ironbci32]

use freeeeg::prelude::*;

fn main() -> freeeeg::Result<()> {
    let mut args = std::env::args().skip(1);
    let serial_port = args.next().unwrap_or_else(|| "/dev/ttyACM0".into());
    let kind = match args.next().as_deref() {
        Some("freeeeg128") => FreeEegBoard::FreeEeg128,
        Some("ironbci32") => FreeEegBoard::IronBci32,
        _ => FreeEegBoard::FreeEeg32,
    };
    let mut board = FreeEeg::new(
        kind,
        InputParams {
            serial_port,
            ..Default::default()
        },
    );
    board.prepare_session()?;
    board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    std::thread::sleep(std::time::Duration::from_secs(5));
    board.stop_stream()?;
    let d = board.descr(Preset::Default).expect("default preset");
    let data = board.get_board_data(None, Preset::Default)?;
    println!("{}: {} samples", d.name, data[d.timestamp_channel].len());
    for &ch in d.eeg_channels.iter().take(4) {
        println!("  channel {ch}: {:?}", &data[ch][..data[ch].len().min(5)]);
    }
    board.release_session()
}

//! The descriptors are generated; these pin the values the
//! driver relies on, so a regeneration that changes them is noticed.

use freeeeg::descr::*;

#[test]
fn freeeeg32_layout() {
    let d = &FREEEEG32[0].1;
    assert_eq!(
        (d.name, d.sampling_rate, d.num_rows),
        ("FreeEEG32", 512, 35)
    );
    assert_eq!(
        (d.timestamp_channel, d.marker_channel, d.package_num_channel),
        (33, 34, Some(0))
    );
    assert_eq!(d.eeg_channels, (1..=32).collect::<Vec<_>>().as_slice());
}

#[test]
fn freeeeg128_layout() {
    let d = &FREEEEG128[0].1;
    assert_eq!(
        (d.name, d.sampling_rate, d.num_rows),
        ("FreeEEG128", 256, 131)
    );
    assert_eq!(d.eeg_channels.len(), 128);
}

#[test]
fn ironbci32_layout() {
    let d = &IRONBCI32[0].1;
    assert_eq!(
        (d.name, d.sampling_rate, d.num_rows),
        ("IronBCI32", 512, 35)
    );
}

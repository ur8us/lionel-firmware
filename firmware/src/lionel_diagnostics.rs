//! Arithmetic for periodically sampled, wrapping runtime counters.

/// DSP-slice wall time per thousand units of elapsed wall time. The caller
/// must sample often enough that the microsecond counter wraps at most once.
/// This is a partial workload measure, not whole-core CPU utilization.
pub fn slice_fraction_permille(previous: u32, current: u32, elapsed_us: u64) -> Option<u32> {
    if elapsed_us == 0 {
        return None;
    }
    let slice_us = u64::from(current.wrapping_sub(previous));
    Some((slice_us * 1000 / elapsed_us).min(u64::from(u32::MAX)) as u32)
}

#[cfg(test)]
mod tests {
    use super::slice_fraction_permille;

    #[test]
    fn interval_fraction_handles_counter_wrap_and_zero_interval() {
        assert_eq!(slice_fraction_permille(0, 2_500_000, 10_000_000), Some(250));
        assert_eq!(slice_fraction_permille(u32::MAX - 99, 100, 1000), Some(200));
        assert_eq!(slice_fraction_permille(1, 2, 0), None);
    }
}

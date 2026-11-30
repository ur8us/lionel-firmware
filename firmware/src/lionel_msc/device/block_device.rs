/// Async block device abstraction used by [`MscClass`](super::MscClass).
///
/// Implement this trait for asynchronous storage.
pub trait AsyncBlockDevice {
    /// Error type returned by storage operations.
    type Error;

    /// Returns the block size in bytes.
    fn block_size(&self) -> u32;

    /// Returns the total amount of logical blocks.
    fn block_count(&self) -> u32;

    /// Reads consecutive logical blocks starting at `lba` into `buf`.
    ///
    /// `buf.len()` is a non-zero multiple of `self.block_size()`. Transferring
    /// several blocks per call lets storage use multi-block commands.
    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// Writes consecutive logical blocks starting at `lba` from `data`.
    ///
    /// `data.len()` is a non-zero multiple of `self.block_size()`.
    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<(), Self::Error>;

    /// Flushes pending writes to backing storage.
    async fn flush(&mut self) -> Result<(), Self::Error>;

    /// Returns whether the media is write-protected.
    fn is_write_protected(&self) -> bool {
        false
    }
}

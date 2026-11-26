use super::error::{DataError, Result};
use alloc::vec::Vec;
pub fn inflate_raw(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    miniz_oxide::inflate::decompress_to_vec_with_limit(data, limit)
        .map_err(|_| DataError::Decompress)
}
pub fn deflate_raw(data: &[u8]) -> Vec<u8> {
    miniz_oxide::deflate::compress_to_vec(data, 6)
}

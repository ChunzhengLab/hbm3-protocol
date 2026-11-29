//! Shared snapshot framing; the enclosing API determines state and build identity.
// Ledger and kernel arithmetic (times, counts, sequence numbers): overflow
// and narrowing must be handled, not wrapped. Map indexing by the core's own
// IDs stays: a miss there is a broken invariant.
#![warn(clippy::arithmetic_side_effects, clippy::cast_possible_truncation)]
use crate::Result;
use bincode::Options;
use serde::{Serialize, de::DeserializeOwned};
use sha2::{Digest, Sha256};

pub(crate) fn encode<T: Serialize>(
    magic: &[u8],
    state: &T,
    compatibility: &str,
) -> Result<Vec<u8>> {
    let payload = bincode::DefaultOptions::new()
        .serialize(&(compatibility, state))
        .map_err(|e| format!("snapshot encode: {e}"))?;
    let mut bytes = magic.to_vec();
    bytes.extend_from_slice(&Sha256::digest(&payload));
    bytes.extend_from_slice(&payload);
    Ok(bytes)
}
pub(crate) fn decode<T: DeserializeOwned>(
    magic: &[u8],
    bytes: &[u8],
    compatibility: &str,
) -> Result<T> {
    let offset = magic.len().saturating_add(32);
    if bytes.len() < offset || !bytes.starts_with(magic) {
        return Err("unsupported or truncated snapshot header".into());
    }
    let payload = &bytes[offset..];
    if Sha256::digest(payload)[..] != bytes[magic.len()..offset] {
        return Err("snapshot checksum mismatch".into());
    }
    let (identity, state): (String, T) = bincode::DefaultOptions::new()
        .with_limit(payload.len() as u64)
        .reject_trailing_bytes()
        .deserialize(payload)
        .map_err(|e| format!("snapshot decode: {e}"))?;
    if identity != compatibility {
        return Err("snapshot build identity mismatch".into());
    }
    Ok(state)
}

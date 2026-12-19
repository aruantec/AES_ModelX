//! Portable envelope for board states. Board payloads have their own revisions.
//! CRCs detect accidental corruption and mismatched media.
const MAGIC: &[u8; 4] = b"AMXS";
const HEADER: usize = 20;
pub(crate) fn pack(board: u8, version: u16, media: u32, payload: &[u8]) -> Result<Vec<u8>, String> {
    let length = u32::try_from(payload.len()).map_err(|_| "State too large")?;
    let mut dst = Vec::with_capacity(HEADER + payload.len());
    dst.extend(MAGIC);
    dst.extend([1, board]);
    dst.extend(version.to_le_bytes());
    dst.extend(media.to_le_bytes());
    dst.extend(length.to_le_bytes());
    dst.extend(crc32fast::hash(payload).to_le_bytes());
    dst.extend(payload);
    Ok(dst)
}
pub(crate) fn unpack(
    board: u8,
    version: u16,
    media: u32,
    src: &[u8],
    limit: usize,
) -> Result<&[u8], String> {
    let body = src.get(HEADER..).ok_or("Truncated state")?;
    if &src[..4] != MAGIC || src[4..6] != [1, board] || src[6..8] != version.to_le_bytes() {
        return Err("Incompatible state".into());
    }
    if src[8..12] != media.to_le_bytes() {
        return Err("State belongs to different media".into());
    }
    if body.len() > limit
        || src[12..16] != (body.len() as u32).to_le_bytes()
        || src[16..20] != crc32fast::hash(body).to_le_bytes()
    {
        return Err("Invalid state length or checksum".into());
    }
    Ok(body)
}

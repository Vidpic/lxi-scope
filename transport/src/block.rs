//! IEEE 488.2 arbitrary block data (`#<n><len><data>`).

use crate::{Error, Result};

/// Extract the payload of an IEEE 488.2 block from a response.
///
/// Anything before the first `#` is skipped, since some instruments put a
/// header in front of the block (LeCroy answers `C1:WF? DAT1` with
/// `C1:WF DAT1,#9…`). Handles the definite form `#<n><len><data>` and the
/// indefinite form `#0<data>\n`. Bytes after a definite block (usually the
/// `\n` terminator) are ignored.
pub fn parse_block(response: &[u8]) -> Result<&[u8]> {
    let err = |msg: &str| Error::Parse(format!("IEEE 488.2 block: {msg}"));
    let start = response
        .iter()
        .position(|&b| b == b'#')
        .ok_or_else(|| err("no '#' found"))?;
    let rest = &response[start + 1..];
    let n = rest
        .first()
        .and_then(|d| (*d as char).to_digit(10))
        .ok_or_else(|| err("missing length digit"))? as usize;
    let rest = &rest[1..];

    if n == 0 {
        let data = rest.strip_suffix(b"\n").unwrap_or(rest);
        return Ok(data);
    }

    let len_digits = rest.get(..n).ok_or_else(|| err("truncated length field"))?;
    let len: usize = std::str::from_utf8(len_digits)
        .ok()
        .and_then(|s| s.parse().ok())
        .ok_or_else(|| err("length field is not a number"))?;
    rest.get(n..n + len).ok_or_else(|| {
        err(&format!(
            "announced {len} bytes, got {}",
            rest.len().saturating_sub(n)
        ))
    })
}

/// `prefix` followed by `data` as a definite-length block `#<n><len><data>`.
pub(crate) fn encode_block(prefix: &str, data: &[u8]) -> Vec<u8> {
    let len = data.len().to_string();
    let mut out = Vec::with_capacity(prefix.len() + 2 + len.len() + data.len());
    out.extend_from_slice(prefix.as_bytes());
    out.push(b'#');
    out.extend_from_slice(len.len().to_string().as_bytes());
    out.extend_from_slice(len.as_bytes());
    out.extend_from_slice(data);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn definite_block() {
        assert_eq!(parse_block(b"#15hello\n").unwrap(), b"hello");
        assert_eq!(
            parse_block(b"#210\x00\x01\x02\n\x04\x05\x06\x07\x08\x09\n")
                .unwrap()
                .len(),
            10
        );
    }

    #[test]
    fn skips_header_before_block() {
        assert_eq!(parse_block(b"C1:WF DAT1,#3004abcd").unwrap(), b"abcd");
    }

    #[test]
    fn indefinite_block() {
        assert_eq!(parse_block(b"#0abc\n").unwrap(), b"abc");
    }

    #[test]
    fn truncated_block_is_an_error() {
        assert!(parse_block(b"#15hel").is_err());
        assert!(parse_block(b"no block").is_err());
        assert!(parse_block(b"#").is_err());
    }

    #[test]
    fn encode_round_trips() {
        let data = [0u8, 255, b'\n', 1];
        let msg = encode_block("SYST:SET ", &data);
        assert!(msg.starts_with(b"SYST:SET #14"));
        assert_eq!(parse_block(&msg[9..]).unwrap(), &data);
    }
}

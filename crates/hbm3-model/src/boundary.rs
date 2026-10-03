//! JESD238B.01 section 13.5.2 and Table 110: the 122-bit wrapper boundary
//! register (WBR) of one channel. Bit 0 shifts out first. The chain lists
//! physical micro-bumps (lane repair does not reorder it), including the
//! redundant RA/RD bumps; bits 120/121 are mid-stack signals of channels n
//! (TEMP1/TEMP0) and o (CATTRIP), reserved 0 elsewhere.
pub const WBR_BITS: usize = 122;
/// Channel n carries TEMP[1:0]; channel o carries CATTRIP (Table 110).
pub const TEMP_CHANNEL: u8 = 13;
pub const CATTRIP_CHANNEL: u8 = 14;

fn dword(dw: usize) -> Vec<String> {
    let dq = |i: usize| format!("DQ{}", 32 * dw + i);
    let dbi = |i: usize| format!("DBI{}", 4 * dw + i);
    let pair = 2 * dw;
    let mut v = vec![format!("ECC{pair}")];
    v.extend((0..4).map(dq));
    v.extend([format!("DPAR{dw}"), format!("RD{pair}")]);
    v.extend((4..8).map(dq));
    v.push(dbi(0));
    v.push(format!("ECC{}", pair + 1));
    v.extend((8..12).map(dq));
    v.extend([format!("WDQS{dw}_t"), format!("WDQS{dw}_c")]);
    v.extend((12..16).map(dq));
    v.push(dbi(1));
    v.push(format!("SEV{pair}"));
    v.extend((16..20).map(dq));
    v.extend([format!("RDQS{dw}_t"), format!("RDQS{dw}_c")]);
    v.extend((20..24).map(dq));
    v.push(dbi(2));
    v.push(format!("SEV{}", pair + 1));
    v.extend((24..28).map(dq));
    v.extend([format!("DERR{dw}"), format!("RD{}", pair + 1)]);
    v.extend((28..32).map(dq));
    v.push(dbi(3));
    v
}
/// The physical pin at each WBR bit for `channel`; reserved bits are None.
pub fn wbr_pins(channel: u8) -> Vec<Option<String>> {
    let mut v: Vec<Option<String>> = dword(0).into_iter().map(Some).collect();
    let aword = [
        "C0", "C1", "C2", "C3", "C4", "CK_t", "C5", "C6", "C7", "APAR", "ARFU", "RA", "R1", "R2",
        "R3", "R0", "R4", "R5", "CK_c", "R6", "R7", "R8", "R9", "AERR",
    ];
    v.extend(aword.iter().map(|p| Some((*p).to_string())));
    v.extend(dword(1).into_iter().map(Some));
    match channel {
        TEMP_CHANNEL => v.extend([Some("TEMP1".into()), Some("TEMP0".into())]),
        CATTRIP_CHANNEL => v.extend([Some("CATTRIP".into()), None]),
        _ => v.extend([None, None]),
    }
    debug_assert_eq!(v.len(), WBR_BITS);
    v
}

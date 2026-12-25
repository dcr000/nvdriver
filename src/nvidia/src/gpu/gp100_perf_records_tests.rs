use super::*;
extern crate std;
use std::vec;
use std::vec::Vec;

/// The vpstate presence mask follows the source entry indices: `[present, 0xff, present]`
/// yields bits 0 and 2 (0b101), not the first two bits from the count of valid entries.
#[test]
fn vpstate_presence_mask_keeps_sparse_entry_indices() {
    let mut rom = vec![0u8; 0x400];
    // BIT 'P' v2 at 0x40, P data at 0x100, vpstate table at 0x200.
    let bit = 0x40usize;
    rom[bit..bit + 6].copy_from_slice(&[0xff, 0xb8, b'B', b'I', b'T', 0]);
    rom[bit + 8] = 12;
    rom[bit + 9] = 6;
    rom[bit + 10] = 1;
    rom[bit + 12..bit + 18].copy_from_slice(&[b'P', 2, 0x9c, 0, 0x00, 0x01]);
    rom[0x100 + 0x38..0x100 + 0x3c].copy_from_slice(&0x200u32.to_le_bytes());
    let t = 0x200usize;
    rom[t] = 0x20;
    rom[t + 1] = 0x40; // header size
    rom[t + 2] = 12; // entry size
    rom[t + 3] = 3; // entries
    rom[t + 4] = 6; // sub-entry stride
    rom[t + 5] = 4; // sub-entries
    let stride = 12 + 6 * 4;
    rom[t + 0x40] = 0x00; // present
    rom[t + 0x40 + stride] = 0xff; // absent
    rom[t + 0x40 + 2 * stride] = 0x00; // present
    let vb = super::Vbios::new(&rom, bit as u32, 0x1000, 0).unwrap();
    let mut buf = vec![0u8; super::GROUPS[1].region as usize];
    assert!(super::emit(&vb, 1, &mut |at, byte| buf[at as usize] = byte).is_some());
    assert_eq!(u32::from_le_bytes(buf[4..8].try_into().unwrap()), 2);
    assert_eq!((buf[8], buf[9]), (0b0000_0101, 0));
}

/// Oracle report: NV_RS_P100_ORACLE=<dir> holding card-*/prom.bin and card-*/surface0-*.bin
/// (stock super-surface). Prints every group's differing bytes; asserts nothing.
#[test]
fn p100_oracle_report() {
    let Ok(dir) = std::env::var("NV_RS_P100_ORACLE") else {
        return;
    };
    let mut cards: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .collect();
    cards.sort();
    for card in cards {
        let rom = std::fs::read(card.join("prom.bin")).unwrap();
        let surf_path = std::fs::read_dir(&card)
            .unwrap()
            .flatten()
            .map(|e| e.path())
            .find(|p| {
                p.file_name()
                    .unwrap()
                    .to_string_lossy()
                    .starts_with("surface0-")
            })
            .unwrap();
        let surf = std::fs::read(surf_path).unwrap();
        let bit = (0..rom.len() - 4)
            .find(|&i| &rom[i..i + 4] == b"BIT\0")
            .unwrap() as u32
            - 2;
        let vb = Vbios::new(&rom, bit, 0xf400, 0x2d500 - 0xf400).expect("BIT 'P' found");
        std::println!("== {}", card.display());
        let mut total = 0;
        let dump = std::env::var("NV_RS_P100_DUMP").ok();
        for (i, g) in GROUPS.iter().enumerate() {
            let mut buf = vec![0u8; g.region as usize];
            let ok = emit(&vb, i, &mut |at, byte| buf[at as usize] = byte).is_some();
            if let Some(out) = &dump {
                let name = card.file_name().unwrap().to_string_lossy().into_owned();
                let path = std::format!("{out}/{name}/{:06x}.bin", g.surface);
                if ok {
                    std::fs::create_dir_all(std::format!("{out}/{name}")).unwrap();
                    std::fs::write(&path, &buf).unwrap();
                } else {
                    // A stale dump from an earlier run would still be picked as
                    // `emitted-fallback` by build_replay.py when the capture is empty.
                    let _ = std::fs::remove_file(&path);
                }
            }
            let s = &surf[g.surface as usize..g.surface as usize + buf.len()];
            let d: Vec<usize> = (0..buf.len()).filter(|&k| buf[k] != s[k]).collect();
            total += d.len();
            std::println!(
                "GROUP class {:02x}: emit={} differ {} (stock nz {})",
                g.class,
                ok,
                d.len(),
                s.iter().filter(|b| **b != 0).count()
            );
            if ok {
                for &k in d.iter().take(64) {
                    std::println!("   +{:#06x}: ours {:02x} stock {:02x}", k, buf[k], s[k]);
                }
            }
        }
        std::println!("TOTAL differ {}", total);
    }
}

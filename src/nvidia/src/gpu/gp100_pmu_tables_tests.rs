use super::*;
extern crate std;
use std::vec;
use std::vec::Vec;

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
        for (i, g) in GROUPS.iter().enumerate() {
            let mut buf = vec![0u8; g.region as usize];
            let ok = emit(&vb, i, &mut |at, byte| buf[at as usize] = byte).is_some();
            if let Ok(out) = std::env::var("NV_RS_P100_DUMP") {
                let name = card.file_name().unwrap().to_string_lossy().into_owned();
                std::fs::create_dir_all(std::format!("{out}/{name}")).unwrap();
                let path = std::format!("{out}/{name}/{:06x}.bin", g.surface);
                if ok {
                    std::fs::write(path, &buf).unwrap();
                } else {
                    // Half a group is no group: nothing of it, and no file of an earlier run.
                    match std::fs::remove_file(path) {
                        Err(e) if e.kind() != std::io::ErrorKind::NotFound => panic!("{e}"),
                        _ => {}
                    }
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

/// An image with BIT 'P' v2 and a vpstate table (P+0x38) of these levels, two clocks each.
fn vpstate_image(levels: &[u8]) -> Vec<u8> {
    const P: usize = 0x40;
    const TABLE: usize = 0x100;
    let mut rom = vec![0u8; 0x400];
    rom[8..11].copy_from_slice(&[12, 6, 1]);
    rom[12..18].copy_from_slice(&[0x50, 2, 0x74, 0, P as u8, 0]);
    rom[P + 0x38..P + 0x3c].copy_from_slice(&(TABLE as u32).to_le_bytes());
    let header = [0x20, 0x10, 1, levels.len() as u8, 4, 2, 0, 0, 0, 0, 0, 0];
    rom[TABLE..TABLE + header.len()].copy_from_slice(&header);
    for (row, &level) in levels.iter().enumerate() {
        let at = TABLE + 0x10 + row * 9;
        rom[at] = level;
        rom[at + 1..at + 5].copy_from_slice(&(0x100 + row as u32).to_le_bytes());
    }
    rom
}

fn vpstate_group(levels: &[u8]) -> Option<Vec<u8>> {
    let rom = vpstate_image(levels);
    let vb = Vbios::new(&rom, 0, rom.len() as u32, 0).unwrap();
    let index = GROUPS.iter().position(|g| g.class == 0x1b).unwrap();
    let mut out = vec![0u8; GROUPS[index].region as usize];
    emit(&vb, index, &mut |at, byte| out[at as usize] = byte)?;
    Some(out)
}

#[test]
fn vpstates_with_a_gap_are_refused() {
    const HDR: usize = 0x40;
    const STRIDE: usize = 0x110;
    // Absent entries at the end, as on the P100: three present, mask 7, entries 0 to 2.
    let out = vpstate_group(&[0, 5, 15, 0xff, 0xff]).unwrap();
    assert_eq!((out[4], out[8]), (3, 0b111));
    for entry in 0..5 {
        let present = u8::from(entry < 3);
        assert_eq!(out[HDR + entry * STRIDE], 3 * present);
        assert_eq!(out[HDR + entry * STRIDE + 0x0c], entry as u8 * present);
    }
    assert!(vpstate_group(&[0xff, 0xff]).is_some_and(|out| (out[4], out[8]) == (0, 0)));
    // An absent entry before a present one: the mask would name the wrong entries.
    assert_eq!(vpstate_group(&[0, 0xff, 15]), None);
    assert_eq!(vpstate_group(&[0xff, 0, 5]), None);
}

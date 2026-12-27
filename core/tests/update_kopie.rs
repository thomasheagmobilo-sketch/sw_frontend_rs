//! Kopieren eines Firmwarebilds in den Flash, gegen einen nachgebildeten Flash-Baustein
use corelib::copy_image;

const PLATZ: usize = 4096;

/// Nimmt wie der STM32H7 nur ausgerichtete 32-Byte-Worte und jede Stelle nur einmal
struct Flash {
    mem: Vec<u8>,
    beschrieben: Vec<bool>,
}

impl Flash {
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Option<()> {
        let bereich = offset as usize..offset as usize + bytes.len();
        if !bereich.start.is_multiple_of(32) || !bytes.len().is_multiple_of(32) {
            return None;
        }
        if self.beschrieben.get(bereich.clone())?.iter().any(|b| *b) {
            return None;
        }
        self.mem[bereich.clone()].copy_from_slice(bytes);
        self.beschrieben[bereich].fill(true);
        Some(())
    }
}

fn kopiere(groesse: usize) -> (Option<u32>, Vec<u8>, Vec<u8>) {
    let bild: Vec<u8> = (0..groesse).map(|i| (i % 251) as u8).collect();
    let mut rest = &bild[..];
    let mut flash = Flash {
        mem: vec![0xff; PLATZ],
        beschrieben: vec![false; PLATZ],
    };
    let ergebnis = copy_image(
        |puffer| {
            let n = rest.len().min(puffer.len());
            puffer[..n].copy_from_slice(&rest[..n]);
            rest = &rest[n..];
            Some(n)
        },
        |offset, bytes| flash.write(offset, bytes),
    );
    (ergebnis, bild, flash.mem)
}

#[test]
fn jede_groesse_kommt_vollstaendig_an() {
    for groesse in 0..=PLATZ {
        let (ergebnis, bild, mem) = kopiere(groesse);
        assert_eq!(ergebnis, Some(groesse as u32), "Größe {groesse}");
        assert_eq!(&mem[..groesse], &bild[..], "Größe {groesse}");
        assert!(mem[groesse..].iter().all(|b| *b == 0xff), "Rest {groesse}");
    }
}

#[test]
fn zu_gross_und_lesefehler_werden_gemeldet() {
    assert_eq!(kopiere(PLATZ + 1).0, None);
    assert_eq!(copy_image(|_| None, |_, _| Some(())), None);
}

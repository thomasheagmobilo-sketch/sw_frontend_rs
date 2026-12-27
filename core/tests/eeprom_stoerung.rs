//! Störungen auf der Leitung zum EEPROM und Stromausfall mitten im Schreiben.
use corelib::{
    persist, CoreError, Eeprom, EepromTopic, EepromTrait, PersistenceId, PersistenceItem,
};
use std::{cell::RefCell, rc::Rc};

#[derive(Default)]
struct Inhalt {
    daten: Vec<u8>,
    /// Zähler der Lesezugriffe und der Zugriffe, die scheitern bzw. falsche Daten liefern
    lesen: usize,
    lesefehler: Option<usize>,
    falsch: Option<usize>,
    /// Nach so vielen Schreibzugriffen fällt der Strom aus
    strom: Option<usize>,
}

#[derive(Clone)]
struct Chip(Rc<RefCell<Inhalt>>);

impl EepromTrait for Chip {
    fn write_byte(&mut self, a: u32, d: u8) -> Result<(), CoreError> {
        self.write_page(a, &[d])
    }
    fn write_page(&mut self, a: u32, d: &[u8]) -> Result<(), CoreError> {
        let mut i = self.0.borrow_mut();
        if let Some(rest) = i.strom {
            if rest == 0 {
                return Err(CoreError::EepromOrI2c1);
            }
            i.strom = Some(rest - 1);
        }
        let a = a as usize;
        i.daten[a..a + d.len()].copy_from_slice(d);
        Ok(())
    }
    fn read_byte(&mut self, a: u32) -> Result<u8, CoreError> {
        let mut d = [0];
        self.read_data(a, &mut d)?;
        Ok(d[0])
    }
    fn read_data(&mut self, a: u32, d: &mut [u8]) -> Result<(), CoreError> {
        let mut i = self.0.borrow_mut();
        i.lesen += 1;
        let nr = i.lesen - 1;
        if i.lesefehler == Some(nr) {
            return Err(CoreError::EepromOrI2c1);
        }
        let a = a as usize;
        d.copy_from_slice(&i.daten[a..a + d.len()]);
        if i.falsch == Some(nr) {
            d[0] ^= 0x10;
        }
        Ok(())
    }
}

type Werte = Vec<(u16, [u8; 4])>;

fn oeffne(chip: &Chip) -> Option<Eeprom<Chip>> {
    // wie idle_loop.rs
    (0..corelib::EEPROM_TRIES)
        .find_map(|_| Eeprom::new(chip.clone(), persist::profile_always_0).ok())
}
fn lade(chip: &Chip) -> Werte {
    chip.0.borrow_mut().lesen = 0;
    let mut e = oeffne(chip).expect("EEPROM nicht erreichbar");
    e.iter_over(EepromTopic::ConfigValues)
        .map(|i| (i.id as u16, i.data))
        .collect()
}

/// Profil 0 und Profil 2 mit verschiedenen Werten, Profil 2 aktiv
fn gefuellt() -> Chip {
    let chip = Chip(Rc::new(RefCell::new(Inhalt {
        daten: vec![0xff; 8192],
        ..Default::default()
    })));
    let mut e = oeffne(&chip).unwrap();
    for (id, v) in [
        (PersistenceId::Volume, 11.0),
        (PersistenceId::McCready, 1.1),
        (PersistenceId::PilotWeight, 81.0),
    ] {
        e.write_item(PersistenceItem::from_f32(id, v)).unwrap();
    }
    e.write_item(PersistenceItem::from_u8(PersistenceId::UserProfile, 2))
        .unwrap();
    for (id, v) in [
        (PersistenceId::McCready, 2.2),
        (PersistenceId::WaterBallast, 122.0),
        (PersistenceId::Bugs, 1.2),
    ] {
        e.write_item(PersistenceItem::from_f32(id, v)).unwrap();
    }
    chip
}

#[test]
fn ein_lesefehler_verliert_keine_einstellung() {
    let chip = gefuellt();
    let soll = lade(&chip);
    let zugriffe = chip.0.borrow().lesen;
    assert!(
        soll.len() >= 4 && zugriffe > 50,
        "{} {zugriffe}",
        soll.len()
    );
    for nr in 0..zugriffe {
        chip.0.borrow_mut().lesefehler = Some(nr);
        assert_eq!(lade(&chip), soll, "Fehler beim Lesezugriff {nr}");
    }
}

#[test]
fn eine_gestoerte_kennung_loescht_nicht_alles() {
    let chip = gefuellt();
    let soll = lade(&chip);
    chip.0.borrow_mut().falsch = Some(0);
    let _ = lade(&chip);
    chip.0.borrow_mut().falsch = None;
    assert_eq!(lade(&chip), soll);
}

/// Bricht das Zurücksetzen an beliebiger Stelle ab, darf jeder Wert nur der alte oder der neue
/// sein, nie ein Rest, der vorher als "nicht gespeichert" galt.
#[test]
fn stromausfall_beim_zuruecksetzen() {
    let mut fertig = false;
    for n in 0..200 {
        let chip = gefuellt();
        let alt = lade(&chip);
        let voll = gefuellt();
        oeffne(&voll).unwrap().restore_standard().unwrap();
        let neu = lade(&voll);
        assert_ne!(alt, neu);
        let mut e = oeffne(&chip).unwrap();
        chip.0.borrow_mut().strom = Some(n);
        fertig = e.restore_standard().is_ok();
        chip.0.borrow_mut().strom = None;
        for w in lade(&chip) {
            assert!(
                alt.contains(&w) || neu.contains(&w),
                "Abbruch nach {n} Schreibzugriffen: Rest {w:?}"
            );
        }
        if fertig {
            assert_eq!(lade(&chip), neu);
            break;
        }
    }
    assert!(fertig);
}

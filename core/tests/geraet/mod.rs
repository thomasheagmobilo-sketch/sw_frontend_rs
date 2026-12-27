//! Zufallsprobe des ganzen Geräts: Tasten, Drehgeber, Menüs, CAN, NMEA, Schalter und Neustarts
//! laufen gegen Controller, Anzeige und die echte EEPROM-Verwaltung auf einem Speicherbaustein im
//! Arbeitsspeicher. Feste Startwerte, damit sich jeder Fund wiederholen lässt.
//!
//! Verlangt wird: keine Panik, jede erreichbare Seite lässt sich zeichnen, und nach einem Neustart
//! gelten dieselben Einstellungen wie davor.
use corelib::*;
use std::{
    cell::{Cell, RefCell},
    collections::HashSet,
    rc::Rc,
};

use crate::{dev_const::DEVICE_CONST, seiten::*, BREITE, HOEHE};

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    fn below(&mut self, n: u64) -> u64 {
        (self.next() >> 16) % n
    }
}

thread_local! {
    /// Nach so vielen Schreibzugriffen ist der Strom weg: alles Weitere kommt nicht mehr an
    static STROM: Cell<Option<usize>> = const { Cell::new(None) };
}

/// Speicherbaustein, überlebt den Neustart
#[derive(Clone)]
struct Chip(Rc<RefCell<Vec<u8>>>);
impl EepromTrait for Chip {
    fn write_byte(&mut self, a: u32, d: u8) -> Result<(), CoreError> {
        self.write_page(a, &[d])
    }
    fn write_page(&mut self, a: u32, d: &[u8]) -> Result<(), CoreError> {
        match STROM.get() {
            Some(0) => return Ok(()),
            Some(n) => STROM.set(Some(n - 1)),
            None => (),
        }
        let a = a as usize;
        self.0.borrow_mut()[a..a + d.len()].copy_from_slice(d);
        Ok(())
    }
    fn read_byte(&mut self, a: u32) -> Result<u8, CoreError> {
        Ok(self.0.borrow()[a as usize])
    }
    fn read_data(&mut self, a: u32, d: &mut [u8]) -> Result<(), CoreError> {
        let a = a as usize;
        d.copy_from_slice(&self.0.borrow()[a..a + d.len()]);
        Ok(())
    }
}

struct Geraet {
    cm: CoreModel,
    cc: CoreController,
    view: CoreView<Screen<BREITE, HOEHE>>,
    eeprom: Eeprom<Chip>,
    to_app: PPersistenceItems,
    idle: CIdleEvents,
    tx: CTxFrames<10>,
    ms: u16,
    /// Bis dahin wartet die Hauptschleife auf das EEPROM (10 ms je Seite) und holt keine Aufträge
    uhr: u32,
    frei: u32,
    laden: Vec<PersistenceItem>,
    /// Ladeauftrag: kommt erst dran, wenn keine anderen Aufträge mehr warten (idle_loop.rs)
    vorgemerkt: Option<u8>,
    /// Über CAN gesendet
    gesendet: Vec<Frame>,
    /// Aufträge zum Neuladen gehen verloren (volle Warteschlange)
    laden_verloren: bool,
    neustart: bool,
}

impl Geraet {
    fn start(chip: &Chip) -> Self {
        let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
        let (p_idle, idle) = Box::leak(Box::new(QIdleEvents::new())).split();
        let (to_app, c_pers) = Box::leak(Box::new(QPersistenceItems::new())).split();
        let (p_tx, tx) = Box::leak(Box::new(QTxFrames::<10>::new())).split();
        let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
        let eeprom = Eeprom::new(chip.clone(), persist::profile_always_0)
            .ok()
            .unwrap();
        cc.recalc_glider(&mut cm);
        let view = CoreView::new(Screen::<BREITE, HOEHE>::new(), &cm);
        let mut g = Geraet {
            cm,
            cc,
            view,
            eeprom,
            to_app,
            idle,
            tx,
            ms: 0,
            uhr: 0,
            frei: 0,
            laden: vec![],
            vorgemerkt: None,
            gesendet: vec![],
            laden_verloren: false,
            neustart: false,
        };
        g.lade(0);
        g.warte(300);
        g
    }
    fn lade(&mut self, nummer: u8) {
        self.laden = self.eeprom.iter_over(EepromTopic::ConfigValues).collect();
        self.laden.push(PersistenceItem::loaded(nummer));
        self.laden.reverse();
    }
    /// Ablauf der Hauptschleife (idle_loop.rs) und des 1-ms-Takts
    fn warte(&mut self, ms: u32) {
        for _ in 0..ms {
            if self.to_app.ready() {
                if let Some(i) = self.laden.pop() {
                    let _ = self.to_app.enqueue(i);
                }
            }
            self.ms = self.ms.wrapping_add(1);
            self.uhr += 1;
            self.cc.tick_1ms(self.ms, &mut self.cm);
            // Die Hauptschleife lädt erst zu Ende, bevor sie weitere Aufträge annimmt
            while self.laden.is_empty() && self.uhr >= self.frei {
                let Some(e) = self.idle.dequeue() else {
                    if let Some(n) = self.vorgemerkt.take() {
                        self.lade(n);
                        self.frei = self.uhr + 50;
                    }
                    break;
                };
                self.auftrag(e);
            }
            while let Some(f) = self.tx.dequeue() {
                self.gesendet.push(f);
            }
        }
    }
    fn auftrag(&mut self, e: IdleEvent) {
        let dauer = match e {
            IdleEvent::SetEepromItem(i) => {
                self.eeprom.write_item_retry(i, &mut || ()).unwrap();
                20
            }
            IdleEvent::ClearEepromItems(l) => {
                self.eeprom.delete_items_list_retry(l, &mut || ()).unwrap();
                100
            }
            IdleEvent::RestoreEepromItems(_) if self.laden_verloren => 0,
            IdleEvent::RestoreEepromItems(nummer) => {
                self.vorgemerkt = Some(nummer);
                0
            }
            IdleEvent::RestoreToSandardProfile => {
                let _ = self.eeprom.restore_standard(&mut || ());
                400
            }
            IdleEvent::ResetDevice(_) => {
                self.neustart = true;
                0
            }
            _ => 0,
        };
        self.frei = self.uhr + dauer;
    }
    fn setze(&mut self, id: PersistenceId, wert: f32, echo: Echo) {
        persist::persist_set(&mut self.cc, &mut self.cm, Variant::F32(wert), id, echo);
    }
    fn wechsle(&mut self, profil: u8) {
        self.cm.config.user_profile = profil;
        persist::user_profile(&mut self.cm, &mut self.cc);
    }
    /// GPS meldet Stillstand und dieses Datum
    fn am_boden(&mut self, tag: u8) {
        self.cm.sensor.gps_state = GpsState::PosAvail;
        self.cm.sensor.gps_speed_valid = true;
        let jetzt = DateTime::from_vals(2026, 12, tag, 9, 0, 0);
        persist::set_date_time(&mut self.cm, &mut self.cc, jetzt);
    }
    /// Einstellung `id` über CAN
    fn can_wert(&mut self, id: u16, wert: f32) {
        let mut d = [0u8; 8];
        d[..2].copy_from_slice(&id.to_le_bytes());
        d[4..].copy_from_slice(&wert.to_le_bytes());
        let f = Frame::generic(CanFrame::from_slice(0x412, &d), 2);
        self.cc.read_can_frame(&mut self.cm, &f);
    }
    fn zeichne(&mut self) {
        self.view.prepare(&mut self.cm);
        self.view.draw().unwrap();
    }
    /// Alle dauerhaft gespeicherten Einstellungen als Text
    fn einstellungen(&self) -> Vec<String> {
        let (c, k, g) = (&self.cm.config, &self.cm.control, &self.cm.glider_data);
        let b = &g.basic_glider_data;
        vec![
            format!("Lautstärke {}", c.volume),
            format!("Alarmlautstärke {}", k.alarm_volume),
            format!("MacCready {}", c.mc_cready.to_m_s()),
            format!("Ballast {}", g.water_ballast.to_kg()),
            format!("Pilot {}", g.pilot_weight.to_kg()),
            format!("Mücken {}", g.bugs()),
            format!("Muster {}", c.glider_idx),
            format!(
                "Polare {:?} {} {} {}",
                b.polar_values, b.empty_mass, b.max_ballast, b.reference_weight
            ),
            format!(
                "Thema hell {}",
                core::ptr::eq(c.theme, &DEVICE_CONST.bright_theme)
            ),
            format!("QNH {}", self.cm.sensor.pressure_altitude.qnh().to_hpa()),
            format!("Seite {:?}", c.base_display),
            format!("Zeiten {} {}", c.av2_climb_rate_tc, c.av_speed_to_fly_tc),
            format!("Kreisen {}", c.circle_hysteresis_tc),
            format!(
                "Felder Vario {} {} {}",
                c.info1_vario as u8, c.info2_vario as u8, c.info3_vario as u8
            ),
            format!(
                "Felder Sollfahrt {} {} {}",
                c.info1_stf as u8, c.info2_stf as u8, c.info3_stf as u8
            ),
            format!(
                "Mitte {} {}",
                c.center_circling as u8, c.center_straight as u8
            ),
            format!("Drehung {}", k.rotation as u8),
            format!("Ton {} {:?}", c.snd_center_freq, c.snd_stf_mode),
            format!("Symbol {}", c.glider_symbol),
            format!("Akku {} {}", c.battery_good, c.battery_low),
            format!(
                "Grenzen {} {}",
                c.stf_upper_limit.to_m_s(),
                c.stf_lower_limit.to_m_s()
            ),
            format!(
                "Skala {} {}",
                c.vario_upper_limit.to_m_s(),
                c.vario_lower_limit.to_m_s()
            ),
            format!(
                "Einheiten {:?} {} {}",
                c.unit_horizontal_speed, c.unit_vertical_speed as u8, c.unit_height as u8
            ),
            format!("Vereinsmodus {}", c.club_mode),
            format!("Pfeil {}", k.energy_arrow_mult),
            format!("Netto {}", k.vario_netto_mode as u8),
            format!("Profil {}", c.user_profile),
        ]
    }
}

/// Kein CAN-, NMEA- oder EEPROM-Wert darf eine Einstellung aus dem Bereich ihres Editors bringen
fn pruefe_bereiche(g: &Geraet) {
    let (c, d) = (&g.cm.config, &g.cm.glider_data);
    let b = &d.basic_glider_data;
    let mut werte = vec![
        ("MacCready", c.mc_cready.to_m_s(), 0.0, 10.3),
        ("Pilot", d.pilot_weight.to_kg(), 0.0, 250.0),
        ("Mücken", d.bugs(), 1.0, 1.5),
        ("Höchstballast", b.max_ballast, 0.0, 350.0),
        ("Leermasse", b.empty_mass, 5.0, 850.0),
        ("Bezugsmasse", b.reference_weight, 100.0, 1000.0),
        (
            "QNH",
            g.cm.sensor.pressure_altitude.qnh().to_hpa(),
            850.0,
            1100.0,
        ),
        ("Akku gut", c.battery_good, 7.0, 15.0),
        ("Akku leer", c.battery_low, 7.0, 15.0),
        ("Ton", c.snd_center_freq, 500.0, 1000.0),
        ("Pfeil", g.cm.control.energy_arrow_mult, 0.0, 10.0),
        ("Sollfahrt oben", c.stf_upper_limit.to_m_s(), 0.0, 26.0),
        ("Sollfahrt unten", c.stf_lower_limit.to_m_s(), -26.0, 0.0),
        ("Skala oben", c.vario_upper_limit.to_m_s(), -10.3, 10.3),
        ("Skala unten", c.vario_lower_limit.to_m_s(), -10.3, 10.3),
        ("Abfluss", g.cc.drain_control.flow_rate_offset, 1.0, 200.0),
        (
            "Abflusssteigung",
            g.cc.drain_control.flow_rate_slope,
            -1.0,
            1.0,
        ),
    ];
    for p in b.polar_values {
        werte.push(("Polare v", p[0], 30.0, 250.0));
        werte.push(("Polare Sinken", p[1], -15.0, 0.0));
    }
    for (name, wert, min, max) in werte {
        assert!(
            (min..=max).contains(&wert),
            "{name} = {wert}, erlaubt {min}..{max}"
        );
    }
}

const TASTEN: [KeyEvent; 8] = [
    KeyEvent::Rotary1Left,
    KeyEvent::Rotary1Right,
    KeyEvent::Rotary2Left,
    KeyEvent::Rotary2Right,
    KeyEvent::Rotary2Right,
    KeyEvent::BtnEnc,
    KeyEvent::BtnEnc,
    KeyEvent::BtnEncS3,
];

fn bedienung(start: u64, runden: u32, seiten: &mut HashSet<String>, werte: &mut HashSet<String>) {
    let mut rng = Rng(start);
    let chip = Chip(Rc::new(RefCell::new(vec![0xff; 0x1000])));
    let mut g = Geraet::start(&chip);
    let mut letzte = std::collections::VecDeque::new();
    for runde in 0..runden {
        for _ in 0..60 {
            let t = TASTEN[rng.below(TASTEN.len() as u64) as usize];
            letzte.push_back(t);
            if letzte.len() > 60 {
                letzte.pop_front();
            }
            g.cc.event_handler(Event::KeyItem(t), &mut g.cm);
            let pause = match rng.below(20) {
                0 => 3000,
                1..=3 => 400,
                _ => 20,
            };
            g.warte(pause);
            seiten.insert(format!(
                "{:?} {:?} {:?}",
                g.cm.config.base_display,
                g.cm.config.overlay1_display,
                g.cm.config.overlay2_display
            ));
            if rng.below(10) == 0 {
                g.zeichne();
            }
            if g.neustart {
                g = Geraet::start(&chip);
            }
        }
        // Alle Editoren und Menüs schließen von selbst, dann ist alles gespeichert
        g.warte(70_000);
        let vorher = g.einstellungen();
        let laeuft_ab = g.cc.drain_control.is_flowing();
        werte.extend(vorher.iter().cloned());
        g = Geraet::start(&chip);
        // Begrenzungen laufen jede Sekunde
        g.warte(2500);
        let nachher = g.einstellungen();
        let mut anders: Vec<_> = vorher
            .iter()
            .zip(&nachher)
            .filter(|(a, b)| a != b)
            .collect();
        if laeuft_ab || g.cc.drain_control.pin_function() as u8 != 0 {
            // Der Ablassschalter ist belegt: Der Ballast nimmt weiter ab, kein Verlust
            anders.retain(|(a, _)| !a.starts_with("Ballast"));
        }
        assert!(
            anders.is_empty(),
            "Start {start:#x}, Runde {runde}: vor/nach Neustart {anders:#?}\nletzte Tasten {letzte:?}"
        );
    }
}

#[test]
fn einstellungen_ueberleben_den_neustart() {
    let runden = std::env::var("RUNDEN")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(15);
    let (mut seiten, mut werte) = (HashSet::new(), HashSet::new());
    let zahl = std::env::var("SAAT")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(8);
    for s in 1..=zahl {
        bedienung(0x0411_2026_1227_0000 + s, runden, &mut seiten, &mut werte);
    }
    // Die Probe taugt nur, wenn sie wirklich herumkommt: jede Zeile hat mehrere Werte gesehen
    let mut fest = vec![];
    for zeile in Geraet::start(&Chip(Rc::new(RefCell::new(vec![0xff; 0x1000])))).einstellungen() {
        let name = zeile.split(' ').next().unwrap().to_string();
        if werte
            .iter()
            .filter(|w| w.split(' ').next() == Some(&name))
            .count()
            < 2
        {
            fest.push(zeile);
        }
    }
    println!(
        "{} Lagen, {} Werte, nie verstellt: {fest:?}",
        seiten.len(),
        werte.len()
    );
    assert!(seiten.len() > 12, "{seiten:?}");
}

/// Verstellt und sofort danach das Profil gewechselt: Der Wert gehört noch zum alten Profil
#[test]
fn profilwechsel_direkt_nach_dem_verstellen() {
    let chip = Chip(Rc::new(RefCell::new(vec![0xff; 0x1000])));
    let mut g = Geraet::start(&chip);
    let wechsel = |g: &mut Geraet, profil: u8| {
        g.cm.config.user_profile = profil;
        persist::user_profile(&mut g.cm, &mut g.cc);
        g.warte(1500);
    };
    let muecken = |g: &mut Geraet, wert: f32| {
        persist::persist_set(
            &mut g.cc,
            &mut g.cm,
            Variant::F32(wert),
            PersistenceId::Bugs,
            Echo::None,
        )
    };
    wechsel(&mut g, 1);
    muecken(&mut g, 1.10);
    g.warte(1500);
    wechsel(&mut g, 2);
    muecken(&mut g, 1.20);
    wechsel(&mut g, 1); // innerhalb der Wartezeit bis zum Speichern
    let in_1 = g.cm.glider_data.bugs();
    g = Geraet::start(&chip);
    let in_1_neu = g.cm.glider_data.bugs();
    wechsel(&mut g, 2);
    assert_eq!(
        (in_1, in_1_neu, g.cm.glider_data.bugs()),
        (1.10, 1.10, 1.20)
    );
}

/// Werkseinstellung direkt nach dem Verstellen: Der alte Wert darf nicht wiederkommen
#[test]
fn zuruecksetzen_direkt_nach_dem_verstellen() {
    for loeschen in [persist::factory_reset, persist::delete_config] {
        let chip = Chip(Rc::new(RefCell::new(vec![0xff; 0x1000])));
        let mut g = Geraet::start(&chip);
        persist::persist_set(
            &mut g.cc,
            &mut g.cm,
            Variant::F32(1.20),
            PersistenceId::Bugs,
            Echo::None,
        );
        loeschen(&mut g.cm, &mut g.cc);
        g.warte(1500);
        assert_eq!(g.cm.glider_data.bugs(), 1.0);
        assert_eq!(Geraet::start(&chip).cm.glider_data.bugs(), 1.0);
    }
}

/// Wert für einen CAN-Frame oder EEPROM-Eintrag: Gift, Zufallsbits, kleine und normale Zahlen
fn vier_bytes(rng: &mut Rng) -> [u8; 4] {
    const GIFT: [f32; 10] = [
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::MAX,
        f32::MIN,
        f32::MIN_POSITIVE,
        1.0e9,
        -1.0e9,
        -1.0,
        0.0,
    ];
    match rng.below(5) {
        0 => GIFT[rng.below(10) as usize].to_le_bytes(),
        1 => (rng.next() as u32).to_le_bytes(),
        2 => (rng.below(12) as u32).to_le_bytes(),
        3 => (rng.below(256) as u32).to_le_bytes(),
        _ => ((rng.below(20_001) as f32 - 1.0e4) * 0.05).to_le_bytes(),
    }
}

fn can(rng: &mut Rng) -> Frame {
    let mut data = [0u8; 8];
    data[..4].copy_from_slice(&vier_bytes(rng));
    data[4..].copy_from_slice(&vier_bytes(rng));
    let laenge = if rng.below(4) == 0 {
        rng.below(9) as usize
    } else {
        8
    };
    match rng.below(3) {
        0 => {
            // Einstellung über CAN: gültige Kennung, giftiger Wert
            data[0] = rng.below(70) as u8;
            data[1] = if rng.below(10) == 0 {
                rng.next() as u8
            } else {
                0
            };
            data[2] = rng.below(3) as u8;
            Frame::Generic(GenericFrame {
                can_frame: CanFrame::from_slice(0x412, &data[..laenge]),
                generic_id: rng.below(16) as u16,
            })
        }
        1 => Frame::Specific(SpecificFrame {
            can_frame: CanFrame::from_slice(0x120, &data[..laenge]),
            specific_id: rng.below(16) as u16,
            object_id: 2 + rng.below(2) as u16,
        }),
        _ => Frame::Legacy(CanFrame::from_slice(
            0x100 + rng.below(0x60) as u16,
            &data[..laenge],
        )),
    }
}

fn nmea(rng: &mut Rng) -> Vec<u8> {
    let bef = ["MC", "BAL", "BUGS", "QNH", "CIR", "XX"][rng.below(6) as usize];
    let wert = match rng.below(6) {
        0 => "nan".to_string(),
        1 => "-1e38".to_string(),
        2 => "99999999999999999999".to_string(),
        3 => String::new(),
        _ => format!("{:.2}", rng.below(110_000) as f32 * 0.01),
    };
    let satz = match rng.below(4) {
        0 => ["g,s0", "g,s1", "g,rp", "g,rl", "g,ru", "g,rd"][rng.below(6) as usize].to_string(),
        _ => format!("PLARS,H,{bef},{wert}"),
    };
    let summe = satz.bytes().fold(0, |s, b| s ^ b);
    let mut z = format!("${satz}*{summe:02X}\r\n").into_bytes();
    if rng.below(5) == 0 {
        let i = rng.below(z.len() as u64) as usize;
        z[i] = rng.next() as u8;
    }
    if rng.below(20) == 0 {
        z = (0..rng.below(400)).map(|_| rng.next() as u8).collect();
    }
    z
}

/// Alles zugleich, dazu Neustarts mit beschädigtem EEPROM: keine Panik, jede Lage zeichenbar
#[test]
fn alles_zugleich() {
    let runden: u64 = std::env::var("RUNDEN")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(150);
    for r in 0..runden {
        // Ein eigener Startwert je Runde, damit sich ein Fund einzeln wiederholen lässt
        let nur = std::env::var("RUNDE").ok().and_then(|s| s.parse().ok());
        if nur.is_some_and(|n: u64| n != r) {
            continue;
        }
        let lage = std::panic::catch_unwind(|| alles_runde(r));
        assert!(lage.is_ok(), "Runde {r}");
    }
}

fn alles_runde(r: u64) {
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ (r + 1).wrapping_mul(0x1234_5678_9abc_def1));
    let chip = Chip(Rc::new(RefCell::new(vec![0xff; 0x1000])));
    let mut g = Geraet::start(&chip);
    if r % 2 == 1 {
        // Gültiger Inhalt, aber Werte, die keine Bedienung erzeugt
        for id in 0..60u16 {
            if rng.below(3) == 0 {
                let data = vier_bytes(&mut rng);
                let item = PersistenceItem {
                    id: PersistenceId::from(id),
                    data,
                };
                g.eeprom.write_item(item).unwrap();
            }
        }
        g = Geraet::start(&chip);
        g.zeichne();
    }
    for _ in 0..400 {
        match rng.below(8) {
            0..=2 => {
                let t = TASTEN[rng.below(TASTEN.len() as u64) as usize];
                g.cc.event_handler(Event::KeyItem(t), &mut g.cm);
            }
            3 | 4 => {
                for _ in 0..rng.below(12) {
                    let f = can(&mut rng);
                    g.cc.read_can_frame(&mut g.cm, &f);
                }
            }
            5 => {
                let z = nmea(&mut rng);
                g.cc.nmea_recv_slice(&mut g.cm, &z);
            }
            6 => {
                let p = if rng.below(2) == 0 {
                    PinState::Low
                } else {
                    PinState::High
                };
                let e = [
                    InputPinState::Io1,
                    InputPinState::Io2,
                    InputPinState::Io3,
                    InputPinState::Io4,
                ][rng.below(4) as usize](p);
                g.cc.event_handler(Event::InputItem(e), &mut g.cm);
            }
            _ => while g.cc.nmea_next(&mut g.cm).is_some() {},
        }
        g.warte([1, 5, 20, 120, 1100][rng.below(5) as usize]);
        if rng.below(4) == 0 {
            g.zeichne();
        }
        pruefe_bereiche(&g);
        if g.neustart {
            g = Geraet::start(&chip);
        }
    }
}

/// Die Editoren und die Bereichsprüfung müssen jeden Wert der Polarentabelle zulassen. Sonst
/// ändert schon das Öffnen und Bestätigen eines Editors die Polare.
#[test]
fn polarentabelle_passt_in_die_editoren() {
    use corelib::editable::{Content, Params};
    let mut g = Geraet::start(&Chip(Rc::new(RefCell::new(vec![0xff; 0x1000]))));
    let felder = [
        (Editable::EmptyMass, PersistenceId::EmptyMass),
        (Editable::MaxBallast, PersistenceId::MaxBallast),
        (Editable::ReferenceWeight, PersistenceId::ReferenceWeight),
        (Editable::PolarValueV1, PersistenceId::PolarValueV1),
        (Editable::PolarValueV2, PersistenceId::PolarValueV2),
        (Editable::PolarValueV3, PersistenceId::PolarValueV3),
        (Editable::PolarValueSi1, PersistenceId::PolarValueSi1),
        (Editable::PolarValueSi2, PersistenceId::PolarValueSi2),
        (Editable::PolarValueSi3, PersistenceId::PolarValueSi3),
    ];
    let mut schlecht = vec![];
    for muster in polar_store::POLARS.iter() {
        g.cm.glider_data.basic_glider_data = *muster;
        for (feld, id) in felder {
            let (Content::F32(Some(wert)), Params::F32(p)) =
                (feld.content(&mut g.cm, &mut g.cc), feld.params(&g.cm))
            else {
                panic!("{}", feld.name());
            };
            let erlaubt =
                persist::restore_item(&mut g.cc, &mut g.cm, PersistenceItem::from_f32(id, wert));
            if !(p.min..=p.max).contains(&wert) || erlaubt.is_err() {
                schlecht.push(format!("{} {} {wert}", muster.name, feld.name()));
            }
        }
    }
    assert!(schlecht.is_empty(), "{schlecht:#?}");
}

/// Jedes Einheitenbild muss auf jedem Gerät ins Display passen. Auf dem v1 (320 Zeilen) ragte
/// "fpm x100" eine Zeile hinaus; `draw_img` brach dann mit einer Panik ab, das Gerät startete neu.
#[test]
fn einheitenbild_passt_ins_display() {
    let id = PersistenceId::UnitVerticalSpeed;
    let mut bilder = HashSet::new();
    for unit in [0u8, 1, 2] {
        let mut g = Geraet::start(&Chip(Rc::new(RefCell::new(vec![0xff; 0x1000]))));
        persist::restore_item(&mut g.cc, &mut g.cm, PersistenceItem::from_u8(id, unit)).unwrap();
        g.zeichne();
        bilder.insert(format!("{:?}", g.cm.config.unit_vertical_speed));
    }
    assert_eq!(
        bilder.len(),
        3,
        "nicht alle Einheiten gezeichnet: {bilder:?}"
    );
}

fn leerer_chip() -> Chip {
    Chip(Rc::new(RefCell::new(vec![0xff; 0x1000])))
}

/// Mücken: Standardprofil 1.05, Profil 1 1.10, Profil 2 1.20; Profil 2 ist aktiv
fn drei_profile(chip: &Chip) -> Geraet {
    let mut g = Geraet::start(chip);
    for (profil, wert) in [(0, 1.05), (1, 1.10), (2, 1.20)] {
        g.wechsle(profil);
        g.warte(1500);
        g.setze(PersistenceId::Bugs, wert, Echo::None);
        g.warte(1500);
    }
    g
}

/// Der Profilwechsel kommt zu einem beliebigen Zeitpunkt, auch während die Hauptschleife noch auf
/// das EEPROM wartet: Kein Auftrag darf verloren gehen.
#[test]
fn profilwechsel_waehrend_das_eeprom_schreibt() {
    let mut verloren = vec![];
    for abstand in (0..800).step_by(10) {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        g.setze(PersistenceId::Bugs, 1.3, Echo::None);
        g.setze(PersistenceId::McCready, 1.5, Echo::None);
        g.setze(PersistenceId::PilotWeight, 88.0, Echo::None);
        g.warte(abstand);
        g.wechsle(1);
        g.warte(3000);
        let da = g.cm.glider_data.bugs();
        g = Geraet::start(&chip);
        let neu = (g.cm.glider_data.bugs(), g.cm.config.user_profile);
        if da != 1.10 || neu != (1.10, 1) {
            verloren.push((abstand, da, neu));
        }
    }
    assert!(verloren.is_empty(), "{verloren:?}");
}

/// Zweimal voller Zwischenspeicher mit neuem Muster, dazwischen Zurücksetzen, am Ende der
/// Profilwechsel: der größte Stau
#[test]
fn profilwechsel_beim_groessten_stau() {
    use PersistenceId as P;
    for abstand in (0..700).step_by(20) {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        let voll = |g: &mut Geraet| {
            g.setze(P::Bugs, 1.3, Echo::None);
            persist::persist_set(&mut g.cc, &mut g.cm, Variant::I32(5), P::Glider, Echo::None);
            for (id, w) in [
                (P::PilotWeight, 88.0),
                (P::CenterFrequency, 700.0),
                (P::BatteryGood, 12.0),
                (P::BatteryLow, 11.0),
                (P::McCready, 1.5),
                (P::SoundSpreading, 1.5),
            ] {
                g.setze(id, w, Echo::None);
            }
        };
        voll(&mut g);
        g.warte(abstand);
        // Beides, bevor die Hauptschleife wieder zum Zug kommt
        persist::restore_stanard_proflile(&mut g.cm, &mut g.cc);
        voll(&mut g);
        g.wechsle(1);
        g.warte(3000);
        g = Geraet::start(&chip);
        assert_eq!(
            (g.cm.glider_data.bugs(), g.cm.config.user_profile),
            (1.10, 1),
            "Abstand {abstand} ms"
        );
    }
}

/// Nach dem Profilwechsel meldet NMEA nur den Wert des neuen Profils, nie einen Standardwert, der
/// zwischen Zurücksetzen und Laden kurz gilt.
#[test]
fn nmea_meldet_nach_profilwechsel_den_neuen_wert() {
    let mut g = drei_profile(&leerer_chip());
    while g.cc.nmea_next(&mut g.cm).is_some() {}
    g.setze(PersistenceId::Bugs, 1.3, Echo::Nmea);
    g.warte(100);
    g.wechsle(1);
    let mut aus = vec![];
    for _ in 0..3000 {
        while let Some(s) = g.cc.nmea_next(&mut g.cm) {
            let s = String::from_utf8_lossy(s).to_string();
            if s.contains("BUGS") {
                aus.push(s);
            }
        }
        g.warte(1);
    }
    assert!(!aus.is_empty(), "gar nichts gemeldet");
    assert!(
        aus.iter().all(|s| s.starts_with("$PLARS,L,BUGS,10*")),
        "{aus:?}"
    );
}

/// Ein noch wartender Wert darf das Zurücksetzen auf das Standardprofil nicht überleben
#[test]
fn standardprofil_direkt_nach_dem_verstellen() {
    let chip = leerer_chip();
    let mut g = drei_profile(&chip);
    g.setze(PersistenceId::Bugs, 1.3, Echo::None);
    persist::restore_stanard_proflile(&mut g.cm, &mut g.cc);
    g.warte(3000);
    assert_eq!(g.cm.glider_data.bugs(), 1.05);
    g = Geraet::start(&chip);
    assert_eq!(
        (g.cm.glider_data.bugs(), g.cm.config.user_profile),
        (1.05, 2)
    );
}

fn verein(chip: &Chip) -> Geraet {
    let mut g = drei_profile(chip);
    g.cm.config.club_mode = true;
    g.wechsle(2);
    g.warte(1500);
    let gestern = DateTime::from_vals(2026, 12, 26, 0, 0, 0);
    let datum = gestern.date().as_array_4u8();
    let e = PersistenceItem::from_array_4u8(PersistenceId::Date, datum);
    g.eeprom.write_item(e).unwrap();
    g = Geraet::start(chip);
    g.warte(2000);
    assert!(g.cm.config.club_mode);
    g
}

/// Neuer Tag im Vereinsmodus, während noch ein Wert auf das Speichern wartet
#[test]
fn neuer_tag_im_verein_direkt_nach_dem_verstellen() {
    let chip = leerer_chip();
    let mut g = verein(&chip);
    g.setze(PersistenceId::Bugs, 1.3, Echo::None);
    g.am_boden(27);
    g.warte(3000);
    g = Geraet::start(&chip);
    assert_eq!(
        (g.cm.glider_data.bugs(), g.cm.config.user_profile),
        (1.05, 1)
    );
    // Der eben verstellte Wert gehört noch zu Profil 2
    g.wechsle(2);
    g.warte(3000);
    assert_eq!(g.cm.glider_data.bugs(), 1.3);
}

/// Stromausfall an beliebiger Stelle des täglichen Zurücksetzens: Nach dem Wiedereinschalten am
/// selben Tag gilt trotzdem das Standardprofil.
#[test]
fn stromausfall_beim_neuen_tag_im_verein() {
    let mut falsch = vec![];
    for n in 0.. {
        let chip = leerer_chip();
        let mut g = verein(&chip);
        STROM.set(Some(n));
        g.am_boden(27);
        g.warte(3000);
        let fertig = STROM.get() != Some(0);
        STROM.set(None);
        g = Geraet::start(&chip);
        g.warte(2000);
        g.am_boden(27);
        g.warte(3000);
        let ist = (g.cm.glider_data.bugs(), g.cm.config.user_profile);
        if ist != (1.05, 1) {
            falsch.push((n, ist));
        }
        if fertig {
            assert!(n > 10, "nur {n} Schreibzugriffe");
            break;
        }
    }
    assert!(
        falsch.is_empty(),
        "Abbruch nach n Schreibzugriffen: {falsch:?}"
    );
}

/// Kleinster und größter Wert jedes Zahleneditors gelten sofort und nach dem Neustart, in jeder
/// Einheit. Eine zu enge Bereichsprüfung würde die Eingabe still verwerfen.
#[test]
fn editorgrenzen_ueberleben_den_neustart() {
    use corelib::editable::{Content, Params};
    use Editable as E;
    let felder = [
        E::AlarmVolume,
        E::BatteryGood,
        E::BatteryLow,
        E::CenterFrequency,
        E::McCready,
        E::SoundSpreading,
        E::StfLowerLimit,
        E::StfUpperLimit,
        E::TcCircleHysteresis,
        E::TcClimbRate,
        E::TcSpeedToFly,
        E::VarioUpperLimit,
        E::VarioLowerLimit,
        E::Volume,
        E::EnergyArrowMult,
        E::FlowEmpty,
        E::FlowSlope,
        E::Bugs,
        E::PilotWeight,
        E::WaterBallast,
        E::EmptyMass,
        E::MaxBallast,
        E::ReferenceWeight,
        E::PolarValueV1,
        E::PolarValueV2,
        E::PolarValueV3,
        E::PolarValueSi1,
        E::PolarValueSi2,
        E::PolarValueSi3,
    ];
    let mut falsch = vec![];
    for einheit in 0..3u8 {
        for feld in felder {
            for oben in [false, true] {
                let chip = leerer_chip();
                let mut g = Geraet::start(&chip);
                for id in [
                    PersistenceId::UnitVerticalSpeed,
                    PersistenceId::UnitHorizontalSpeed,
                ] {
                    persist::persist_set(
                        &mut g.cc,
                        &mut g.cm,
                        Variant::U8(einheit),
                        id,
                        Echo::None,
                    );
                }
                g.warte(1500);
                let Params::F32(p) = feld.params(&g.cm) else {
                    panic!("{} ist kein Zahleneditor", feld.name());
                };
                let soll = if oben { p.max } else { p.min };
                feld.set_content(&mut g.cm, &mut g.cc, Content::F32(Some(soll)));
                let mut ist = vec![];
                for neu in [false, true] {
                    if neu {
                        g.warte(1500);
                        g = Geraet::start(&chip);
                    }
                    let Content::F32(Some(w)) = feld.content(&mut g.cm, &mut g.cc) else {
                        panic!("{}", feld.name());
                    };
                    ist.push(w);
                }
                if ist
                    .iter()
                    .any(|w| (w - soll).abs() > 1e-3 * soll.abs().max(1.0))
                {
                    falsch.push(format!(
                        "Einheit {einheit} {} soll {soll} ist {ist:?}",
                        feld.name()
                    ));
                }
            }
        }
    }
    assert!(falsch.is_empty(), "{falsch:#?}");
}

/// Unendlich und NaN werden weder übernommen noch gespeichert
#[test]
fn unsinnige_werte_werden_nicht_gespeichert() {
    let chip = leerer_chip();
    let mut g = Geraet::start(&chip);
    g.setze(PersistenceId::PilotWeight, 88.0, Echo::None);
    g.warte(1500);
    for wert in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1.0e9] {
        g.setze(PersistenceId::PilotWeight, wert, Echo::None);
        g.warte(1500);
        assert_eq!(g.cm.glider_data.pilot_weight.to_kg(), 88.0, "{wert}");
        let da = g
            .eeprom
            .iter_over(EepromTopic::ConfigValues)
            .find(|i| i.id == PersistenceId::PilotWeight)
            .map(|i| i.data);
        assert_eq!(da, Some(88.0f32.to_le_bytes()), "{wert} steht im EEPROM");
    }
}

/// Auch extremer Luftdruck gilt sofort und nach dem Neustart
#[test]
fn extremes_qnh_bleibt_erhalten() {
    for hpa in [870.0f32, 1085.0] {
        let chip = leerer_chip();
        let mut g = Geraet::start(&chip);
        g.setze(PersistenceId::Qnh, hpa, Echo::None);
        assert!((g.cm.sensor.pressure_altitude.qnh().to_hpa() - hpa).abs() < 0.1);
        g.warte(1500);
        g = Geraet::start(&chip);
        assert!((g.cm.sensor.pressure_altitude.qnh().to_hpa() - hpa).abs() < 0.1);
    }
}

/// Auch wenn während des Ladens weitere Werte eintreffen, meldet NMEA nie den Standardwert
#[test]
fn nmea_wartet_bis_alles_geladen_ist() {
    use PersistenceId as P;
    let mut falsch = vec![];
    for abstand in (0..600).step_by(20) {
        let mut g = drei_profile(&leerer_chip());
        while g.cc.nmea_next(&mut g.cm).is_some() {}
        for (id, w) in [
            (P::PilotWeight, 88.0),
            (P::CenterFrequency, 700.0),
            (P::BatteryGood, 12.0),
            (P::BatteryLow, 11.0),
            (P::McCready, 1.5),
            (P::SoundSpreading, 1.5),
        ] {
            g.setze(id, w, Echo::None);
        }
        g.setze(P::Bugs, 1.3, Echo::Nmea);
        persist::restore_stanard_proflile(&mut g.cm, &mut g.cc);
        let mut aus = vec![];
        for ms in 0..4000 {
            if ms == abstand {
                g.setze(P::VarioMode, 0.0, Echo::NmeaAndCan);
            }
            while let Some(s) = g.cc.nmea_next(&mut g.cm) {
                let s = String::from_utf8_lossy(s).to_string();
                if s.contains("BUGS") {
                    aus.push(s);
                }
            }
            g.warte(1);
        }
        if aus.len() != 1 || !aus[0].starts_with("$PLARS,L,BUGS,5*") {
            falsch.push((abstand, aus));
        }
    }
    assert!(falsch.is_empty(), "{falsch:?}");
}

/// Kurz nach dem Profilwechsel verstellt: Der neue Wert gilt sofort, bleibt und gehört zum neuen
/// Profil. Das Laden darf ihn nicht überschreiben.
#[test]
fn verstellen_waehrend_das_profil_laedt() {
    let mut falsch = vec![];
    for abstand in (0..800).step_by(5) {
        for standard in [false, true] {
            let chip = leerer_chip();
            let mut g = drei_profile(&chip);
            if standard {
                persist::restore_stanard_proflile(&mut g.cm, &mut g.cc);
            } else {
                g.wechsle(1);
            }
            g.warte(abstand);
            g.setze(PersistenceId::Bugs, 1.4, Echo::None);
            g.warte(3000);
            let da = g.cm.glider_data.bugs();
            g = Geraet::start(&chip);
            let neu = g.cm.glider_data.bugs();
            if (da, neu) != (1.4, 1.4) {
                falsch.push((abstand, standard, da, neu));
            }
        }
    }
    assert!(falsch.is_empty(), "{falsch:?}");
}

/// Zwei Wechsel kurz hintereinander: Werte des übersprungenen Profils dürfen nicht hängen bleiben
#[test]
fn zwei_profilwechsel_kurz_hintereinander() {
    let mut falsch = vec![];
    for abstand in 0..150 {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        g.setze(PersistenceId::McCready, 2.5, Echo::None); // nur in Profil 2 gespeichert
        g.warte(1500);
        g.wechsle(1);
        g.warte(1500);
        let mc = g.cm.config.mc_cready.to_m_s();
        g.wechsle(2);
        g.warte(abstand);
        g.wechsle(1);
        g.warte(3000);
        let ist = (g.cm.config.mc_cready.to_m_s(), g.cm.glider_data.bugs());
        if ist != (mc, 1.10) {
            falsch.push((abstand, ist));
        }
    }
    assert!(falsch.is_empty(), "{falsch:?}");
}

/// Die Einstellung der Sensorbox geht nach der Wartezeit genau einmal über CAN hinaus
#[test]
fn fernwert_wird_einmal_gesendet() {
    use corelib::{editable::Content, CanConfigId, RemoteConfig};
    let mut g = Geraet::start(&leerer_chip());
    let id = CanConfigId::SensTiltRoll;
    g.cm.control.editor.content = Content::F32(Some(2.0));
    let soll = g.cm.can_frame_remote_config(id, RemoteConfig::Set).unwrap();
    g.gesendet.clear();
    persist::send_can_config_frame(&mut g.cm, &mut g.cc, id, RemoteConfig::Set);
    let zahl = |g: &Geraet| {
        let gleich = |f: &&Frame| format!("{f:?}") == format!("{soll:?}");
        g.gesendet.iter().filter(gleich).count()
    };
    g.warte(300);
    assert_eq!(zahl(&g), 0, "zu früh");
    g.warte(3000);
    assert_eq!(zahl(&g), 1);
}

/// Geht der Auftrag zum Neuladen verloren, läuft nach 10 s alles normal weiter. Bis dahin wird ein
/// geladener Ballast nicht nach einem Muster begrenzt, das noch gar nicht geladen ist.
#[test]
fn verlorener_ladeauftrag_haelt_nichts_dauerhaft_auf() {
    let chip = leerer_chip();
    let mut g = Geraet::start(&chip);
    g.warte(5000);
    g.laden_verloren = true;
    g.wechsle(0);
    let max = g.cm.glider_data.basic_glider_data.max_ballast;
    g.cm.glider_data.water_ballast = Mass::from_kg(max + 50.0);
    g.warte(9000);
    assert_eq!(g.cm.glider_data.water_ballast.to_kg(), max + 50.0);
    g.warte(4000);
    assert_eq!(g.cm.glider_data.water_ballast.to_kg(), max);

    g.wechsle(0);
    g.setze(PersistenceId::Bugs, 1.3, Echo::None);
    g.warte(13_000);
    assert_eq!(Geraet::start(&chip).cm.glider_data.bugs(), 1.3);
}

/// Während des Ladens Muster, Leermasse und Ballast verstellt: Das Muster setzt die ganze Polare
/// und die Ballastgrenze, es muss also zuerst wieder gelten.
#[test]
fn muster_waehrend_des_ladens_verstellt() {
    let grenze = |i: usize| polar_store::from_raw_idx(i).max_ballast;
    let ohne = (0..100).find(|i| grenze(*i) == 0.0).unwrap();
    let mit = (0..100).find(|i| grenze(*i) >= 150.0).unwrap();
    let chip = leerer_chip();
    let mut g = Geraet::start(&chip);
    let muster = |g: &mut Geraet, i: usize| {
        let wert = Variant::I32(i as i32);
        persist::persist_set(
            &mut g.cc,
            &mut g.cm,
            wert,
            PersistenceId::Glider,
            Echo::None,
        );
    };
    muster(&mut g, ohne);
    g.warte(1500);
    g.wechsle(0);
    g.cm.glider_data.basic_glider_data.max_ballast = 150.0;
    g.setze(PersistenceId::WaterBallast, 120.0, Echo::None);
    muster(&mut g, mit);
    g.setze(PersistenceId::EmptyMass, 321.0, Echo::None);
    let pruefe = |g: &Geraet| {
        let d = &g.cm.glider_data;
        assert_eq!(g.cm.config.glider_idx as usize, mit);
        assert_eq!(d.basic_glider_data.empty_mass, 321.0);
        assert_eq!(d.water_ballast.to_kg(), 120.0);
    };
    g.warte(3000);
    pruefe(&g);
    pruefe(&Geraet::start(&chip));
}

/// Zurücksetzen und Profilwechsel: Im Regler gilt ohne Neustart dasselbe wie danach
#[test]
fn zuruecksetzen_gilt_auch_im_regler() {
    use PersistenceId as P;
    let regler = |g: &Geraet| {
        let cc = &g.cc;
        (
            (
                cc.drain_control.flow_rate_offset,
                cc.drain_control.flow_rate_slope,
                cc.drain_control.pin_function() as u8,
                cc.drain_control.is_flowing(),
            ),
            cc.flash_control.pin_function() as u8,
            cc.speed_to_fly_control.pin_function() as u8,
            cc.speed_to_fly_control.vario_mode() as u8,
            cc.gear_alarm_control.gear_pin_function() as u8,
            cc.gear_alarm_control.airbrakes_pin_function() as u8,
            cc.gear_alarm_control.gear_pin_mode() as u8,
        )
    };
    let mut falsch = vec![];
    for art in ["loeschen", "werk", "standard", "wechsel1", "wechsel2"] {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        for (id, wert) in [
            (P::DrainPinConfig, 2),
            (P::FlashControl, 1),
            (P::SpeedToFlyPinConfig, 1),
            (P::GearPinConfig, 1),
            (P::AirbrakesPinConfig, 1),
            (P::GearAlarmMode, 0),
        ] {
            let v = Variant::U8(wert);
            persist::persist_set(&mut g.cc, &mut g.cm, v, id, Echo::None);
        }
        g.warte(1500);
        for (id, wert) in [
            (P::FlowEmpty, 90.0),
            (P::FlowSlope, 0.5),
            (P::TcClimbRate, 60.0),
            (P::TcSpeedToFly, 20.0),
        ] {
            g.setze(id, wert, Echo::None);
        }
        let Geraet { cm, cc, .. } = &mut g;
        cc.speed_to_fly_control.set_state(cm, PinState::Low);
        g.warte(1500);
        neu_laden(&mut g, art);
        g.warte(3000);
        let mut n = Geraet::start(&chip);
        let Geraet { cm, cc, .. } = &mut n;
        cc.speed_to_fly_control.set_state(cm, PinState::Low);
        let (da, neu) = (regler(&g), regler(&n));
        if da != neu {
            falsch.push((art, da, neu));
        }
    }
    assert!(falsch.is_empty(), "(da, nach Neustart) {falsch:#?}");
}

/// Nach dem Werksreset neu eingestellt: Die Schalter stehen noch, wie sie standen, und wirken sofort
#[test]
fn schalterstellung_ueberlebt_den_werksreset() {
    use PersistenceId as P;
    let chip = leerer_chip();
    let mut g = drei_profile(&chip);
    let Geraet { cm, cc, .. } = &mut g;
    cc.speed_to_fly_control.set_state(cm, PinState::Low);
    cc.gear_alarm_control.set_gear_pin_state(cm, PinState::Low);
    cc.gear_alarm_control
        .set_airbrakes_pin_state(cm, PinState::Low);
    neu_laden(&mut g, "werk");
    g.warte(3000);
    assert!(!g.cc.gear_alarm_control.is_audible());
    for (id, wert) in [
        (P::SpeedToFlyPinConfig, 1),
        (P::GearPinConfig, 1),
        (P::AirbrakesPinConfig, 1),
    ] {
        let v = Variant::U8(wert);
        persist::persist_set(&mut g.cc, &mut g.cm, v, id, Echo::None);
    }
    g.warte(1500);
    assert!(g.cc.speed_to_fly_control.vario_mode() == VarioMode::SpeedToFly);
    assert!(g.cc.gear_alarm_control.is_audible());
}

/// Zweiter Profilwechsel im Ladefenster schaltet den Vereinsmodus ab
#[test]
fn vereinsmodus_uebersteht_zwei_wechsel() {
    let mut falsch = vec![];
    for abstand in (0..600).step_by(10) {
        let chip = leerer_chip();
        let mut g = verein(&chip);
        g.wechsle(1);
        g.warte(abstand);
        g.wechsle(2);
        g.warte(3000);
        if !g.cm.config.club_mode || !Geraet::start(&chip).cm.config.club_mode {
            falsch.push(abstand);
        }
    }
    assert!(falsch.is_empty(), "Abstände in ms: {falsch:?}");
}

/// Ablassen läuft beim Profilwechsel weiter: Anzeige und Speicher bleiben beim echten Ballast
#[test]
fn ablassen_laeuft_beim_profilwechsel_weiter() {
    let mit = (0..100)
        .find(|i| polar_store::from_raw_idx(*i).max_ballast >= 200.0)
        .unwrap();
    let mut falsch = vec![];
    for abstand in (0..1000).step_by(3) {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        persist::persist_set(
            &mut g.cc,
            &mut g.cm,
            Variant::I32(mit as i32),
            PersistenceId::Glider,
            Echo::None,
        );
        persist::persist_set(
            &mut g.cc,
            &mut g.cm,
            Variant::U8(1),
            PersistenceId::DrainPinConfig,
            Echo::None,
        );
        g.warte(1500);
        for p in [1, 2] {
            g.wechsle(p);
            g.warte(1500);
            g.setze(PersistenceId::WaterBallast, 190.0, Echo::None);
            g.warte(1500);
        }
        g.warte(abstand);
        let Geraet { cm, cc, .. } = &mut g;
        cc.drain_control.set_state(cm, PinState::Low);
        g.wechsle(1);
        g.warte(3500);
        let da = g.cm.glider_data.water_ballast.to_kg();
        if !(186.0..=190.0).contains(&da) {
            falsch.push((abstand, da));
        }
    }
    assert!(falsch.is_empty(), "{} von 334: {falsch:?}", falsch.len());
}

/// Ballast über CAN während des Ladens
#[test]
fn ballast_waehrend_des_ladens() {
    let mit = (0..100)
        .find(|i| polar_store::from_raw_idx(*i).max_ballast >= 200.0)
        .unwrap();
    let mut falsch = vec![];
    for abstand in (0..600).step_by(5) {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        persist::persist_set(
            &mut g.cc,
            &mut g.cm,
            Variant::I32(mit as i32),
            PersistenceId::Glider,
            Echo::None,
        );
        g.warte(1500);
        g.wechsle(1);
        g.warte(abstand);
        g.setze(PersistenceId::WaterBallast, 190.0, Echo::None);
        g.warte(3000);
        let da = g.cm.glider_data.water_ballast.to_kg();
        let neu = Geraet::start(&chip).cm.glider_data.water_ballast.to_kg();
        if (da, neu) != (190.0, 190.0) {
            falsch.push((abstand, da, neu));
        }
    }
    assert!(falsch.is_empty(), "{falsch:?}");
}

/// Fernwert bei Profilwechsel im Ladefenster
#[test]
fn fernwert_beim_doppelten_wechsel() {
    use corelib::{editable::Content, CanConfigId, RemoteConfig};
    let id = CanConfigId::SensTiltRoll;
    let mut falsch = vec![];
    for a in (0..400).step_by(10) {
        for b in (0..200).step_by(10) {
            let mut g = drei_profile(&leerer_chip());
            g.cm.control.editor.content = Content::F32(Some(2.0));
            let soll = format!(
                "{:?}",
                g.cm.can_frame_remote_config(id, RemoteConfig::Set).unwrap()
            );
            g.wechsle(1);
            g.warte(a);
            g.wechsle(2);
            g.warte(b);
            g.cm.control.editor.content = Content::F32(Some(2.0));
            g.gesendet.clear();
            persist::send_can_config_frame(&mut g.cm, &mut g.cc, id, RemoteConfig::Set);
            g.warte(3000);
            if g.gesendet
                .iter()
                .filter(|f| format!("{f:?}") == soll)
                .count()
                != 1
            {
                falsch.push((a, b));
            }
        }
    }
    assert!(falsch.is_empty(), "{}: {falsch:?}", falsch.len());
}

/// Zufall: mehrere Ladevorgänge und Verstellungen dicht hintereinander. Der zuletzt nach dem
/// letzten Ladeauftrag gesetzte Wert gilt, und Anzeige = Speicher.
#[test]
fn zufall_laden_und_verstellen() {
    let ids = [
        (PersistenceId::Bugs, [1.0, 1.1, 1.3, 1.5]),
        (PersistenceId::McCready, [0.5, 1.0, 2.0, 3.0]),
        (PersistenceId::PilotWeight, [70.0, 80.0, 90.0, 100.0]),
        (PersistenceId::EmptyMass, [300.0, 310.0, 320.0, 330.0]),
        (PersistenceId::CenterFrequency, [600.0, 700.0, 800.0, 900.0]),
        (PersistenceId::TcClimbRate, [10.0, 20.0, 25.0, 30.0]),
    ];
    let mut falsch = vec![];
    let runden = 600;
    for saat in 1..=runden {
        let mut rng = Rng(saat * 7919);
        for _ in 0..5 {
            rng.next();
        }
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        let mut log = vec![];
        for _ in 0..rng.below(8) + 2 {
            if rng.below(2) == 0 {
                let a = ART[rng.below(5) as usize];
                neu_laden(&mut g, a);
                log.push(a.to_string());
            } else {
                let (id, w) = ids[rng.below(6) as usize];
                let w = w[rng.below(4) as usize];
                g.setze(id, w, Echo::NmeaAndCan);
                log.push(format!("{id:?}={w}"));
            }
            let p = [0, 1, 5, 30, 100, 300, 499, 500, 501, 700][rng.below(10) as usize];
            g.warte(p);
            log.push(format!("+{p}"));
        }
        g.warte(4000);
        let da = g.einstellungen();
        let n = Geraet::start(&chip);
        let neu = n.einstellungen();
        if da != neu {
            let d: Vec<_> = da.iter().zip(&neu).filter(|(a, b)| a != b).collect();
            falsch.push(format!("{saat} {log:?} {d:?}"));
        }
    }
    assert!(
        falsch.is_empty(),
        "{} von {runden}: {:#?}",
        falsch.len(),
        &falsch[..falsch.len().min(4)]
    );
}

/// Vereinsmodus, neuer Tag kommt mitten im Laden, das unterschiedlich lange dauert
#[test]
fn neuer_tag_waehrend_langsamem_laden() {
    let mut falsch = vec![];
    for extra in [0, 300, 600, 900, 1200, 2000, 4000] {
        let chip = leerer_chip();
        let mut g = verein(&chip);
        g.wechsle(2);
        g.frei = g.uhr + extra;
        for _ in 0..100 {
            g.warte(100);
            g.am_boden(27);
        }
        g.warte(3000);
        let n = Geraet::start(&chip);
        if n.cm.config.user_profile != 1 || n.cm.glider_data.bugs() != 1.05 {
            falsch.push((extra, n.cm.config.user_profile, n.cm.glider_data.bugs()));
        }
    }
    assert!(falsch.is_empty(), "(ms, Profil, Mücken) {falsch:?}");
}

/// Neun verschiedene Werte während des Ladens
#[test]
fn neun_werte_waehrend_des_ladens() {
    use PersistenceId as P;
    let chip = leerer_chip();
    let mut g = drei_profile(&chip);
    g.wechsle(1);
    for (id, w) in [
        (P::PilotWeight, 88.0),
        (P::CenterFrequency, 700.0),
        (P::BatteryGood, 12.0),
        (P::BatteryLow, 11.0),
        (P::McCready, 1.5),
        (P::SoundSpreading, 1.5),
        (P::EmptyMass, 311.0),
        (P::TcClimbRate, 20.0),
        (P::Bugs, 1.4),
    ] {
        g.setze(id, w, Echo::None);
    }
    g.warte(3000);
    let da = g.cm.glider_data.bugs();
    assert_eq!((da, Geraet::start(&chip).cm.glider_data.bugs()), (1.4, 1.4));
}

const ART: [&str; 5] = ["wechsel1", "wechsel2", "wechsel0", "loeschen", "standard"];
fn neu_laden(g: &mut Geraet, art: &str) {
    match art {
        "wechsel1" => g.wechsle(1),
        "wechsel2" => g.wechsle(2),
        "wechsel0" => g.wechsle(0),
        "loeschen" => persist::delete_config(&mut g.cm, &mut g.cc),
        "werk" => persist::factory_reset(&mut g.cm, &mut g.cc),
        _ => persist::restore_stanard_proflile(&mut g.cm, &mut g.cc),
    }
}

/// Ein gesendeter Fernwert darf bei späterem Speichern nicht noch einmal hinausgehen, und ein
/// eben gesetzter geht vor dem Profilwechsel mit seinem Wert hinaus
#[test]
fn fernwert_vor_dem_wechsel_und_nur_einmal() {
    use corelib::{editable::Content, CanConfigId, RemoteConfig};
    let id = CanConfigId::SensTiltRoll;
    let mut g = drei_profile(&leerer_chip());
    g.cm.control.editor.content = Content::F32(Some(2.0));
    let frame = g.cm.can_frame_remote_config(id, RemoteConfig::Set);
    let soll = format!("{:?}", frame.unwrap());
    g.gesendet.clear();
    persist::send_can_config_frame(&mut g.cm, &mut g.cc, id, RemoteConfig::Set);
    g.wechsle(1);
    g.warte(3000);
    g.cm.control.editor.content = Content::F32(Some(2.0));
    g.setze(PersistenceId::Bugs, 1.2, Echo::None);
    g.warte(1500);
    let n = g.gesendet.iter();
    assert_eq!(n.filter(|f| format!("{f:?}") == soll).count(), 1);
}

/// Die Auftragsnummer läuft nach 255 über; 0 gehört dem Laden beim Einschalten
#[test]
fn ladenummer_laeuft_ohne_null_ueber() {
    let mut g = drei_profile(&leerer_chip());
    let mut nummern = HashSet::new();
    for i in 0..600 {
        persist::user_profile(&mut g.cm, &mut g.cc);
        while let Some(e) = g.idle.dequeue() {
            if let IdleEvent::RestoreEepromItems(n) = e {
                assert_ne!(n, 0, "Wechsel {i}");
                nummern.insert(n);
            }
        }
    }
    assert_eq!(nummern.len(), 255);
}

/// Den Anteil am Ballast kann das Gerät erst umrechnen, wenn das Muster geladen ist
#[test]
fn ballastanteil_waehrend_des_ladens_rechnet_nicht_mit_fremdem_muster() {
    let mit = (0..100).find(|i| polar_store::from_raw_idx(*i).max_ballast >= 200.0);
    let mut falsch = vec![];
    for abstand in (0..600).step_by(5) {
        for weg in ["nmea", "can"] {
            let mut g = drei_profile(&leerer_chip());
            let v = Variant::I32(mit.unwrap() as i32);
            persist::persist_set(&mut g.cc, &mut g.cm, v, PersistenceId::Glider, Echo::None);
            g.warte(1500);
            g.setze(PersistenceId::WaterBallast, 100.0, Echo::None);
            g.warte(1500);
            g.wechsle(0);
            g.warte(3000);
            let vorher = g.cm.glider_data.water_ballast.to_kg();
            let voll = g.cm.glider_data.basic_glider_data.max_ballast;
            g.wechsle(0);
            g.warte(abstand);
            anteil(&mut g, weg);
            g.warte(3000);
            let da = g.cm.glider_data.water_ballast.to_kg();
            if (da - vorher).abs() > 0.5 && (da - voll / 2.0).abs() > 0.5 {
                falsch.push((weg, abstand, da));
            }
        }
    }
    assert!(falsch.is_empty(), "{falsch:?}");
}

/// Schickt „Ballast = 50 % des Höchstwerts“
fn anteil(g: &mut Geraet, weg: &str) {
    if weg == "nmea" {
        let satz = "PLARS,H,BAL,0.50";
        let summe = satz.bytes().fold(0, |s, b| s ^ b);
        let z = format!("${satz}*{summe:02X}\r\n");
        g.cc.nmea_recv_slice(&mut g.cm, z.as_bytes());
    } else {
        let id = CanConfigId::WaterBallastFraction as u16;
        g.can_wert(id, 0.5);
    }
}

/// Die Filterzeiten gehören zum Profil: Ohne eigenen Wert gilt der Standard, nicht der des
/// vorigen Profils
#[test]
fn filterzeiten_gelten_nach_dem_laden() {
    // Anzeige eine Sekunde nach einem Sprung von 0 auf 3 m/s
    let sprung = |g: &mut Geraet| {
        for i in 0..90_000 {
            g.cm.sensor.climb_rate = if i < 89_000 { 0.0.m_s() } else { 3.0.m_s() };
            g.warte(1);
        }
        let c = &g.cm.calculated;
        (c.av2_climb_rate.to_m_s(), c.av_speed_to_fly.to_m_s())
    };
    for art in ["loeschen", "werk", "wechsel1"] {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        g.setze(PersistenceId::TcClimbRate, 120.0, Echo::None);
        g.setze(PersistenceId::TcSpeedToFly, 60.0, Echo::None);
        g.warte(1500);
        neu_laden(&mut g, art);
        g.warte(3000);
        let (da, neu) = (sprung(&mut g), sprung(&mut Geraet::start(&chip)));
        assert!(neu.0 > 0.02, "Sprung nicht angekommen: {neu:?}");
        assert!((da.0 - neu.0).abs() < 0.002, "{art}: {da:?} {neu:?}");
        assert!((da.1 - neu.1).abs() < 0.02, "{art}: {da:?} {neu:?}");
    }
}

/// Ballast über CAN: während des Ladens gilt der Höchstwert des Musters noch nicht
#[test]
fn ballast_ueber_can_waehrend_des_ladens() {
    let mit = (0..100).find(|i| polar_store::from_raw_idx(*i).max_ballast >= 200.0);
    let mut falsch = vec![];
    for abstand in (0..600).step_by(5) {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        let v = Variant::I32(mit.unwrap() as i32);
        persist::persist_set(&mut g.cc, &mut g.cm, v, PersistenceId::Glider, Echo::None);
        g.warte(1500);
        g.wechsle(1);
        g.warte(abstand);
        g.can_wert(CanConfigId::WaterBallast as u16, 190.0);
        g.can_wert(CanConfigId::WaterBallast as u16, 9000.0); // Unsinn bleibt draußen
        g.warte(3000);
        let da = g.cm.glider_data.water_ballast.to_kg();
        let neu = Geraet::start(&chip).cm.glider_data.water_ballast.to_kg();
        if (da, neu) != (190.0, 190.0) {
            falsch.push((abstand, da, neu));
        }
    }
    assert!(falsch.is_empty(), "{falsch:?}");
}

/// Weitere Proben rund um das Neuladen der Einstellungen
mod neuladen;
mod regler_modell;

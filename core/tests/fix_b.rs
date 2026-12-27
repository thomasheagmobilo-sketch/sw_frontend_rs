//! Gruppe B: Speicher (10/33, 11, 12, 13, 14, 15, 16), Vereinsmodus, Firmware-Größe (40).
//! Jeder Test beschreibt das RICHTIGE Verhalten. Das Gerät ohne EEPROM (10/33) und der
//! Update-Ablauf des AD57 (34, 39) stehen in fix_b_ad57.rs (anderer Gerätecode).
use can_update::TransmittingCommand;
use corelib::persist::{delete_config, persist_set, restore_item, store_persistence_ids};
use corelib::*;
use heapless::spsc::Queue;
use std::{cell::RefCell, rc::Rc};

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [2, 0, 0, 0],
};
#[allow(dead_code, unused_imports)]
#[rustfmt::skip]
#[path = "../../device/sim/src/device/v2/src/dev_const.rs"]
mod dev_const;
use dev_const::DEVICE_CONST;

const UUID: u32 = 0x1234_5678;

// ---------------------------------------------------------------- EEPROM-Nachbau

struct Hw {
    mem: Vec<u8>,
    /// Stromausfall: nach so vielen Schreibvorgängen werden weitere stillschweigend verworfen
    budget: Option<usize>,
    writes: usize,
    fail_writes: u32,
    fail_reads: bool,
}
#[derive(Clone)]
struct Mem(Rc<RefCell<Hw>>);
impl Mem {
    fn new(fill: u8) -> Self {
        Mem(Rc::new(RefCell::new(Hw {
            mem: vec![fill; 8192],
            budget: None,
            writes: 0,
            fail_writes: 0,
            fail_reads: false,
        })))
    }
    fn power_budget(&self, n: Option<usize>) {
        let mut h = self.0.borrow_mut();
        h.budget = n;
        h.writes = 0;
    }
    fn fail_writes(&self, n: u32) {
        self.0.borrow_mut().fail_writes = n;
    }
    fn fail_reads(&self, b: bool) {
        self.0.borrow_mut().fail_reads = b;
    }
}
impl EepromTrait for Mem {
    fn write_byte(&mut self, a: u32, d: u8) -> Result<(), CoreError> {
        self.write_page(a, &[d])
    }
    fn write_page(&mut self, a: u32, d: &[u8]) -> Result<(), CoreError> {
        let mut h = self.0.borrow_mut();
        if h.fail_writes > 0 {
            h.fail_writes -= 1;
            return Err(CoreError::EepromOrI2c1);
        }
        h.writes += 1;
        if let Some(b) = h.budget {
            if h.writes > b {
                return Ok(()); // Strom ist weg: der Schreibvorgang geht verloren
            }
        }
        let a = a as usize;
        h.mem[a..a + d.len()].copy_from_slice(d);
        Ok(())
    }
    fn read_byte(&mut self, a: u32) -> Result<u8, CoreError> {
        let h = self.0.borrow();
        if h.fail_reads {
            return Err(CoreError::EepromOrI2c1);
        }
        Ok(h.mem[a as usize])
    }
    fn read_data(&mut self, a: u32, d: &mut [u8]) -> Result<(), CoreError> {
        let h = self.0.borrow();
        if h.fail_reads {
            return Err(CoreError::EepromOrI2c1);
        }
        let a = a as usize;
        d.copy_from_slice(&h.mem[a..a + d.len()]);
        Ok(())
    }
}
fn eeprom_on(mem: &Mem) -> Eeprom<Mem> {
    Eeprom::new(mem.clone(), profile_always_0).ok().unwrap()
}
fn eeprom() -> (Mem, Eeprom<Mem>) {
    let mem = Mem::new(0);
    let ee = eeprom_on(&mem);
    (mem, ee)
}

// ---------------------------------------------------------------- Regler-Nachbau

struct Rig {
    cm: CoreModel,
    cc: CoreController,
    idle: CIdleEvents,
    pers: PPersistenceItems,
    tx: heapless::spsc::Consumer<'static, Frame, 10>,
    ms: u16,
    /// Anzahl RestoreToSandardProfile
    standard_profile: u32,
    /// alle gespeicherten Datumswerte
    dates: Vec<[u8; 4]>,
}
/// Gerät nach dem Einschalten, alle Einstellungen geladen (Endmarke empfangen)
fn rig() -> Rig {
    let mut r = rig_ungeladen();
    let _ = r.pers.enqueue(PersistenceItem::loaded(0));
    r.cc.tick_1ms(r.ms, &mut r.cm);
    r
}
fn rig_ungeladen() -> Rig {
    let mut cm = CoreModel::new(&DEVICE_CONST, UUID);
    let qi: &'static mut QIdleEvents = Box::leak(Box::new(Queue::new()));
    let qp: &'static mut QPersistenceItems = Box::leak(Box::new(Queue::new()));
    let qt: &'static mut Queue<Frame, 10> = Box::leak(Box::new(Queue::new()));
    let (pi, idle) = qi.split();
    let (pers, cp) = qp.split();
    let (pt, tx) = qt.split();
    let cc = CoreController::new(&mut cm, pi, cp, pt);
    Rig {
        cm,
        cc,
        idle,
        pers,
        tx,
        ms: 0,
        standard_profile: 0,
        dates: vec![],
    }
}

impl Rig {
    /// wie idle_loop.rs / sim frontend.rs
    fn pump(&mut self, ee: &mut Eeprom<Mem>) {
        let mut restore = None;
        while let Some(e) = self.idle.dequeue() {
            match e {
                IdleEvent::SetEepromItem(i) => {
                    if i.id == PersistenceId::Date {
                        self.dates.push(i.data);
                    }
                    ee.write_item(i).unwrap()
                }
                IdleEvent::ClearEepromItems(l) => ee.delete_items_list(l).unwrap(),
                IdleEvent::RestoreToSandardProfile => self.standard_profile += 1,
                IdleEvent::RestoreEepromItems(nummer) => restore = Some(nummer),
                _ => (),
            }
        }
        if let Some(nummer) = restore {
            self.load(ee, nummer)
        }
    }
    fn load(&mut self, ee: &mut Eeprom<Mem>, nummer: u8) {
        let ende = PersistenceItem::loaded(nummer);
        for i in ee.iter_over(EepromTopic::ConfigValues).chain([ende]) {
            while !self.pers.ready() {
                self.ms = self.ms.wrapping_add(1);
                self.cc.tick_1ms(self.ms, &mut self.cm);
            }
            let _ = self.pers.enqueue(i);
        }
        for _ in 0..30 {
            self.ms = self.ms.wrapping_add(1);
            self.cc.tick_1ms(self.ms, &mut self.cm);
        }
    }
    fn run(&mut self, ms: u32, ee: &mut Eeprom<Mem>) {
        for _ in 0..ms {
            self.ms = self.ms.wrapping_add(1);
            self.cc.tick_1ms(self.ms, &mut self.cm);
            while self.tx.dequeue().is_some() {}
            self.pump(ee);
        }
    }
    /// Neustart des Geräts: neuer Regler, Werte aus dem EEPROM laden
    fn restart(mem: &Mem) -> Rig {
        let mut ee = eeprom_on(mem);
        let mut n = rig_ungeladen();
        n.load(&mut ee, 0);
        n
    }
}
fn cfg_frame(id: u16, v: f32) -> Frame {
    let mut d = [0u8; 8];
    d[..2].copy_from_slice(&id.to_le_bytes());
    d[4..].copy_from_slice(&v.to_le_bytes());
    Frame::Generic(GenericFrame {
        can_frame: CanFrame::from_slice(0x522, &d),
        generic_id: 2,
    })
}
fn idx(name: &str) -> i32 {
    polar_store::POLARS
        .iter()
        .position(|p| p.name == name)
        .unwrap() as i32
}

// ---------------------------------------------------------------- Fund 11

/// Bricht die Ersteinrichtung nach `b` Schreibvorgängen ab: beim nächsten Start dürfen keine
/// Einträge als gespeichert gelten (Zellen sind 0xFF) und das Profil muss 0 sein.
#[test]
fn n11_abbruch_der_ersteinrichtung_hinterlaesst_keine_geisterwerte() {
    for b in 0..40 {
        let mem = Mem::new(0xFF);
        mem.power_budget(Some(b));
        let _ = Eeprom::new(mem.clone(), profile_always_0);
        mem.power_budget(None);
        let mut ee = eeprom_on(&mem);
        let items: Vec<PersistenceItem> = ee.iter_over(EepromTopic::ConfigValues).collect();
        let geister: Vec<PersistenceId> = items
            .iter()
            .filter(|i| i.id != PersistenceId::UserProfile)
            .map(|i| i.id)
            .collect();
        assert!(
            geister.is_empty(),
            "Abbruch nach {b} Schreibvorgängen: {geister:?} gelten als gespeichert"
        );
        assert_eq!(
            items[0].data[0], 0,
            "Abbruch nach {b} Schreibvorgängen: Profil nicht 0"
        );
    }
}

/// Wächter: ein Lesefehler beim Start darf vorhandene Daten nicht löschen.
#[test]
fn n11_lesefehler_beim_start_loescht_nichts() {
    let (mem, mut ee) = eeprom();
    ee.write_item(PersistenceItem::from_i8(PersistenceId::Volume, 7))
        .unwrap();
    mem.fail_reads(true);
    assert!(Eeprom::new(mem.clone(), profile_always_0).is_err());
    mem.fail_reads(false);
    let mut ee = eeprom_on(&mem);
    let v = ee
        .iter_over(EepromTopic::ConfigValues)
        .find(|i| i.id == PersistenceId::Volume);
    assert_eq!(v.map(|i| i.to_i8()), Some(7));
}

/// Wächter: Aufteilung und Kennung der ausgelieferten Geräte bleiben unverändert.
#[test]
fn n11_format_der_ausgelieferten_geraete_bleibt() {
    let (mem, mut ee) = eeprom();
    ee.write_item(PersistenceItem::from_i8(PersistenceId::Volume, 7))
        .unwrap();
    let h = mem.0.borrow();
    assert_eq!(h.mem[..8], [0x1e, 0xf9, 0xb4, 0xaf, 0x22, 0xe1, 0xe5, 0xeb]);
    let id = PersistenceId::Volume as usize;
    assert_ne!(
        h.mem[32 + id / 8] & (1 << (id % 8)),
        0,
        "Inhaltsbit ab Adresse 32"
    );
    assert_eq!(
        h.mem[288 + id * 4..288 + id * 4 + 4],
        7i32.to_le_bytes(),
        "Daten ab Adresse 288"
    );
}

// ---------------------------------------------------------------- Fund 12

#[test]
fn n12_abbruch_beim_speichern_ergibt_nie_einen_geloeschten_wert() {
    for k in 0..=2 {
        let mem = Mem::new(0xFF);
        let mut ee = eeprom_on(&mem);
        mem.power_budget(Some(k));
        let _ = ee.write_item(PersistenceItem::from_i8(
            PersistenceId::TcCircleHysteresis,
            10,
        ));
        mem.power_budget(None);
        let mut ee = eeprom_on(&mem);
        match ee.read_item(PersistenceId::TcCircleHysteresis) {
            Err(_) => (),
            Ok(i) => assert_eq!(
                i.to_i8(),
                10,
                "Abbruch nach {k} Schreibvorgängen: Wert {}",
                i.to_i8()
            ),
        }
    }
}

#[test]
fn n12_gelesene_werte_ausserhalb_des_bereichs_werden_begrenzt() {
    let mut r = rig();
    for id in [
        PersistenceId::Volume,
        PersistenceId::AlarmVolume,
        PersistenceId::TcCircleHysteresis,
    ] {
        let _ = restore_item(
            &mut r.cc,
            &mut r.cm,
            PersistenceItem {
                id,
                data: [0xFF; 4],
            },
        );
    }
    assert!(
        (0..=50).contains(&r.cm.config.volume),
        "Volume {}",
        r.cm.config.volume
    );
    assert!(
        (0..=50).contains(&r.cm.control.alarm_volume),
        "AlarmVolume {}",
        r.cm.control.alarm_volume
    );
    // 0 würde auch den Fahrwerkalarm abschalten
    let neu = rig();
    assert_eq!(r.cm.config.volume, neu.cm.config.volume);
    assert_eq!(r.cm.control.alarm_volume, neu.cm.control.alarm_volume);
    assert!(r.cm.control.alarm_volume > 0);
    assert!(
        (3..=30).contains(&r.cm.config.circle_hysteresis_tc),
        "Hysterese {}",
        r.cm.config.circle_hysteresis_tc
    );
}

// ---------------------------------------------------------------- Fund 13

fn tc_lauf(wert: f32) -> (Rig, Rig) {
    let (mem, mut ee) = eeprom();
    let mut r = rig();
    r.cm.sensor.climb_rate = 2.0.m_s();
    r.cc.read_can_frame(&mut r.cm, &cfg_frame(7, wert));
    r.cc.read_can_frame(&mut r.cm, &cfg_frame(8, wert));
    r.run(3000, &mut ee);
    let mut n = Rig::restart(&mem);
    n.cm.sensor.climb_rate = 2.0.m_s();
    n.run(3000, &mut ee);
    (r, n)
}
fn filter_endlich(r: &Rig, wann: &str) {
    assert!(
        r.cm.calculated.av2_climb_rate.to_m_s().is_finite(),
        "{wann}: Durchschnittssteigen"
    );
    assert!(
        r.cm.calculated.av_speed_to_fly.to_m_s().is_finite(),
        "{wann}: Speed-to-fly"
    );
}
#[test]
fn n13_zeitkonstante_null_per_can_ergibt_endliche_filter() {
    let (vor, nach) = tc_lauf(0.0);
    filter_endlich(&vor, "vor Neustart");
    filter_endlich(&nach, "nach Neustart");
}
#[test]
fn n13_negative_zeitkonstante_per_can_ergibt_endliche_filter() {
    let (vor, nach) = tc_lauf(-5.0);
    filter_endlich(&vor, "vor Neustart");
    filter_endlich(&nach, "nach Neustart");
}
#[test]
fn n13_kontrolle_normale_zeitkonstante() {
    let (vor, nach) = tc_lauf(30.0);
    filter_endlich(&vor, "vor Neustart");
    filter_endlich(&nach, "nach Neustart");
    assert_eq!(nach.cm.config.av2_climb_rate_tc, 30.0);
}
#[test]
fn n13_alter_eeprom_wert_null_wird_beim_laden_begrenzt() {
    let (mem, mut ee) = eeprom();
    ee.write_item(PersistenceItem::from_f32(PersistenceId::TcClimbRate, 0.0))
        .unwrap();
    ee.write_item(PersistenceItem::from_f32(PersistenceId::TcSpeedToFly, 0.0))
        .unwrap();
    let mut n = Rig::restart(&mem);
    n.cm.sensor.climb_rate = 2.0.m_s();
    n.run(3000, &mut ee);
    filter_endlich(&n, "nach Neustart mit altem Wert 0");
}

// ---------------------------------------------------------------- Fund 14

#[test]
fn n14_werkseinstellung_loescht_auch_grenzen_und_einheiten() {
    let (_mem, mut ee) = eeprom();
    let mut r = rig();
    let fresh = rig();
    let (up, low) = (
        fresh.cm.config.vario_upper_limit.to_m_s(),
        fresh.cm.config.vario_lower_limit.to_m_s(),
    );
    let (uh, uv, ut) = (
        fresh.cm.config.unit_horizontal_speed as u8,
        fresh.cm.config.unit_vertical_speed as u8,
        fresh.cm.config.unit_height as u8,
    );
    let (cm, cc) = (&mut r.cm, &mut r.cc);
    persist_set(
        cc,
        cm,
        Variant::F32(up + 1.0),
        PersistenceId::VarioUpperLimit,
        Echo::None,
    );
    persist_set(
        cc,
        cm,
        Variant::F32(low - 1.0),
        PersistenceId::VarioLowerLimit,
        Echo::None,
    );
    persist_set(
        cc,
        cm,
        Variant::U8(uh ^ 1),
        PersistenceId::UnitHorizontalSpeed,
        Echo::None,
    );
    persist_set(
        cc,
        cm,
        Variant::U8(uv ^ 1),
        PersistenceId::UnitVerticalSpeed,
        Echo::None,
    );
    persist_set(
        cc,
        cm,
        Variant::U8(ut ^ 1),
        PersistenceId::UnitHeight,
        Echo::None,
    );
    r.run(800, &mut ee);
    assert_ne!(r.cm.config.unit_height as u8, ut, "Vorbereitung");
    delete_config(&mut r.cm, &mut r.cc);
    r.run(800, &mut ee);
    assert_eq!(
        r.cm.config.vario_upper_limit.to_m_s(),
        up,
        "obere Variogrenze"
    );
    assert_eq!(
        r.cm.config.vario_lower_limit.to_m_s(),
        low,
        "untere Variogrenze"
    );
    assert_eq!(
        r.cm.config.unit_horizontal_speed as u8, uh,
        "Einheit Geschwindigkeit"
    );
    assert_eq!(r.cm.config.unit_vertical_speed as u8, uv, "Einheit Steigen");
    assert_eq!(r.cm.config.unit_height as u8, ut, "Einheit Höhe");
}

// ---------------------------------------------------------------- Fund 15

/// Gepufferte Eigenwerte des alten Musters dürfen nicht zum neuen Muster gespeichert werden.
#[test]
fn n15_gepufferter_eigenwert_des_alten_musters_wird_verworfen() {
    let mut r = rig();
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::F32(261.0),
        PersistenceId::EmptyMass,
        Echo::None,
    );
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::I32(idx("303 Mosquito")),
        PersistenceId::Glider,
        Echo::None,
    );
    store_persistence_ids(&mut r.cm, &mut r.cc);
    let (mem, mut ee) = eeprom();
    r.pump(&mut ee);
    let n = Rig::restart(&mem);
    assert_eq!(n.cm.glider_data.basic_glider_data.name, "303 Mosquito");
    assert_eq!(
        n.cm.glider_data.basic_glider_data.empty_mass, 242.0,
        "Leermasse des alten Musters"
    );
}

/// Stromausfall an jeder Stelle des Musterwechsels: nie neues Muster mit Eigenwerten des alten.
#[test]
fn n15_stromausfall_beim_musterwechsel_ergibt_nie_gemischten_zustand() {
    for b in (0..40).map(Some).chain([None]) {
        let (mem, mut ee) = eeprom();
        let mut r = rig();
        persist_set(
            &mut r.cc,
            &mut r.cm,
            Variant::I32(idx("ASW 28 15m")),
            PersistenceId::Glider,
            Echo::None,
        );
        r.run(800, &mut ee);
        persist_set(
            &mut r.cc,
            &mut r.cm,
            Variant::F32(261.0),
            PersistenceId::EmptyMass,
            Echo::None,
        );
        r.run(800, &mut ee);
        persist_set(
            &mut r.cc,
            &mut r.cm,
            Variant::I32(idx("303 Mosquito")),
            PersistenceId::Glider,
            Echo::None,
        );
        mem.power_budget(b);
        r.run(800, &mut ee);
        let n = Rig::restart(&mem);
        let g = &n.cm.glider_data.basic_glider_data;
        if n.cm.config.glider_idx == idx("303 Mosquito") {
            assert_eq!(
                g.empty_mass, 242.0,
                "Ausfall nach {b:?} Schreibvorgängen: neues Muster mit alter Leermasse"
            );
        }
    }
}

// ---------------------------------------------------------------- Fund 16

#[test]
fn n16_wasserballast_wird_beim_musterwechsel_begrenzt() {
    let (mem, mut ee) = eeprom();
    let mut r = rig();
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::I32(idx("ASW 28 15m")),
        PersistenceId::Glider,
        Echo::None,
    );
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::Mass(150.0.kg()),
        PersistenceId::WaterBallast,
        Echo::None,
    );
    r.run(1500, &mut ee);
    assert_eq!(
        r.cm.glider_data.water_ballast.to_kg(),
        150.0,
        "Vorbereitung"
    );
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::I32(idx("303 Mosquito")),
        PersistenceId::Glider,
        Echo::None,
    );
    let max = r.cm.glider_data.basic_glider_data.max_ballast;
    r.run(6000, &mut ee);
    assert!(
        r.cm.glider_data.water_ballast.to_kg() <= max,
        "{} kg bei max {max}",
        r.cm.glider_data.water_ballast.to_kg()
    );
    let mut n = Rig::restart(&mem);
    n.run(2500, &mut ee);
    let g = n.cm.glider_data;
    assert!(
        g.water_ballast.to_kg() <= g.basic_glider_data.max_ballast,
        "nach Neustart: {} kg bei max {}",
        g.water_ballast.to_kg(),
        g.basic_glider_data.max_ballast
    );
}

#[test]
fn n16_wasserballast_per_can_oder_editor_wird_begrenzt() {
    let mut r = rig();
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::I32(idx("303 Mosquito")),
        PersistenceId::Glider,
        Echo::None,
    );
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::Mass(150.0.kg()),
        PersistenceId::WaterBallast,
        Echo::None,
    );
    assert_eq!(r.cm.glider_data.water_ballast.to_kg(), 0.0);
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::I32(idx("ASW 28 15m")),
        PersistenceId::Glider,
        Echo::None,
    );
    let max = r.cm.glider_data.basic_glider_data.max_ballast;
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::Mass((max + 100.0).kg()),
        PersistenceId::WaterBallast,
        Echo::None,
    );
    assert_eq!(r.cm.glider_data.water_ballast.to_kg(), max);
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::Mass(50.0.kg()),
        PersistenceId::WaterBallast,
        Echo::None,
    );
    assert_eq!(
        r.cm.glider_data.water_ballast.to_kg(),
        50.0,
        "zulässiger Wert bleibt"
    );
}

// ---------------------------------------------------------------- Vereinsmodus

fn d(y: u16, m: u8, t: u8) -> [u8; 4] {
    DateTime::from_vals(y, m, t, 0, 0, 0).date().as_array_4u8()
}
fn gps(id: u16, data: &[u8]) -> Frame {
    Frame::specific(CanFrame::from_slice(id, data), id, 3)
}
fn date_frame(y: u16, m: u8, t: u8) -> Frame {
    let mut p = y.to_le_bytes().to_vec();
    p.extend_from_slice(&[m, t, 12, 0, 0]);
    gps(0, &p)
}
fn speed_frame(kmh: f32) -> Frame {
    let mut p = 0f32.to_le_bytes().to_vec();
    p.extend_from_slice(&(kmh / 3.6).to_le_bytes());
    gps(4, &p)
}
fn state_frame() -> Frame {
    gps(5, &[9, 3])
}

/// Startet im Vereinsmodus; `gespeichert` ist das Datum, das im EEPROM steht.
fn verein(gespeichert: (u16, u8, u8)) -> Rig {
    let mut r = rig();
    r.cm.config.club_mode = true;
    r.cm.control.alive_ticks = 100;
    r.cm.sensor.gps_date_time =
        DateTime::from_vals(gespeichert.0, gespeichert.1, gespeichert.2, 0, 0, 0);
    r.cc.read_can_frame(&mut r.cm, &state_frame());
    r
}
impl Rig {
    /// eine Sekunde GPS-Daten: Fahrt, dann Datum (wie der Sensor)
    fn sekunde(&mut self, kmh: f32, datum: (u16, u8, u8)) {
        self.cc.read_can_frame(&mut self.cm, &state_frame());
        self.cc.read_can_frame(&mut self.cm, &speed_frame(kmh));
        self.cc
            .read_can_frame(&mut self.cm, &date_frame(datum.0, datum.1, datum.2));
        self.drain();
    }
    fn drain(&mut self) {
        while let Some(e) = self.idle.dequeue() {
            match e {
                IdleEvent::SetEepromItem(i) if i.id == PersistenceId::Date => {
                    self.dates.push(i.data)
                }
                IdleEvent::RestoreToSandardProfile => self.standard_profile += 1,
                _ => (),
            }
        }
    }
    fn mc(&mut self, v: f32) {
        persist_set(
            &mut self.cc,
            &mut self.cm,
            Variant::Speed(v.m_s()),
            PersistenceId::McCready,
            Echo::None,
        );
    }
}

/// Mitternacht im Flug: McCready und Wasserballast gehen nicht verloren, kein Datum gespeichert.
#[test]
fn verein_mitternacht_im_flug_setzt_nicht_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    persist_set(
        &mut r.cc,
        &mut r.cm,
        Variant::Mass(100.0.kg()),
        PersistenceId::WaterBallast,
        Echo::None,
    );
    r.sekunde(110.0, (2026, 12, 25));
    r.sekunde(110.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 0, "Rücksetzen im Flug");
    assert_eq!(
        r.cm.config.mc_cready.to_m_s(),
        2.0,
        "McCready im Flug verloren"
    );
    assert_eq!(
        r.cm.glider_data.water_ballast.to_kg(),
        100.0,
        "Wasserballast im Flug verloren"
    );
    assert!(
        r.dates.is_empty(),
        "Datum im Flug gespeichert: am nächsten Flugtag fiele das Rücksetzen aus"
    );
}

/// Nach der Landung wird (einmal) zurückgesetzt und das Datum gespeichert.
#[test]
fn verein_nach_landung_einmal_zuruecksetzen() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    r.sekunde(110.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 0);
    r.sekunde(0.0, (2026, 12, 26));
    assert_eq!(
        r.standard_profile, 1,
        "nach der Landung nicht zurückgesetzt"
    );
    assert_eq!(r.dates, vec![d(2026, 12, 26)]);
    // erneuter Start und Mitternacht im zweiten Flug: kein zweites Zurücksetzen
    r.mc(1.0);
    r.cm.control.alive_ticks = 100;
    r.sekunde(0.0, (2026, 12, 26));
    r.sekunde(0.0, (2026, 12, 27));
    r.sekunde(0.0, (2026, 12, 27));
    assert_eq!(r.standard_profile, 1, "mehr als einmal je Einschaltvorgang");
}

/// Einschalten am Folgetag am Boden: Rücksetzen und Datum speichern.
#[test]
fn verein_einschalten_am_folgetag_setzt_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    r.sekunde(0.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 1);
    assert_eq!(r.dates, vec![d(2026, 12, 26)]);
}

/// Neuer Tag im Flug erkannt, Vereinsmodus aus- und später wieder eingeschaltet: Das alte
/// Vormerken setzt nicht mehr zurück.
#[test]
fn verein_abschalten_loescht_das_vormerken() {
    let mut r = verein((2026, 12, 25));
    r.sekunde(100.0, (2026, 12, 26));
    r.cm.config.club_mode = false;
    r.sekunde(100.0, (2026, 12, 26));
    r.cm.config.club_mode = true;
    r.sekunde(0.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 0);
}

/// Einschalten am selben Tag: nichts passiert.
#[test]
fn verein_einschalten_am_selben_tag_setzt_nicht_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    r.sekunde(0.0, (2026, 12, 25));
    r.sekunde(0.0, (2026, 12, 25));
    assert_eq!(r.standard_profile, 0);
    assert_eq!(r.cm.config.mc_cready.to_m_s(), 2.0);
}

/// Einschalten im Flug (Neustart): kein Zurücksetzen im Flug.
#[test]
fn verein_einschalten_im_flug_setzt_nicht_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    r.sekunde(120.0, (2026, 12, 26));
    r.sekunde(120.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 0);
    assert_eq!(r.cm.config.mc_cready.to_m_s(), 2.0);
}

/// Mitternacht im Flug, Gerät aus, am übernächsten Tag am Boden: das Rücksetzen darf nicht fehlen.
#[test]
fn verein_naechster_flugtag_nach_mitternachtsflug_setzt_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.sekunde(110.0, (2026, 12, 25));
    r.sekunde(110.0, (2026, 12, 26)); // Mitternacht im Flug, Gerät wird danach ausgeschaltet
    let gespeichert = r.dates.last().copied().unwrap_or(d(2026, 12, 25));
    let mut n = rig();
    n.cm.config.club_mode = true;
    n.cm.control.alive_ticks = 100;
    n.cm.sensor
        .gps_date_time
        .mut_date()
        .from_array_4u8(gespeichert);
    n.cc.read_can_frame(&mut n.cm, &state_frame());
    n.sekunde(0.0, (2026, 12, 26)); // erster Start am Folgetag: das Datum steht erst jetzt fest
    n.sekunde(0.0, (2026, 12, 27));
    assert_eq!(
        n.standard_profile, 1,
        "Rücksetzen am nächsten Flugtag fiel aus (gespeichertes Datum {gespeichert:?})"
    );
}

/// Fahrt noch unbekannt (Datum vor Fahrt): erst zurücksetzen, wenn die Fahrt bekannt ist.
#[test]
fn verein_unbekannte_fahrt_setzt_nicht_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    r.cc.read_can_frame(&mut r.cm, &date_frame(2026, 12, 26));
    r.drain();
    assert_eq!(r.standard_profile, 0, "Rücksetzen ohne bekannte Fahrt");
    r.sekunde(0.0, (2026, 12, 26));
    assert_eq!(
        r.standard_profile, 1,
        "Rücksetzen nach bekannter Fahrt fehlt"
    );
}

/// Ohne Vereinsmodus wird das Datum wie bisher bei jedem Wechsel gespeichert.
#[test]
fn ohne_vereinsmodus_datum_wird_gespeichert_nicht_zurueckgesetzt() {
    let mut r = verein((2026, 12, 25));
    r.cm.config.club_mode = false;
    r.mc(2.0);
    r.sekunde(110.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 0);
    assert_eq!(r.dates, vec![d(2026, 12, 26)]);
    assert_eq!(r.cm.config.mc_cready.to_m_s(), 2.0);
}

// ---------------------------------------------------------------- Fund 40 (Kern)

fn update_init(r: &mut Rig, size: u32) {
    let p = TransmittingCommand::UpdateInit {
        image_len: size,
        uuid: UUID,
    }
    .encode()
    .unwrap();
    let f = Frame::generic(
        CanFrame::from_slice(0, &p.data[..p.len as usize]),
        GenericId::BinaryTransferTD as u16,
    );
    r.cc.read_can_frame(&mut r.cm, &f);
}
fn blocked(r: &Rig) -> bool {
    let fresh = CoreModel::new(&DEVICE_CONST, UUID);
    std::mem::discriminant(&r.cm.config.overlay1_display)
        != std::mem::discriminant(&fresh.config.overlay1_display)
}

#[test]
fn n40_zu_grosses_bild_wird_vor_dem_loeschen_abgelehnt() {
    let mut r = rig();
    update_init(&mut r, 0x9_0000);
    let mut erase = None;
    while let Some(e) = r.idle.dequeue() {
        if let IdleEvent::FlashErase(s) = e {
            erase = Some(s)
        }
    }
    assert_eq!(erase, None, "Löschauftrag für ein Bild über 512 KiB");
    r.cc.tick_1ms(1, &mut r.cm);
    assert!(
        r.cm.fw_update.state == DeviceEvent::UploadFailed,
        "Vorgang nicht als fehlgeschlagen gemeldet"
    );
    assert!(blocked(&r), "Vollbild nicht angezeigt");
    r.cc.event_handler(Event::KeyItem(KeyEvent::BtnEnc), &mut r.cm);
    assert!(!blocked(&r), "Vollbild nicht quittierbar");
}

#[test]
fn n40_genau_512k_wird_geloescht() {
    let mut r = rig();
    update_init(&mut r, 0x8_0000);
    let mut erase = None;
    while let Some(e) = r.idle.dequeue() {
        if let IdleEvent::FlashErase(s) = e {
            erase = Some(s)
        }
    }
    assert_eq!(erase, Some(0x8_0000));
}

/// Bei starkem Gegenwind (Fahrt über Grund klein, Fahrt durch die Luft groß) kein Zurücksetzen.
#[test]
fn verein_gegenwind_im_flug_setzt_nicht_zurueck() {
    let mut r = verein((2026, 12, 25));
    r.mc(2.0);
    r.cm.sensor.airspeed = AirSpeed::from_tas_at_nn(90.0.km_h());
    r.sekunde(30.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 0, "Rücksetzen im Flug bei Gegenwind");
    r.cm.sensor.airspeed = AirSpeed::from_tas_at_nn(0.0.km_h());
    r.sekunde(0.0, (2026, 12, 26));
    assert_eq!(r.standard_profile, 1);
}

/// Kurze Busstörung: der dritte Versuch speichert. Dauerfehler: Rückgabe statt Endlosschleife.
#[test]
fn n10_schreiben_wird_bis_zu_dreimal_versucht() {
    let (mem, mut ee) = eeprom();
    let item = PersistenceItem::from_f32(PersistenceId::McCready, 1.5);
    let mut fed = 0;
    mem.fail_writes(2);
    assert!(ee.write_item_retry(item, &mut || fed += 1).is_ok());
    assert_eq!(fed, 3, "Watchdog vor jedem Versuch");
    assert_eq!(Rig::restart(&mem).cm.config.mc_cready.to_m_s(), 1.5);
    mem.fail_writes(1000);
    let item = PersistenceItem::from_f32(PersistenceId::McCready, 2.5);
    assert!(ee.write_item_retry(item, &mut || ()).is_err());
}

// ---------------------------------------------------------------- Nacharbeiten zum Ballast

fn muster(r: &mut Rig, name: &str) {
    let v = Variant::I32(idx(name));
    persist_set(&mut r.cc, &mut r.cm, v, PersistenceId::Glider, Echo::None);
}
fn ballast(r: &Rig) -> f32 {
    r.cm.glider_data.water_ballast.to_kg()
}
fn taste(r: &mut Rig, k: KeyEvent) {
    r.cc.event_handler(Event::KeyItem(k), &mut r.cm);
}
/// ASW 28 mit 150 kg, Einstellungen geladen, Editor für das Muster offen
fn muster_editor(ee: &mut Eeprom<Mem>) -> Rig {
    let mut r = rig();
    muster(&mut r, "ASW 28 15m");
    let v = Variant::Mass(150.0.kg());
    persist_set(
        &mut r.cc,
        &mut r.cm,
        v,
        PersistenceId::WaterBallast,
        Echo::None,
    );
    r.run(5000, ee);
    taste(&mut r, KeyEvent::BtnEncS3);
    taste(&mut r, KeyEvent::Rotary2Right);
    taste(&mut r, KeyEvent::Rotary2Right);
    taste(&mut r, KeyEvent::BtnEnc);
    assert_eq!(r.cm.control.menu_control.menu.name, "Polar Settings");
    taste(&mut r, KeyEvent::BtnEnc);
    assert!(r.cm.control.editor.active, "Editor nicht offen");
    r
}
/// Dreht, bis ein Muster ohne Wasserballast eingestellt ist; liefert die Zahl der Rasten
fn blaettern(r: &mut Rig) -> u32 {
    for n in 1..400 {
        taste(r, KeyEvent::Rotary2Right);
        if r.cm.glider_data.basic_glider_data.max_ballast == 0.0 {
            return n;
        }
    }
    panic!("kein Muster ohne Ballast gefunden");
}

/// Blättern über Muster ohne Wasserballast und zurück behält den eingestellten Ballast.
#[test]
fn n16_blaettern_im_muster_editor_behaelt_den_ballast() {
    let (mem, mut ee) = eeprom();
    let mut r = muster_editor(&mut ee);
    let start = r.cm.config.glider_idx;
    let n = blaettern(&mut r);
    r.run(2500, &mut ee); // langsam geblättert
    for _ in 0..n {
        taste(&mut r, KeyEvent::Rotary2Left);
    }
    assert_eq!(r.cm.config.glider_idx, start);
    taste(&mut r, KeyEvent::BtnEnc);
    r.run(6000, &mut ee);
    assert!(!r.cm.control.editor.active);
    assert_eq!(ballast(&r), 150.0);
    let mut neu = Rig::restart(&mem);
    neu.run(6000, &mut ee);
    assert_eq!(ballast(&neu), 150.0, "nach Neustart");
}

/// Bleibt es beim Muster ohne Ballast, wird er nach dem Schließen begrenzt, gespeichert und
/// über CAN und NMEA gemeldet.
#[test]
fn n16_begrenzter_ballast_wird_gemeldet() {
    let (_mem, mut ee) = eeprom();
    let mut r = muster_editor(&mut ee);
    let _ = blaettern(&mut r);
    taste(&mut r, KeyEvent::BtnEnc);
    while r.tx.dequeue().is_some() {}
    r.cc.nmea_vals.clear();
    let mut gemeldet = 0;
    for _ in 0..60 {
        for _ in 0..100 {
            r.ms = r.ms.wrapping_add(1);
            r.cc.tick_1ms(r.ms, &mut r.cm);
            while r.idle.dequeue().is_some() {}
            while let Some(f) = r.tx.dequeue() {
                if let Frame::Generic(g) = f {
                    let id = CanConfigId::from(PersistenceId::WaterBallast) as u16;
                    if g.generic_id == GenericId::SetSysSetting as u16
                        && g.can_frame.read_u16(0) == id
                    {
                        gemeldet += 1;
                    }
                }
            }
        }
    }
    assert_eq!(ballast(&r), 0.0);
    assert!(gemeldet > 0, "Ballast nicht über CAN gemeldet");
}

//! Fällt die Sensorbox aus, darf kein alter Messwert stehen bleiben, weder in der Anzeige noch in
//! den NMEA-Sätzen. Nie empfangene Werte erscheinen ebenfalls nicht als Messwert.
#![allow(dead_code)]
use corelib::*;

mod seiten;
use seiten::*;

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [2, 0, 0, 0],
};
#[rustfmt::skip]
#[path = "../../device/larus_frontend_v2/src/dev_const.rs"]
mod dev_const;
use dev_const::DEVICE_CONST;

const SENSOR: u16 = 2;
const GPS: u16 = 3;

fn spec(obj: u16, id: u16, a: f32, b: f32) -> Frame {
    Frame::specific(CanFrame::empty_from_id(0).push_f32(a).push_f32(b), id, obj)
}
fn fix() -> Frame {
    Frame::specific(CanFrame::empty_from_id(0).push_u8(12).push_u8(1), 5, GPS)
}
fn uhr() -> Frame {
    let mut f = CanFrame::empty_from_id(0).push_u16(2026);
    for b in [12, 27, 13, 47, 11] {
        f = f.push_u8(b);
    }
    Frame::specific(f, 0, GPS)
}
/// Alles, was die Box sendet; `k` verändert jeden Messwert deutlich
fn alles(k: f32) -> Vec<Frame> {
    vec![
        fix(),
        spec(SENSOR, 0, 0.3 * k, 0.1 * k),
        spec(SENSOR, 1, k, 0.0),
        spec(SENSOR, 2, 28.0 + 5.0 * k, 26.0 + 5.0 * k),
        spec(SENSOR, 3, k, k),
        spec(SENSOR, 4, k, 5.0 + 4.0 * k),
        spec(SENSOR, 5, 1.3 * k, 3.0 + 4.0 * k),
        spec(SENSOR, 6, 95_000.0 - 9_000.0 * k, 1.1 - 0.1 * k),
        spec(SENSOR, 7, 9.81 + k, 9.81 + k),
        spec(SENSOR, 8, 0.1 * k, 0.1 * k),
        spec(GPS, 4, 2.0 * k, 25.0 + 5.0 * k),
        uhr(),
    ]
}

struct R {
    cm: CoreModel,
    cc: CoreController,
    _pers: PPersistenceItems,
    idle: CIdleEvents,
    tx: CTxFrames<10>,
    ms: u16,
}

impl R {
    fn new() -> Self {
        let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
        let (p_idle, idle) = Box::leak(Box::new(QIdleEvents::new())).split();
        let (_pers, c_pers) = Box::leak(Box::new(QPersistenceItems::new())).split();
        let (p_tx, tx) = Box::leak(Box::new(QTxFrames::<10>::new())).split();
        let cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
        cm.config.base_display = BaseDisplay::Vario;
        R {
            cm,
            cc,
            _pers,
            idle,
            tx,
            ms: 0,
        }
    }
    fn schritte(&mut self, n: u32, frames: &[Frame]) {
        for _ in 0..n {
            for f in frames {
                self.cc.read_can_frame(&mut self.cm, f);
            }
            for _ in 0..100 {
                self.ms = self.ms.wrapping_add(1);
                self.cc.tick_1ms(self.ms, &mut self.cm);
                while self.idle.dequeue().is_some() {}
                while self.tx.dequeue().is_some() {}
            }
        }
    }
    fn saetze(&mut self) -> Vec<String> {
        self.cc.nmea_buffer.to_send.clear();
        self.cc.nmea_cyclic_1s();
        self.cc.nmea_cyclic_200ms();
        let mut v = vec![];
        while let Some(s) = self.cc.nmea_next(&mut self.cm) {
            v.push(String::from_utf8_lossy(s).to_string());
        }
        v
    }
    /// Bild mit diesem Feld als Info 1 und Info 2 und dieser Mitte; Takt und Mittelwerte sind für
    /// den Vergleich zweier Läufe gleich gesetzt
    fn bild(&mut self, feld: LineView, mitte: CenterView) -> Vec<Colors> {
        let c = &mut self.cm;
        c.config.info1_vario = feld;
        c.config.info2_vario = feld;
        c.config.center_straight = mitte;
        c.config.center_circling = mitte;
        draw_on::<480, 480>(c).px
    }
}

const FELDER: [LineView; 14] = [
    LineView::AverageClimbRate,
    LineView::BankAngle,
    LineView::DriftAngle,
    LineView::EquivalentAirspeed,
    LineView::FlightLevel,
    LineView::GLoad,
    LineView::Heading,
    LineView::IndicatedAirSpeed,
    LineView::PitchAngle,
    LineView::SlipAngle,
    LineView::TrueAirSpeed,
    LineView::TrueCourse,
    LineView::WindAndAvgWind,
    LineView::WindAndDelta,
];

/// Zwei Geräte mit ganz verschiedenen letzten Messwerten zeigen 4 s nach dem Ausfall dasselbe,
/// und dasselbe wie ein Gerät, das nie Daten bekommen hat.
#[test]
fn nach_ausfall_haengt_kein_feld_am_letzten_messwert() {
    let lauf = |k: f32| {
        let mut r = R::new();
        r.schritte(100, &alles(k));
        r
    };
    let (mut a, mut b) = (lauf(0.5), lauf(1.0));
    let mut leer = R::new();
    leer.schritte(140, &[]);
    for f in FELDER {
        assert!(
            a.bild(f, CenterView::None) != b.bild(f, CenterView::None),
            "Kontrolle: {} zeigt den Messwert",
            f.name()
        );
    }
    a.schritte(40, &[]);
    b.schritte(40, &[]);
    let mut stehen = vec![];
    for f in FELDER {
        let (x, y) = (a.bild(f, CenterView::None), b.bild(f, CenterView::None));
        if x != y || x != leer.bild(f, CenterView::None) {
            stehen.push(f.name());
        }
    }
    assert!(stehen.is_empty(), "alte Werte bleiben stehen: {stehen:?}");
}

#[test]
fn nach_ausfall_keine_windpfeile() {
    for mitte in [
        CenterView::SingleArrowStraight,
        CenterView::DoubleArrowStraight,
        CenterView::SingleArrowCircling,
        CenterView::DoubleArrowCircling,
    ] {
        for kreis in [false, true] {
            let mut bilder = vec![];
            for k in [0.5, 1.0] {
                let mut r = R::new();
                r.schritte(100, &alles(k));
                r.cm.control.fly_mode = if kreis {
                    FlyMode::Circling
                } else {
                    FlyMode::StraightFlight
                };
                let vorher = r.bild(LineView::None, mitte);
                r.schritte(40, &[]);
                r.cm.control.fly_mode = if kreis {
                    FlyMode::Circling
                } else {
                    FlyMode::StraightFlight
                };
                bilder.push((vorher, r.bild(LineView::None, mitte)));
            }
            assert!(bilder[0].0 != bilder[1].0, "Kontrolle {}", mitte.name());
            assert!(
                bilder[0].1 == bilder[1].1,
                "{} zeigt nach dem Ausfall den alten Wind (Kreisflug {kreis})",
                mitte.name()
            );
        }
    }
}

#[test]
fn uhr_bleibt_ohne_gps_nicht_stehen() {
    let mut r = R::new();
    r.schritte(100, &alles(1.0));
    let mit = r.bild(LineView::UtcTime, CenterView::None);
    r.schritte(40, &[]);
    let ohne = r.bild(LineView::UtcTime, CenterView::None);
    let mut leer = R::new();
    leer.schritte(140, &[]);
    assert!(mit != ohne);
    assert!(ohne == leer.bild(LineView::UtcTime, CenterView::None));
}

/// Kein Satz mit Messwerten vor den ersten Daten und nach dem Ausfall; danach wieder alle.
#[test]
fn nmea_sendet_keine_alten_messwerte() {
    let arten = |v: &[String]| -> Vec<String> {
        let mut a: Vec<_> = v.iter().map(|s| s[1..6].to_string()).collect();
        a.sort();
        a.dedup();
        a
    };
    let ohne_daten = ["GPGGA", "GPRMC", "PLARB"];
    let alle = [
        "GPGGA", "GPRMC", "PLARA", "PLARB", "PLARD", "PLARV", "PLARW",
    ];
    let mut r = R::new();
    r.schritte(20, &[]);
    assert_eq!(arten(&r.saetze()), ohne_daten, "vor den ersten Daten");
    r.schritte(100, &alles(1.0));
    let s = r.saetze();
    assert_eq!(arten(&s), alle);
    assert_eq!(s.iter().filter(|s| s.starts_with("$PLARW")).count(), 2);
    r.schritte(40, &[]);
    let s = r.saetze();
    assert_eq!(arten(&s), ohne_daten, "nach dem Ausfall");
    for rmc in s.iter().filter(|s| s.starts_with("$GPRMC")) {
        assert!(rmc.contains(",V,"), "{rmc}");
    }
    r.schritte(5, &alles(1.0));
    assert_eq!(arten(&r.saetze()), alle, "nach der Rückkehr");
}

/// Nur das GPS fällt aus, das Vario sendet weiter: Position und Kurs über Grund sind ungültig.
#[test]
fn gps_ausfall_bei_laufendem_vario() {
    let mut r = R::new();
    r.schritte(100, &alles(1.0));
    assert!(r
        .saetze()
        .iter()
        .any(|s| s.contains("$GPRMC") && s.contains(",A,")));
    r.schritte(40, &[spec(SENSOR, 3, 1.0, 1.0), spec(SENSOR, 1, 1.0, 0.0)]);
    assert!(r.cm.sensor.gps_state == GpsState::NoGps);
    assert!(r
        .saetze()
        .iter()
        .any(|s| s.contains("$GPRMC") && s.contains(",V,")));
}

/// Unbrauchbare Windwerte gelten nicht als empfangen.
#[test]
fn unbrauchbarer_wind_wird_nicht_angezeigt() {
    for (a, v) in [(f32::NAN, 5.0), (1.0, f32::NAN), (f32::INFINITY, 5.0)] {
        let mut r = R::new();
        r.schritte(100, &[spec(SENSOR, 4, a, v), spec(SENSOR, 5, a, v)]);
        assert!(!r.saetze().iter().any(|s| s.starts_with("$PLARW")));
        let mut leer = R::new();
        leer.schritte(100, &[]);
        assert!(
            r.bild(LineView::WindAndAvgWind, CenterView::None)
                == leer.bild(LineView::WindAndAvgWind, CenterView::None)
        );
    }
}

/// Der µs-Zähler der Geräte läuft alle 71,6 Minuten über. Die Uhr des Controllers darf dabei nicht
/// springen: Sonst holt er rund 30 s auf einmal nach und verwirft mitten im Flug alle Messwerte.
#[test]
fn zaehlerueberlauf_laesst_die_uhr_weiterlaufen() {
    for schritt in [1, 7, 333, 999, 1000, 1001, 1009, 2500, 65_536] {
        let start = u32::MAX - 5_000_000;
        let mut uhr = MsClock::new(start);
        let ms0 = uhr.ms();
        let mut us = 0u64;
        while us < 10_000_000 {
            us += schritt;
            let ms = uhr.update((u64::from(start) + us) as u32);
            assert_eq!(
                ms.wrapping_sub(ms0),
                (us / 1000) as u16,
                "Schritt {schritt}, {us} us"
            );
        }
    }
    // längste Pause ohne Aufruf rechnet ohne Überlauf
    let mut uhr = MsClock::new(0);
    uhr.update(999);
    assert_eq!(uhr.update(998), (u64::from(u32::MAX) / 1000 + 1) as u16);
}

#[test]
fn zaehlerueberlauf_verwirft_keine_messwerte() {
    let mut r = R::new();
    let mut us = u32::MAX - 5_000_000;
    let mut uhr = MsClock::new(us);
    r.cc.set_ms(uhr.ms());
    for n in 0..10_000 {
        us = us.wrapping_add(1000);
        if n % 100 == 0 {
            for f in alles(1.0) {
                r.cc.read_can_frame(&mut r.cm, &f);
            }
        }
        r.cc.tick_1ms(uhr.update(us), &mut r.cm);
        while r.idle.dequeue().is_some() {}
        while r.tx.dequeue().is_some() {}
        if n > 200 {
            assert!(
                !r.cm.sensor.wind_seen.is_lost(),
                "Wind verworfen nach {n} ms"
            );
            assert!(r.cm.control.vario_valid, "Vario verworfen nach {n} ms");
        }
    }
    assert!(r.cm.control.alive_ticks <= 101, "Uhr ist gesprungen");
}

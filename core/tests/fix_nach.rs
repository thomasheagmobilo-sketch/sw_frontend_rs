//! Lücken, die die Gegenprüfung der Korrekturen gefunden hat.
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
#[rustfmt::skip]
#[path = "../src/view/thermal_data.rs"]
mod thermal_data;
use thermal_data::ThermalData;

const SENSOR: u16 = 2;
const GPS: u16 = 3;
/// 20-s-Kreis
const RATE: f32 = std::f32::consts::PI / 10.0;

fn spec(obj: u16, id: u16, a: f32, b: f32) -> Frame {
    Frame::specific(CanFrame::empty_from_id(0).push_f32(a).push_f32(b), id, obj)
}
fn vario(climb: f32) -> Frame {
    spec(SENSOR, 3, climb, climb)
}
fn fix() -> Frame {
    Frame::specific(CanFrame::empty_from_id(0).push_u8(12).push_u8(1), 5, GPS)
}
fn hoehe(alt: f32, geo: f32) -> Frame {
    spec(GPS, 3, alt, geo)
}
fn flug(yaw: f32, rate: f32, climb: f32) -> Vec<Frame> {
    vec![
        vario(climb),
        spec(SENSOR, 2, 28.0, 26.0),
        spec(SENSOR, 0, 0.5, 0.1),
        spec(SENSOR, 1, yaw % std::f32::consts::TAU, rate),
        fix(),
    ]
}

struct R {
    cm: CoreModel,
    cc: CoreController,
    pers: PPersistenceItems,
    idle: CIdleEvents,
    tx: CTxFrames<10>,
    ms: u16,
    td: ThermalData,
    yaw: f32,
}

impl R {
    fn new() -> Self {
        let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
        let (p_idle, idle) = Box::leak(Box::new(QIdleEvents::new())).split();
        let (pers, c_pers) = Box::leak(Box::new(QPersistenceItems::new())).split();
        let (p_tx, tx) = Box::leak(Box::new(QTxFrames::<10>::new())).split();
        let cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
        R {
            cm,
            cc,
            pers,
            idle,
            tx,
            ms: 0,
            td: ThermalData::default(),
            yaw: 0.05,
        }
    }
    /// 100 ms mit diesen Frames
    fn schritt(&mut self, frames: &[Frame]) {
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
    /// `n` Schritte zu 100 ms mit Drehrate `rate`; bester Sektor liegt bei 90 Grad
    fn fliege(&mut self, n: u32, rate: f32) {
        for _ in 0..n {
            self.yaw += rate * 0.1;
            let f = flug(
                self.yaw.rem_euclid(std::f32::consts::TAU),
                rate,
                2.0 + self.yaw.sin(),
            );
            self.schritt(&f);
            self.td.update(&self.cm);
        }
    }
    fn sektoren(&mut self) -> usize {
        (0..24)
            .filter(|i| self.td.get_dotted_item(*i, &self.cm).1 != 0.0)
            .count()
    }
    fn bester(&mut self) -> Option<usize> {
        self.td.prepare();
        let c = self.cm.palette().vario.therm_ass_best;
        (0..24).find(|i| self.td.get_dotted_item(*i, &self.cm).0 == c)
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
    fn bild(&mut self) -> Vec<Colors> {
        draw_on::<480, 480>(&mut self.cm).px
    }
}

/// Die Sendepuffer aller Geräte fassen den längsten Satz des Kerns; sonst Absturz beim Kopieren.
/// Ein Satz, der nicht passt, wird ausgelassen statt verstümmelt gesendet.
#[test]
fn nmea_satz_passt_in_jeden_geraetepuffer() {
    for treiber in [
        include_str!("../../device/air_avionics_ad57/src/driver/nmea.rs"),
        include_str!("../../device/larus_frontend_v1/src/driver/nmea.rs"),
        include_str!("../../device/larus_frontend_v2/src/driver/nmea.rs"),
    ] {
        assert!(treiber.contains("const NMEA_BUF_SIZE: usize = 82;"));
        assert!(treiber.contains("static mut TX_BUFFER: [u8; NMEA_BUF_SIZE]"));
    }
    for alt in [2745.9f32, 12745.9, -999_999.9, 4.0e6, 3.0e30] {
        for geo in [47.3f32, -104.7, -999_999.9, -4.0e6, 3.0e30] {
            let mut r = R::new();
            r.schritt(&[vario(1.0), fix(), hoehe(alt, geo)]);
            for s in r.saetze() {
                assert!(s.len() <= 82, "{} {s}", s.len());
                assert_eq!(&s[s.len() - 5..s.len() - 4], "*", "verstümmelt: {s}");
                if s.starts_with("$GPGGA") {
                    assert_eq!(s.split(',').count(), 15, "Feld fehlt: {s}");
                }
            }
            let gga = r.saetze().iter().any(|s| s.starts_with("$GPGGA"));
            assert!(gga || alt.abs() > 1.0e5 || geo.abs() > 1.0e5);
        }
    }
}

/// Fehlen nur die Vario-Frames, bleibt die GPS-Position gültig. Fällt beides aus, wird sie ungültig.
#[test]
fn rmc_bleibt_gueltig_wenn_nur_das_vario_fehlt() {
    let status = |r: &mut R| {
        let s = r.saetze();
        s.iter().find(|s| s.starts_with("$GPRMC")).unwrap()[17..18].to_string()
    };
    let mut r = R::new();
    for _ in 0..10 {
        r.fliege(1, 0.0);
    }
    for n in 0..200 {
        let f = if n % 10 == 0 { vec![fix()] } else { vec![] };
        r.schritt(&f);
        assert_eq!(status(&mut r), "A", "nach {n} Schritten");
    }
    for _ in 0..50 {
        r.schritt(&[]);
    }
    assert_eq!(status(&mut r), "V", "Totalausfall");
}

/// Die seit Kurvenbeginn gemessenen Sektoren bleiben beim Umschalten auf Kreisflug erhalten.
#[test]
fn zentrierhilfe_behaelt_sektoren_seit_kurvenbeginn() {
    let mut r = R::new();
    r.fliege(100, 0.0);
    let mut vor = 0;
    let mut nach = 0;
    for _ in 0..150 {
        let war_kreis = r.cm.control.fly_mode == FlyMode::Circling;
        let zahl = r.sektoren();
        r.fliege(1, RATE);
        if !war_kreis && r.cm.control.fly_mode == FlyMode::Circling {
            vor = zahl;
            nach = r.sektoren();
        }
    }
    assert!(vor >= 6, "Kontrolle: {vor} Sektoren vor dem Umschalten");
    assert!(nach >= vor - 1, "{vor} Sektoren vorher, {nach} nachher");
    r.fliege(60, RATE);
    assert_eq!(r.sektoren(), 24, "nach einem vollen Kreis");
}

/// Neuer Bart in Gegenrichtung oder nach Geradeausflug: keine alten Sektoren.
#[test]
fn zentrierhilfe_beginnt_im_neuen_bart_neu() {
    for (gerade, rate) in [(300, RATE), (300, -RATE), (0, -RATE)] {
        let mut r = R::new();
        r.fliege(400, RATE);
        assert_eq!(r.sektoren(), 24);
        r.fliege(gerade, 0.0);
        r.fliege(90, rate);
        assert!(r.cm.control.fly_mode == FlyMode::Circling);
        let n = r.sektoren();
        assert!((6..=13).contains(&n), "gerade {gerade}, rate {rate}: {n}");
    }
}

/// Ein einzelner Ausreißer der Drehrate löscht nichts.
#[test]
fn zentrierhilfe_uebersteht_ausreisser_der_drehrate() {
    let mut r = R::new();
    r.fliege(400, RATE);
    r.schritt(&flug(r.yaw, -0.05, 2.0));
    r.td.update(&r.cm);
    r.fliege(10, RATE);
    assert!(r.sektoren() >= 23, "{}", r.sektoren());
}

/// Ohne Kurs wird nicht gemessen (sonst landet alles im Nordsektor).
#[test]
fn zentrierhilfe_misst_ohne_kurs_nicht() {
    let mut r = R::new();
    r.fliege(400, RATE);
    let vorher = r.bester();
    for _ in 0..40 {
        r.schritt(&flug_ohne_kurs(9.0));
        assert!(!r.cm.sensor.heading_available());
        r.td.update(&r.cm);
    }
    assert_ne!(vorher, Some(0));
    assert_eq!(r.bester(), vorher);
}
fn flug_ohne_kurs(climb: f32) -> Vec<Frame> {
    vec![vario(climb), spec(SENSOR, 1, f32::NAN, RATE), fix()]
}

/// Unter einem offenen Hinweis misst die Zentrierhilfe weiter: das Bild danach ist dasselbe.
#[test]
fn zentrierhilfe_misst_unter_offenem_menue_weiter() {
    let lauf = |menue: bool| {
        let mut r = R::new();
        r.cm.config.center_circling = CenterView::ThermalAssistant1;
        let mut view = CoreView::new(Screen::<480, 480>::new(), &r.cm);
        for n in 0..660 {
            r.fliege(1, RATE);
            let offen = menue && (500..640).contains(&n);
            r.cm.config.overlay1_display = if offen {
                Overlay1Display::Info(OverlayMode::CircleArea)
            } else {
                Overlay1Display::None
            };
            if n >= 200 && n % 2 == 1 {
                view.prepare(&mut r.cm);
                view.draw().unwrap();
            }
        }
        view.display.px
    };
    assert!(
        lauf(true) == lauf(false),
        "Zentrierhilfe nach dem Menü anders"
    );
}

/// Totalausfall: Lage, Kurs, Fahrt und GPS-Höhenwerte gelten nach 3 s nicht mehr, danach wieder.
#[test]
fn totalausfall_macht_lage_kurs_und_fahrt_ungueltig() {
    let mut r = R::new();
    r.fliege(100, 0.0);
    assert!(r.cm.sensor.roll_pitch_available() && r.cm.sensor.heading_available());
    assert!(!r.cm.sensor.airspeed_seen.is_lost() && r.cm.thermal_climb_available());
    for _ in 0..50 {
        r.schritt(&[]);
    }
    assert!(!r.cm.sensor.roll_pitch_available());
    assert!(!r.cm.sensor.heading_available());
    assert!(r.cm.sensor.airspeed_seen.is_lost() && !r.cm.thermal_climb_available());
    r.fliege(12, 0.0);
    assert!(r.cm.sensor.roll_pitch_available() && r.cm.sensor.heading_available());
    assert!(!r.cm.sensor.airspeed_seen.is_lost() && r.cm.thermal_climb_available());
}

/// Die Anzeige hängt nach dem Ausfall nicht mehr von den letzten Werten ab.
#[test]
fn bild_nach_totalausfall_zeigt_keine_alten_werte() {
    use LineView::*;
    for info in [
        IndicatedAirSpeed,
        TrueAirSpeed,
        EquivalentAirspeed,
        ThermalGain,
        Heading,
        BankAngle,
    ] {
        let lauf = |x: f32, ausfall: bool| {
            let mut r = R::new();
            r.cm.config.info1_vario = info;
            for n in 0..200 {
                let mut f = flug(0.4 * x, 0.0, 1.0);
                f[1] = spec(SENSOR, 2, 18.0 + 3.0 * x, 17.0 + 3.0 * x);
                f[2] = spec(SENSOR, 0, 0.3 * x, 0.0);
                f.push(hoehe(1000.0 + n as f32 * x, 47.0));
                r.schritt(&f);
            }
            r.cm.calculated.thermal_gain = (100.0 * x).m();
            r.cm.calculated.thermal_climb_rate = x.m_s();
            if ausfall {
                for _ in 0..60 {
                    r.schritt(&[]);
                }
            }
            r.cm.sensor.gps_altitude = 1000.0.m();
            r.bild()
        };
        assert!(lauf(1.0, true) == lauf(2.0, true), "{}", info.name());
        assert!(
            lauf(1.0, false) != lauf(2.0, false),
            "Kontrolle {}",
            info.name()
        );
    }
}

/// Fehlt nur der Kurs oder nur die Lage, gilt nur dieser Wert als ausgefallen.
#[test]
fn kurs_und_lage_fallen_getrennt_aus() {
    let mut r = R::new();
    r.fliege(100, 0.0);
    for _ in 0..50 {
        r.schritt(&[vario(1.0), spec(SENSOR, 0, 0.5, 0.1)]);
    }
    assert!(r.cm.sensor.roll_pitch_available() && !r.cm.sensor.heading_available());
    r.fliege(10, 0.0);
    for _ in 0..50 {
        r.schritt(&[vario(1.0), spec(SENSOR, 1, 1.0, 0.0)]);
    }
    assert!(!r.cm.sensor.roll_pitch_available() && r.cm.sensor.heading_available());
}

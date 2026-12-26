//! Fix-Gruppe A: Dauertests für die Funde 1, 2, 3, 4, 17, 21, 36, 37 und 41.
//! Jeder Test beschreibt das RICHTIGE Verhalten; am alten Code sind die Fehlertests rot.
#![allow(clippy::field_reassign_with_default, dead_code)]

use corelib::*;

mod seiten;
use seiten::*;

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [2, 0, 0, 0],
};

#[allow(dead_code, unused_imports)]
#[rustfmt::skip]
#[path = "../../device/larus_frontend_v2/src/dev_const.rs"]
mod dev_const;
use dev_const::DEVICE_CONST;

const SENSOR: u16 = 2;
const GPS: u16 = 3;

fn spec(obj: u16, id: u16, a: f32, b: f32) -> Frame {
    Frame::specific(CanFrame::empty_from_id(0).push_f32(a).push_f32(b), id, obj)
}

/// Vario-Frame des Sensors (Steigen, Mittelwert)
fn vario(climb: f32, avg: f32) -> Frame {
    spec(SENSOR, 3, climb, avg)
}

/// Controller samt Warteschlangen, wie ihn das Gerät betreibt
struct R {
    cm: CoreModel,
    cc: CoreController,
    pers: PPersistenceItems,
    idle: CIdleEvents,
    tx: CTxFrames<10>,
    ms: u16,
}

impl R {
    fn new() -> Self {
        let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
        let (p_idle, idle) = Box::leak(Box::new(QIdleEvents::new())).split();
        let (pers, c_pers) = Box::leak(Box::new(QPersistenceItems::new())).split();
        let (p_tx, tx) = Box::leak(Box::new(QTxFrames::<10>::new())).split();
        let cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
        cm.control.alarm_volume = 42;
        cm.config.volume = 3;
        R {
            cm,
            cc,
            pers,
            idle,
            tx,
            ms: 0,
        }
    }

    /// Läuft `ms` Millisekunden; liefert true, wenn dabei der Alarmton (Lautstärke 42) kam
    fn run(&mut self, ms: u32) -> bool {
        let mut alarm = false;
        for _ in 0..ms {
            self.ms = self.ms.wrapping_add(1);
            self.cc.tick_1ms(self.ms, &mut self.cm);
            alarm |= self.cm.calculated.sound_params.gain == 42;
            while self.idle.dequeue().is_some() {}
            while self.tx.dequeue().is_some() {}
        }
        alarm
    }

    /// Läuft `s` Sekunden und speist alle 100 ms die Frames aus `frames` ein
    fn run_with(&mut self, s: u32, frames: &dyn Fn(u32) -> Vec<Frame>) {
        for n in 0..s * 10 {
            for f in frames(n) {
                self.cc.read_can_frame(&mut self.cm, &f);
            }
            self.run(100);
        }
    }

    fn can(&mut self, f: Frame) {
        self.cc.read_can_frame(&mut self.cm, &f);
    }

    fn io(&mut self, p: InputPinState) {
        self.cc.event_handler(Event::InputItem(p), &mut self.cm)
    }

    fn key(&mut self, k: KeyEvent) {
        self.cc.event_handler(Event::KeyItem(k), &mut self.cm)
    }
}

/// Alle Messwerte, die ein Sensor mit 10 Hz sendet
fn sensor_frames(climb: f32, avg: f32) -> Vec<Frame> {
    vec![
        vario(climb, avg),
        spec(SENSOR, 2, 28.0, 26.0),
        spec(SENSOR, 1, 1.0, 0.3),
        Frame::specific(CanFrame::empty_from_id(0).push_u8(12).push_u8(1), 5, GPS),
    ]
}

// ---------------------------------------------------------------------------------------------
// Fund 1: Ausfall des Sensors
// ---------------------------------------------------------------------------------------------

/// Nach 3 s ohne Vario-Werte sind alle abhängigen Werte ungültig (0) und der Varioton schweigt.
#[test]
fn f1_nach_sensorausfall_keine_alten_werte_und_kein_ton() {
    let mut r = R::new();
    r.run_with(25, &|_| sensor_frames(2.0, 1.5));
    assert_eq!(r.cm.calculated.sound_params.gain, 3, "Probe: Ton im Steigen");
    assert!(r.cm.sensor.climb_rate.to_m_s() > 1.9, "Probe: Steigen vorhanden");
    r.run(3500);
    let s = &r.cm.sensor;
    assert_eq!(s.climb_rate.to_m_s(), 0.0, "Steigen eingefroren");
    assert_eq!(s.vario_or_netto_rate.to_m_s(), 0.0, "Netto/Vario eingefroren");
    assert_eq!(s.average_climb_rate.to_m_s(), 0.0, "Mittelwert Sensor eingefroren");
    assert_eq!(s.turn_rate.to_rad_s(), 0.0, "Drehrate eingefroren (Phantom-Kreisflug)");
    assert_eq!(r.cm.calculated.av2_climb_rate.to_m_s(), 0.0, "Mittelwert Display eingefroren");
    assert_eq!(
        r.cm.calculated.sound_params.gain, 0,
        "Varioton läuft nach Sensorausfall weiter"
    );
    // Auch nach langer Stille bleibt es so und der Kreisflug endet
    r.run(60_000);
    assert_eq!(r.cm.calculated.sound_params.gain, 0);
    assert!(r.cm.control.fly_mode == FlyMode::StraightFlight, "Dauerkreisflug ohne Sensor");
}

/// Lücken unter 3 s ändern nichts.
#[test]
fn f1_kurze_luecke_aendert_nichts() {
    let mut r = R::new();
    r.run_with(10, &|_| sensor_frames(2.0, 1.5));
    r.run(2500);
    assert!(r.cm.sensor.climb_rate.to_m_s() > 1.9);
    assert!(r.cm.calculated.av2_climb_rate.to_m_s() > 0.1);
    assert_eq!(r.cm.calculated.sound_params.gain, 3);
}

/// Kehren die Daten zurück, ist sofort alles normal; Mittelwerte tragen keinen alten Ballast.
#[test]
fn f1_rueckkehr_der_daten_ist_sofort_normal() {
    let mut r = R::new();
    r.run_with(30, &|_| sensor_frames(-3.0, -3.0));
    r.run(5000);
    assert_eq!(r.cm.sensor.climb_rate.to_m_s(), 0.0, "Probe: Ausfall erkannt");
    r.run_with(1, &|_| sensor_frames(2.0, 1.5));
    assert!((r.cm.sensor.climb_rate.to_m_s() - 2.0).abs() < 1e-3);
    assert_eq!(r.cm.calculated.sound_params.gain, 3, "Ton nicht sofort wieder da");
    let av2 = r.cm.calculated.av2_climb_rate.to_m_s();
    assert!((av2 - 2.0).abs() < 0.2, "Mittelwert trägt alten Ballast: {av2}");
}

/// Nur das GPS-Gerät verstummt, der Vario läuft weiter: Vario bleibt gültig.
#[test]
fn f1_nur_gps_ausfall_laesst_vario_weiterlaufen() {
    let mut r = R::new();
    r.run_with(20, &|n| {
        if n < 50 {
            sensor_frames(2.0, 1.5)
        } else {
            vec![vario(2.0, 1.5)]
        }
    });
    assert!((r.cm.sensor.climb_rate.to_m_s() - 2.0).abs() < 1e-3);
    assert_eq!(r.cm.calculated.sound_params.gain, 3);
}

/// Das Bild nach Ausfall (und vor dem ersten Frame) zeigt keine alten Steigwerte.
fn bild(climb: f32, ausfall: bool, stf: bool, info: LineView) -> Vec<Colors> {
    bild_mit(climb, ausfall, stf, info, false)
}

fn bild_mit(climb: f32, ausfall: bool, stf: bool, info: LineView, nur_vario: bool) -> Vec<Colors> {
    let mut r = R::new();
    r.cm.config.info1_vario = info;
    r.cm.config.info1_stf = info;
    if climb.is_finite() {
        r.run_with(10, &|_| {
            if nur_vario {
                vec![vario(climb, climb)]
            } else {
                sensor_frames(climb, climb)
            }
        });
    } else {
        r.run(10_000);
    }
    if ausfall {
        r.run(5000);
    }
    if stf {
        r.cm.control.vario_mode = VarioMode::SpeedToFly;
    }
    let fb = draw_on::<480, 480>(&mut r.cm);
    fb.px
}

#[test]
fn f1_bild_nach_ausfall_haengt_nicht_von_steigwerten_ab() {
    for stf in [false, true] {
        for info in INFO1 {
            let a = bild(2.2, true, stf, info);
            let b = bild(-1.3, true, stf, info);
            assert!(a == b, "Bild nach Ausfall zeigt alte Werte (stf={stf}, {:?})", info.name());
        }
    }
    // Gegenprobe: mit laufendem Sensor unterscheiden sich die Bilder
    assert!(bild(2.2, false, false, LineView::AverageClimbRate) != bild(-1.3, false, false, LineView::AverageClimbRate));
}

/// Vor dem ersten Vario-Frame zeigt die Seite keinen Zeiger (keine Null, die wie Messwert aussieht).
#[test]
fn f1_vor_dem_ersten_frame_ist_kein_zeiger_da() {
    let nadel = |frames: bool| {
        let mut r = R::new();
        if frames {
            r.run_with(10, &|_| vec![vario(0.0, 0.0)]);
        } else {
            r.run(10_000);
        }
        let farbe = r.cm.palette().vario.needle;
        let fb = draw_on::<480, 480>(&mut r.cm);
        fb.px.iter().filter(|c| **c == farbe).count()
    };
    let mit = nadel(true);
    let ohne = nadel(false);
    assert!(mit > 50, "Probe: Nadel bei gemessener 0 sichtbar ({mit} Punkte)");
    assert!(ohne < mit / 4, "Nadel ohne jeden Sensorwert gezeichnet ({ohne} Punkte)");
}

// ---------------------------------------------------------------------------------------------
// Fund 2: Slave-Zähler läuft nur im Kreisflug ab
// ---------------------------------------------------------------------------------------------

fn slave(turn: f32) -> (u16, f32) {
    let mut r = R::new();
    for ms in 1..=130_000u32 {
        if ms % 100 == 0 {
            r.can(spec(SENSOR, 3, -3.0, -3.0));
            r.can(spec(SENSOR, 1, 1.0, turn));
            if ms <= 10_000 {
                let f = CanFrame::empty_from_id(0x282).push_f32(1.0).push_f32(2.0);
                r.can(Frame::Legacy(f));
            }
        }
        r.run(1);
    }
    assert!(r.cm.control.vario_mode == VarioMode::Vario, "Probe taugt nicht");
    (
        r.cm.control.avg_climb_slave_ticks,
        r.cm.calculated.av2_climb_rate.to_m_s(),
    )
}

/// Fällt der Master aus, endet der Slave-Betrieb auch im Geradeausflug.
#[test]
fn f2_slave_endet_auch_im_geradeausflug() {
    let (ticks, av2) = slave(0.0);
    assert!(
        ticks == 0 && av2 < -2.5,
        "120 s nach Masterausfall: ticks={ticks} av2={av2}"
    );
}

#[test]
fn f2_slave_endet_im_kreisflug() {
    let (ticks, av2) = slave(0.3);
    assert!(ticks == 0 && av2 < -2.5, "ticks={ticks} av2={av2}");
}

// ---------------------------------------------------------------------------------------------
// Fund 3: zu kurze CAN-Rahmen und RTR-Rahmen dürfen keine Einstellung verstellen
// ---------------------------------------------------------------------------------------------

/// SetSysSetting-Rahmen (generic id 2) mit den angegebenen Nutzbytes
fn sys(id: u16, wert: &[u8]) -> Frame {
    let mut d = id.to_le_bytes().to_vec();
    d.extend_from_slice(wert);
    Frame::generic(CanFrame::from_slice(0x402, &d), 2)
}

#[test]
fn f3_kurzer_frame_setzt_mc_nicht_auf_null() {
    let mut r = R::new();
    r.can(sys(1, &[0, 0, 0xcd, 0xcc, 0x0c, 0x40])); // 2,2 m/s
    let vorher = r.cm.config.mc_cready.to_m_s();
    assert!((vorher - 2.2).abs() < 0.01, "Probe: MC gesetzt, ist {vorher}");
    r.can(sys(1, &[])); // nur 2 Byte: Kennung ohne Wert
    assert_eq!(r.cm.config.mc_cready.to_m_s(), vorher, "2-Byte-Frame hat MC verstellt");
}

#[test]
fn f3_kurzer_frame_laesst_lautstaerke_und_varioart_in_ruhe() {
    let mut r = R::new();
    r.can(sys(0, &[20, 0, 0, 0, 0, 0]));
    assert_eq!(r.cm.config.volume, 20, "Probe: Lautstärke gesetzt");
    r.can(sys(0, &[])); // 2 Byte: Wert fehlt
    assert_eq!(r.cm.config.volume, 20, "Lautstärke durch leeren Frame verstellt");
    r.cm.control.vario_mode_control = 3u8.into(); // VarioModeControl::Can
    r.can(sys(9, &[1])); // VarioMode = Sollfahrt
    assert!(r.cm.control.vario_mode == VarioMode::SpeedToFly, "Probe: Vario-Art gesetzt");
    r.can(sys(9, &[])); // VarioMode ohne Wert
    assert!(
        r.cm.control.vario_mode == VarioMode::SpeedToFly,
        "Vario-Art durch leeren Frame verstellt"
    );
}

#[test]
fn f3_rtr_setzt_lautstaerke_nicht_auf_null() {
    let mut r = R::new();
    r.can(sys(0, &[20, 0, 0, 0, 0, 0]));
    assert_eq!(r.cm.config.volume, 20);
    r.can(Frame::generic(CanFrame::remote_trans_rq(0x402, 8), 2));
    assert_eq!(r.cm.config.volume, 20, "RTR hat die Lautstärke verstellt");
}

/// Gültige kurze Rahmen (3 Byte für Lautstärke) gehen nicht verloren.
#[test]
fn f3_gueltiger_kurzer_frame_wird_uebernommen() {
    let mut r = R::new();
    r.can(sys(0, &[17]));
    assert_eq!(r.cm.config.volume, 17, "gültiger 3-Byte-Frame verworfen");
}

// ---------------------------------------------------------------------------------------------
// Fund 17: unsinnige Luftdichte aus dem Sensor
// ---------------------------------------------------------------------------------------------

fn dichte_frame(rho: f32) -> Frame {
    spec(SENSOR, 6, 90_000.0, rho)
}

#[test]
fn f17_dichte_null_und_negativ_werden_abgewiesen() {
    for rho in [0.0_f32, -1.0, 0.05, 5.0, f32::NAN] {
        let mut r = R::new();
        r.can(dichte_frame(1.1));
        assert!((r.cm.sensor.density.to_kg_m3() - 1.1).abs() < 1e-4, "Probe: gültige Dichte");
        r.can(dichte_frame(rho));
        assert!(
            (r.cm.sensor.density.to_kg_m3() - 1.1).abs() < 1e-4,
            "Dichte {rho} übernommen, ist {}",
            r.cm.sensor.density.to_kg_m3()
        );
        // und die Polare bleibt endlich
        r.run(3000);
        assert!(r.cm.calculated.speed_to_fly.ias().to_km_h().is_finite());
    }
}

#[test]
fn f17_gueltige_dichte_wird_uebernommen() {
    let mut r = R::new();
    for rho in [0.25_f32, 0.9, 1.225, 1.55] {
        r.can(dichte_frame(rho));
        assert!((r.cm.sensor.density.to_kg_m3() - rho).abs() < 1e-4, "Dichte {rho} abgelehnt");
    }
}

#[test]
fn f17_altes_atmosphaerenframe_dichte_null() {
    let mut r = R::new();
    let atm = |d: u32| Frame::Legacy(CanFrame::empty_from_id(0x109).push_u32(90_000).push_u32(d));
    r.can(atm(1100)); // g/m^3
    assert!((r.cm.sensor.density.to_kg_m3() - 1.1).abs() < 1e-3, "Probe: gültige Dichte");
    r.can(atm(0));
    assert!(
        (r.cm.sensor.density.to_kg_m3() - 1.1).abs() < 1e-3,
        "Dichte 0 übernommen: {}",
        r.cm.sensor.density.to_kg_m3()
    );
    r.can(atm(1200));
    assert!((r.cm.sensor.density.to_kg_m3() - 1.2).abs() < 1e-3, "gültige Dichte abgelehnt");
}

// ---------------------------------------------------------------------------------------------
// Fund 21: Wasserballast über CAN nur im gültigen Bereich
// ---------------------------------------------------------------------------------------------

fn ballast_r() -> R {
    let mut r = R::new();
    r.cm.glider_data.basic_glider_data.max_ballast = 200.0;
    r.cm.glider_data.water_ballast = 100.0.kg();
    r
}

fn mit_f32(id: u16, v: f32) -> Frame {
    let mut b = vec![0u8, 0];
    b.extend_from_slice(&v.to_le_bytes());
    sys(id, &b)
}

#[test]
fn f21_ballastanteil_ausserhalb_0_bis_1_wird_abgewiesen() {
    for f in [5.0_f32, -2.0, 1.01, -0.01] {
        let mut r = ballast_r();
        r.can(mit_f32(10, f));
        assert_eq!(
            r.cm.glider_data.water_ballast.to_kg(),
            100.0,
            "Anteil {f} verstellt den Ballast auf {} kg",
            r.cm.glider_data.water_ballast.to_kg()
        );
    }
}

#[test]
fn f21_ballastanteil_im_bereich_wird_uebernommen() {
    let mut r = ballast_r();
    r.can(mit_f32(10, 0.25));
    assert!((r.cm.glider_data.water_ballast.to_kg() - 50.0).abs() < 0.01);
    r.can(mit_f32(10, 1.0));
    assert!((r.cm.glider_data.water_ballast.to_kg() - 200.0).abs() < 0.01);
    r.can(mit_f32(10, 0.0));
    assert_eq!(r.cm.glider_data.water_ballast.to_kg(), 0.0);
}

#[test]
fn f21_ballast_direktwert_ausserhalb_0_bis_max_wird_abgewiesen() {
    for kg in [-5.0_f32, 500.0] {
        let mut r = ballast_r();
        r.can(mit_f32(2, kg));
        assert_eq!(
            r.cm.glider_data.water_ballast.to_kg(),
            100.0,
            "Ballast {kg} kg übernommen"
        );
    }
    let mut r = ballast_r();
    r.can(mit_f32(2, 150.0));
    assert!((r.cm.glider_data.water_ballast.to_kg() - 150.0).abs() < 0.01);
}

// ---------------------------------------------------------------------------------------------
// Fund 37: Dauerton im Netto-Betrieb richtet sich nach dem Netto-Wert, nicht nach dem Rohsteigen
// ---------------------------------------------------------------------------------------------

/// Rohsteigen -1,2 m/s, Netto +0,5 m/s: hoher Ton, aber Intervallton (Luft steigt).
#[test]
fn f37_nettoton_intervall_wenn_netto_steigt() {
    let mut r = R::new();
    r.cm.config.vario_lower_limit = (-0.1).m_s();
    r.cm.config.vario_upper_limit = 0.1.m_s();
    r.run_with(3, &|_| sensor_frames(-1.2, -1.2));
    r.cm.sensor.vario_or_netto_rate = 0.5.m_s();
    r.run(200);
    let sp = &r.cm.calculated.sound_params;
    assert_eq!(sp.gain, 3, "Probe: Ton an");
    assert!(sp.frequency > r.cm.config.snd_center_freq as u16, "Probe: Ton über Mitte");
    assert!(!sp.continuous, "Dauerton, obwohl das Netto steigt");
}

/// Gegenprobe: Netto sinkt -> Dauerton, auch wenn das Rohsteigen positiv wäre.
#[test]
fn f37_nettoton_dauerton_wenn_netto_sinkt() {
    let mut r = R::new();
    r.cm.config.vario_lower_limit = (-0.1).m_s();
    r.cm.config.vario_upper_limit = 0.1.m_s();
    r.run_with(3, &|_| sensor_frames(1.2, 1.2));
    r.cm.sensor.vario_or_netto_rate = (-0.5).m_s();
    r.run(200);
    let sp = &r.cm.calculated.sound_params;
    assert_eq!(sp.gain, 3, "Probe: Ton an");
    assert!(sp.continuous, "Intervallton, obwohl das Netto sinkt");
}

// ---------------------------------------------------------------------------------------------
// Fund 4: Antworten der Sensorbox nur für den gerade angefragten und geöffneten Wert
// ---------------------------------------------------------------------------------------------

/// CONFIG_VALUE-Antwort der Sensorbox (specific id 0x0f, Kennung u32 + f32)
fn config_value(id: u32, val: f32) -> Frame {
    Frame::specific(CanFrame::empty_from_id(0).push_u32(id).push_f32(val), 0x0f, SENSOR)
}

/// Angezeigte Wertzeile des Editors
fn zeile(r: &R) -> String {
    r.cm.control.editor.get_value_line(&r.cm).as_str().to_string()
}

/// Öffnet Einstellungen > Sensorbox > Init Settings > erster Eintrag (Tilt Roll, id 0x2000)
fn editor_tilt_roll(r: &mut R) {
    r.key(KeyEvent::BtnEncS3);
    r.key(KeyEvent::Rotary2Right);
    r.key(KeyEvent::Rotary2Right);
    r.key(KeyEvent::Rotary2Right);
    r.key(KeyEvent::BtnEnc);
    assert_eq!(r.cm.control.menu_control.menu.name, "Sensorbox");
    for _ in 0..6 {
        r.key(KeyEvent::Rotary2Right);
    }
    r.key(KeyEvent::BtnEnc);
    assert_eq!(r.cm.control.menu_control.menu.name, "Init Settings");
    r.key(KeyEvent::BtnEnc);
    assert!(r.cm.control.editor.active && r.cm.control.editor.target == Editable::SensTiltRoll);
}

#[test]
fn f4_fremde_antwort_im_mc_editor() {
    let mut r = R::new();
    r.key(KeyEvent::Rotary1Right); // MC-Editor
    assert!(r.cm.control.editor.active);
    let mc = r.cm.config.mc_cready.to_m_s();
    r.can(config_value(0x200c, 3.5)); // Antennenbasislänge, nie angefragt
    r.key(KeyEvent::BtnEnc);
    assert_eq!(r.cm.config.mc_cready.to_m_s(), mc, "Antennenbasislänge als MC übernommen");
}

#[test]
fn f4_fremde_antwort_im_enum_editor() {
    let mut r = R::new();
    r.key(KeyEvent::BtnEncS3);
    r.key(KeyEvent::BtnEnc);
    r.key(KeyEvent::Rotary2Right);
    r.key(KeyEvent::Rotary2Right);
    r.key(KeyEvent::BtnEnc);
    r.key(KeyEvent::BtnEnc); // Horizontal Speed
    assert!(r.cm.control.editor.active && r.cm.control.editor.target == Editable::UnitHorizontalSpeed);
    let vor = r.cm.config.unit_horizontal_speed as u8;
    r.can(config_value(0x200c, 3.5));
    r.key(KeyEvent::Rotary2Right);
    assert_ne!(r.cm.config.unit_horizontal_speed as u8, vor, "Enum-Editor reagiert nicht mehr");
}

#[test]
fn f4_verspaetete_antwort_fuer_anderen_wert_wird_ignoriert() {
    let mut r = R::new();
    editor_tilt_roll(&mut r);
    // Antwort für einen anderen Wert (Pitot Offset 0x2003) darf den Tilt-Editor nicht füllen
    let vorher = zeile(&r);
    r.can(config_value(0x2003, 0.7));
    assert_eq!(zeile(&r), vorher, "Antwort für fremden Wert im Editor angezeigt");
}

#[test]
fn f4_passende_antwort_wird_angezeigt() {
    let mut r = R::new();
    editor_tilt_roll(&mut r);
    r.can(config_value(0x2000, 0.1)); // rad -> Grad
    let z = zeile(&r);
    assert!(z.starts_with("5.7"), "passende Antwort nicht im Editor: {z}");
}

#[test]
fn f4_antwort_ohne_offenen_editor_aendert_nichts() {
    let mut r = R::new();
    editor_tilt_roll(&mut r);
    r.cm.control.editor.active = false;
    let vorher = zeile(&r);
    r.can(config_value(0x2000, 0.1));
    assert_eq!(zeile(&r), vorher, "Antwort ohne offenen Editor hat den Editorinhalt verändert");
}

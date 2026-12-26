//! Fehlerbehebungen Gruppe D, Anzeige (Funde 30, 31, 32). Gerät v2 (480 x 480).
use corelib::*;
use heapless::spsc::Queue;

mod seiten;
use seiten::{circling_model_of, draw_on};

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [1, 0, 0, 0],
};

#[allow(dead_code, unused_imports)]
#[rustfmt::skip]
#[path = "../../device/larus_frontend_v2/src/dev_const.rs"]
mod dev_v2;
#[allow(dead_code)]
#[path = "../src/view/thermal_data.rs"]
mod thermal_data;

/// CAN-Frames (Spezifische Id 0 = Roll/Nick, 1 = Gier/Drehrate) einspeisen
fn feed(cm: &mut CoreModel, frames: &[(u16, f32, f32)]) {
    let (p_idle, _c_idle) = spsc_queue!(QIdleEvents);
    let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
    let (p_tx, _c_tx) = spsc_queue!(QTxFrames<10>);
    let mut cc = CoreController::new(cm, p_idle, c_pers, p_tx);
    for (sid, a, b) in frames {
        let mut d = a.to_le_bytes().to_vec();
        d.extend_from_slice(&b.to_le_bytes());
        let f = Frame::Specific(SpecificFrame {
            can_frame: CanFrame::from_slice(0x120 + sid, &d),
            specific_id: *sid,
            object_id: 2,
        });
        cc.read_can_frame(cm, &f);
    }
}

fn horizon_px(cm: &mut CoreModel) -> Vec<Colors> {
    cm.config.base_display = BaseDisplay::Horizon;
    draw_on::<480, 480>(cm).px
}

fn blocked_horizon() -> Vec<Colors> {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    cm.sensor.larus_box_system_state = 0x0001_0000;
    horizon_px(&mut cm)
}

fn info_px(cm: &mut CoreModel, l1: LineView, l2: LineView) -> Vec<Colors> {
    cm.config.info1_vario = l1;
    cm.config.info2_vario = l2;
    draw_on::<480, 480>(cm).px
}

// ---------------------------------------------------------------- Fund 30 (und 5)

/// Unsinnige Winkel (hier über CAN, werden zu NaN) zeigen die Sperranzeige statt eines falschen Horizonts.
#[test]
fn f30_unsinniger_roll_oder_nick_zeigt_die_sperranzeige() {
    let blocked = blocked_horizon();
    for frames in [
        vec![(0u16, 1e30f32, 0.3f32)], // Roll
        vec![(0, 0.5, 1e30)],          // Nick
        vec![(0, 1001.0, 0.3)],        // knapp über der Grenze von 1000 rad
    ] {
        let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
        feed(&mut cm, &frames);
        assert!(horizon_px(&mut cm) == blocked, "{frames:?}: kein Sperrbild");
    }
}

/// NaN im Modell (direkt gesetzt) zeigt ebenfalls die Sperranzeige.
#[test]
fn f30_nan_im_modell_zeigt_die_sperranzeige() {
    let blocked = blocked_horizon();
    for (roll, pitch) in [(f32::NAN, 0.0f32), (0.0, f32::NAN), (f32::INFINITY, 0.0)] {
        let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
        cm.sensor.euler_roll = roll.deg();
        cm.sensor.euler_pitch = pitch.deg();
        assert!(horizon_px(&mut cm) == blocked, "roll {roll} pitch {pitch}");
        assert!(!cm.sensor.roll_pitch_available());
    }
}

/// Ein gültiger Horizont bleibt ein Horizont (kein Sperrbild bei normalen Werten).
#[test]
fn f30_gueltige_lage_bleibt_verfuegbar() {
    let blocked = blocked_horizon();
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    cm.sensor.euler_roll = 40.0_f32.deg();
    cm.sensor.euler_pitch = (-20.0_f32).deg();
    assert!(cm.sensor.roll_pitch_available());
    assert!(horizon_px(&mut cm) != blocked);
}

/// Bank- und Nickzeile zeigen bei unsinnigem Roll dasselbe wie bei gesperrter Lage ("--").
#[test]
fn f30_unsinniger_roll_zeigt_strichwerte_in_den_zeilen() {
    let mut gesperrt = circling_model_of(&dev_v2::DEVICE_CONST);
    gesperrt.sensor.larus_box_system_state = 0x0001_0000;
    let soll = info_px(&mut gesperrt, LineView::BankAngle, LineView::PitchAngle);

    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    feed(&mut cm, &[(0, 1e30, 0.3)]);
    assert!(info_px(&mut cm, LineView::BankAngle, LineView::PitchAngle) == soll);
}

/// Kurs: nicht verfügbar bei NaN. Die Zeilen Kurs und Drift zeigen dann "--" statt "NaN°".
#[test]
fn f30_unsinniger_kurs_ist_nicht_verfuegbar() {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    assert!(cm.sensor.heading_available());
    feed(&mut cm, &[(1, 1e30, 0.1)]); // Gier unsinnig: wird zu NaN
    assert!(!cm.sensor.heading_available());
    let a = info_px(&mut cm, LineView::Heading, LineView::DriftAngle);
    // "NaN°" und "--" unterscheiden sich im Bild; Referenz: dieselben Zeilen mit gültigem Kurs
    // dürfen nicht gleich sein, und mit NaN-Kurs gleich jedem anderen nicht verfügbaren Kurs
    let mut cm2 = circling_model_of(&dev_v2::DEVICE_CONST);
    cm2.sensor.euler_yaw = f32::INFINITY.deg();
    assert!(a == info_px(&mut cm2, LineView::Heading, LineView::DriftAngle));
}

/// Sätze, die NMEA im 200-ms-Takt liefert (PLARA mit Roll/Nick/Gier, ohne "NaN")
fn nmea_sentences(cm: &mut CoreModel) -> String {
    let (p_idle, _c_idle) = spsc_queue!(QIdleEvents);
    let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
    let (p_tx, _c_tx) = spsc_queue!(QTxFrames<10>);
    let mut cc = CoreController::new(cm, p_idle, c_pers, p_tx);
    cc.nmea_cyclic_200ms();
    let mut all = String::new();
    while let Some(b) = cc.nmea_next(cm) {
        all.push_str(&String::from_utf8_lossy(b));
    }
    all
}

#[test]
fn f30_nmea_sendet_keine_unsinnigen_lagewinkel() {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    assert!(
        nmea_sentences(&mut cm).contains("$PLARA"),
        "Kontrolle: gültige Lage wird gesendet"
    );
    for frames in [vec![(0u16, 1e30f32, 0.3f32)], vec![(1, 1e30, 0.1)]] {
        let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
        feed(&mut cm, &frames);
        let out = nmea_sentences(&mut cm);
        assert!(
            !out.contains("PLARA") && !out.contains("NaN"),
            "{frames:?}: {out}"
        );
    }
}

// ---------------------------------------------------------------- Fund 31

fn thermal(mode: VarioMode) -> (thermal_data::ThermalData, CoreModel) {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    let mut td = thermal_data::ThermalData::default();
    cm.control.vario_mode = VarioMode::Vario;
    // Bart 1: bester Sektor bei 90 Grad (Index 6)
    for i in 0..24 {
        cm.control.alive_ticks += 1;
        cm.sensor.euler_yaw = (i as f32 * 15.0 + 7.0).deg();
        cm.sensor.climb_rate = if i == 6 { 4.0.m_s() } else { 1.0.m_s() };
        cm.calculated.av2_climb_rate = 2.0.m_s();
        td.update(&cm);
    }
    // Geradeausflug 5 min, Kurs 180
    cm.control.fly_mode = FlyMode::StraightFlight;
    cm.control.vario_mode = mode;
    for _ in 0..3000 {
        cm.control.alive_ticks += 1;
        cm.sensor.euler_yaw = 187.0_f32.deg();
        cm.sensor.climb_rate = (-1.0).m_s();
        cm.calculated.av2_climb_rate = (-1.0).m_s();
        td.update(&cm);
    }
    // Einkreisen in Bart 2: ein Sektor gemessen
    cm.control.fly_mode = FlyMode::Circling;
    cm.control.vario_mode = VarioMode::Vario;
    cm.sensor.turn_rate = 0.3_f32.rad_s();
    cm.control.alive_ticks += 1;
    cm.sensor.euler_yaw = 187.0_f32.deg();
    cm.sensor.climb_rate = 1.0.m_s();
    cm.calculated.av2_climb_rate = 2.0.m_s();
    td.update(&cm);
    td.prepare();
    (td, cm)
}

fn werte(td: &mut thermal_data::ThermalData, cm: &CoreModel) -> Vec<f32> {
    (0..24).map(|i| td.get_dotted_item(i, cm).1).collect()
}

fn beste(td: &mut thermal_data::ThermalData, cm: &CoreModel) -> Vec<usize> {
    (0..24)
        .filter(|i| td.get_dotted_item(*i, cm).0 == cm.palette().vario.therm_ass_best)
        .collect()
}

fn schlechteste(td: &mut thermal_data::ThermalData, cm: &CoreModel) -> Vec<usize> {
    (0..24)
        .filter(|i| td.get_dotted_item(*i, cm).0 == cm.palette().vario.therm_ass_worst)
        .collect()
}

/// Alte Werte des letzten Barts stehen im neuen nicht mehr, auch wenn der Modus stets Vario war.
#[test]
fn f31_neuer_bart_uebernimmt_keine_alten_sektoren() {
    let (mut td, cm) = thermal(VarioMode::Vario);
    let v = werte(&mut td, &cm);
    assert_eq!(v[6], 0.0, "alter Bart noch da: {v:?}");
    assert!(beste(&mut td, &cm) == vec![12]);
}

/// Auch nach zwischenzeitlicher Sollfahrt zählt nur der gemessene Sektor als bester.
#[test]
fn f31_nach_sollfahrt_ist_der_gemessene_sektor_der_beste() {
    let (mut td, cm) = thermal(VarioMode::SpeedToFly);
    assert_eq!(werte(&mut td, &cm)[6], 0.0);
    assert!(beste(&mut td, &cm) == vec![12]);
}

/// Frisch ohne Messung: kein Sektor ist bester oder schlechtester.
#[test]
fn f31_ohne_messung_gibt_es_keinen_besten_sektor() {
    let cm = circling_model_of(&dev_v2::DEVICE_CONST);
    let mut td = thermal_data::ThermalData::default();
    td.prepare();
    assert!(beste(&mut td, &cm).is_empty());
    assert!(schlechteste(&mut td, &cm).is_empty());
}

/// Bei zwei gemessenen Sektoren zählt nur unter diesen. Ungemessene mit Wert 0 sind weder Bester noch Schlechtester.
#[test]
fn f31_ungemessene_sektoren_zaehlen_nicht_fuer_beste_und_schlechteste() {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    let mut td = thermal_data::ThermalData::default();
    cm.control.vario_mode = VarioMode::Vario;
    cm.control.fly_mode = FlyMode::Circling;
    // Sektor 3: +1,0 gegenüber dem Mittel, Sektor 9: +2,0: beide über null, Sektor 0 ungemessen
    for (yaw, dc) in [(52.0_f32, 1.0f32), (142.0, 2.0)] {
        cm.control.alive_ticks += 1;
        cm.sensor.euler_yaw = yaw.deg();
        cm.sensor.climb_rate = (2.0 + dc).m_s();
        cm.calculated.av2_climb_rate = 2.0.m_s();
        td.update(&cm);
    }
    td.prepare();
    assert!(beste(&mut td, &cm) == vec![9]);
    assert!(
        schlechteste(&mut td, &cm) == vec![3],
        "ungemessener Sektor 0 darf nicht schlechtester sein"
    );
}

/// Ein Wechsel der Kreisrichtung beginnt ein neues Bild.
#[test]
fn f31_wechsel_der_kreisrichtung_loescht_die_sektoren() {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    let mut td = thermal_data::ThermalData::default();
    cm.control.vario_mode = VarioMode::Vario;
    cm.control.fly_mode = FlyMode::Circling;
    cm.control.circling_direction = CirclingDirection::Right;
    cm.sensor.turn_rate = 0.3_f32.rad_s();
    for i in 0..24 {
        cm.control.alive_ticks += 1;
        cm.sensor.euler_yaw = (i as f32 * 15.0 + 7.0).deg();
        cm.sensor.climb_rate = if i == 6 { 4.0.m_s() } else { 1.0.m_s() };
        cm.calculated.av2_climb_rate = 2.0.m_s();
        td.update(&cm);
    }
    cm.control.circling_direction = CirclingDirection::Left;
    cm.sensor.turn_rate = (-0.3_f32).rad_s();
    cm.sensor.euler_yaw = 187.0_f32.deg();
    cm.sensor.climb_rate = 3.0.m_s();
    // der Wechsel gilt, wenn er 2 s anhält
    for _ in 0..25 {
        cm.control.alive_ticks += 1;
        td.update(&cm);
    }
    td.prepare();
    assert_eq!(werte(&mut td, &cm)[6], 0.0);
    assert!(beste(&mut td, &cm) == vec![12]);
}

/// Wurde lange nicht aktualisiert (Menü, andere Seite), beginnt ein neuer Bart ohne alte Werte.
#[test]
fn f31_nach_langer_pause_keine_alten_werte() {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    let mut td = thermal_data::ThermalData::default();
    cm.control.vario_mode = VarioMode::Vario;
    cm.control.fly_mode = FlyMode::Circling;
    for i in 0..24 {
        cm.control.alive_ticks += 1;
        cm.sensor.euler_yaw = (i as f32 * 15.0 + 7.0).deg();
        cm.sensor.climb_rate = if i == 6 { 4.0.m_s() } else { 1.0.m_s() };
        cm.calculated.av2_climb_rate = 2.0.m_s();
        td.update(&cm);
    }
    cm.control.alive_ticks += 6000; // 10 Minuten nicht gezeichnet
    cm.sensor.euler_yaw = 187.0_f32.deg();
    cm.sensor.climb_rate = 3.0.m_s();
    td.update(&cm);
    td.prepare();
    assert_eq!(werte(&mut td, &cm)[6], 0.0);
}

/// Im normalen Kreisen wird weiter über den ganzen Kreis gesammelt (keine Löschung ohne Grund).
#[test]
fn f31_im_kreisen_bleiben_die_werte_stehen() {
    let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
    let mut td = thermal_data::ThermalData::default();
    cm.control.vario_mode = VarioMode::Vario;
    cm.control.fly_mode = FlyMode::Circling;
    for i in 0..24 {
        cm.control.alive_ticks += 10;
        cm.sensor.euler_yaw = (i as f32 * 15.0 + 7.0).deg();
        cm.sensor.climb_rate = if i == 6 { 4.0.m_s() } else { 1.0.m_s() };
        cm.calculated.av2_climb_rate = 2.0.m_s();
        td.update(&cm);
    }
    td.prepare();
    assert_eq!(werte(&mut td, &cm)[6], 2.0);
    assert!(beste(&mut td, &cm) == vec![6]);
}

// ---------------------------------------------------------------- Fund 32

#[test]
fn f32_hilfsfunktion() {
    assert_eq!(format!("{:.0}", no_minus_zero(-0.3, 0)), "0");
    assert_eq!(format!("{:.0}", no_minus_zero(-0.0, 0)), "0");
    assert_eq!(format!("{:.1}", no_minus_zero(-0.04, 1)), "0.0");
    assert_eq!(format!("{:.1}", no_minus_zero(-0.06, 1)), "-0.1");
    assert_eq!(format!("{:.0}", no_minus_zero(-0.7, 0)), "-1");
    assert_eq!(format!("{:.0}", no_minus_zero(0.4, 0)), "0");
    assert_eq!(format!("{:.0}", no_minus_zero(2.5, 0)), "2"); // Runden unverändert
    assert_eq!(format!("{:.0}", no_minus_zero(-12.4, 0)), "-12");
    assert!(no_minus_zero(f32::NAN, 0).is_nan());
}

#[test]
fn f32_einheiten_zeigen_kein_minus_null() {
    let cm = circling_model_of(&dev_v2::DEVICE_CONST);
    assert_eq!(
        cm.config
            .unit_horizontal_speed
            .value_str((-0.4).km_h())
            .as_str(),
        "0"
    );
    assert_eq!(
        cm.config
            .unit_vertical_speed
            .value_str((-0.04).m_s())
            .as_str(),
        "0.0"
    );
    assert_eq!(
        cm.config
            .unit_vertical_speed
            .value_str((-0.4).m_s())
            .as_str(),
        "-0.4"
    );
    assert_eq!(
        cm.config
            .unit_horizontal_speed
            .value_str((-3.0).km_h())
            .as_str(),
        "-3"
    );
}

/// Drift, Nick und Schiebewinkel um null: dasselbe Bild wie bei genau null (kein "-0°").
#[test]
fn f32_winkelzeilen_zeigen_kein_minus_null() {
    let mut a = circling_model_of(&dev_v2::DEVICE_CONST);
    a.sensor.euler_yaw = 100.0_f32.deg();
    a.sensor.gps_track = 100.0_f32.deg();
    a.sensor.euler_pitch = 0.0_f32.deg();
    a.sensor.slip_angle = 0.0_f32.deg();
    let ref_px = info_px(&mut a, LineView::DriftAngle, LineView::SlipAngle);
    let ref_pitch = info_px(&mut a, LineView::PitchAngle, LineView::SlipAngle);

    let mut b = circling_model_of(&dev_v2::DEVICE_CONST);
    b.sensor.euler_yaw = 100.3_f32.deg(); // Track minus Kurs = -0,3
    b.sensor.gps_track = 100.0_f32.deg();
    b.sensor.slip_angle = (-0.3_f32).deg();
    b.sensor.euler_pitch = (-0.3_f32).deg();
    assert!(
        info_px(&mut b, LineView::DriftAngle, LineView::SlipAngle) == ref_px,
        "Drift/Schieben zeigt -0"
    );
    assert!(
        info_px(&mut b, LineView::PitchAngle, LineView::SlipAngle) == ref_pitch,
        "Nick zeigt -0"
    );
}

/// Ohne gültigen Kurs zeigen Windpfeile (Geradeausflug) und Zentrierhilfen nichts an, statt in eine
/// falsche Richtung zu zeigen. Im Kreisflug sind die Windpfeile nach Norden ausgerichtet und bleiben.
#[test]
fn f30_ohne_kurs_keine_pfeile_und_keine_zentrierhilfe() {
    use CenterView::*;
    let bild = |mode: FlyMode, view: CenterView, yaw: f32| {
        let mut cm = circling_model_of(&dev_v2::DEVICE_CONST);
        cm.config.base_display = BaseDisplay::Vario;
        cm.control.fly_mode = mode;
        cm.config.center_circling = view;
        cm.config.center_straight = view;
        cm.sensor.airspeed = AirSpeed::from_tas_at_nn(100.0.km_h());
        cm.sensor.wind_vector = WindVector::new(60.0.km_h(), 200.0_f32.deg());
        cm.sensor.average_wind = WindVector::new(20.0.km_h(), 250.0_f32.deg());
        cm.sensor.euler_yaw = yaw.deg();
        draw_on::<480, 480>(&mut cm).px
    };
    for (mode, view) in [
        (FlyMode::StraightFlight, SingleArrowStraight),
        (FlyMode::StraightFlight, DoubleArrowStraight),
        (FlyMode::Circling, ThermalAssistant1),
        (FlyMode::Circling, ThermalAssistant2),
    ] {
        let ohne = bild(mode, view, f32::NAN);
        assert!(
            bild(mode, view, 10.0) != ohne,
            "Kontrolle {}: mit Kurs wird gezeichnet",
            view.name()
        );
        // Flugzeugsymbol darf bleiben, deshalb Vergleich mit zwei verschiedenen ungültigen Werten
        // und mit der leeren Mitte
        assert!(
            ohne == bild(mode, view, 1e30),
            "{}: hängt vom ungültigen Kurs ab",
            view.name()
        );
        if mode == FlyMode::Circling {
            assert!(
                ohne == bild(mode, None, 10.0),
                "{}: Mitte nicht leer",
                view.name()
            );
        }
    }
    assert!(
        bild(FlyMode::Circling, SingleArrowCircling, f32::NAN)
            == bild(FlyMode::Circling, SingleArrowCircling, 10.0),
        "Nordausgerichteter Windpfeil im Kreisflug hängt nicht vom Kurs ab"
    );
}

//! Funde 6, 7, 8, 9, 25, 26, 27, 28 (Gruppe C). Jeder Test verlangt das RICHTIGE Verhalten.
use can_update::TransmittingCommand;
use corelib::*;
use heapless::spsc::Queue;

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [1, 0, 0, 0],
};

#[allow(dead_code, unused_imports)]
#[rustfmt::skip]
#[path = "../../device/larus_frontend_v1/src/dev_const.rs"]
mod dev_const;

const UUID: u32 = 0x1234_5678;

macro_rules! umgebung {
    ($cm:ident, $cc:ident, $ms:ident, $idle:ident) => {
        let mut $cm = CoreModel::new(&dev_const::DEVICE_CONST, UUID);
        #[allow(unused_mut)]
        let (p_idle, mut $idle) = spsc_queue!(QIdleEvents);
        let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
        let (p_tx, _c_tx) = spsc_queue!(QTxFrames<10>);
        #[allow(unused_mut)]
        let mut $cc = CoreController::new(&mut $cm, p_idle, c_pers, p_tx);
        #[allow(unused_mut)]
        let mut $ms: u32 = 0;
        lauf(&mut $cc, &mut $cm, &mut $ms, 1500);
    };
}

fn lauf(cc: &mut CoreController, cm: &mut CoreModel, ms: &mut u32, dauer: u32) {
    for _ in 0..dauer {
        *ms += 1;
        cc.tick_1ms(*ms as u16, cm);
    }
}
fn taste(cc: &mut CoreController, cm: &mut CoreModel, k: KeyEvent) {
    cc.event_handler(Event::KeyItem(k), cm);
}

// ---------- 6: GPRMC ----------
fn pruefsumme_ok(s: &str) -> bool {
    let s = s.trim();
    let (body, cs) = s[1..].split_once('*').expect("kein *");
    body.bytes().fold(0u8, |a, b| a ^ b) == u8::from_str_radix(cs, 16).unwrap()
}
fn rmc(cc: &mut CoreController, cm: &mut CoreModel) -> String {
    cc.nmea_buffer.to_send.clear();
    cc.nmea_cyclic_1s();
    let mut r = String::new();
    while let Some(s) = cc.nmea_next(cm) {
        let s = String::from_utf8_lossy(s).to_string();
        if s.starts_with("$GPRMC") {
            r = s;
        }
    }
    r
}
#[test]
fn f6_rmc_ohne_gps_ist_ungueltig() {
    umgebung!(cm, cc, ms, _idle);
    cm.sensor.gps_state = GpsState::NoGps;
    let s = rmc(&mut cc, &mut cm);
    let f: Vec<&str> = s.split(',').collect();
    assert_eq!(f[2], "V", "Status: {s}");
    assert!(f.last().unwrap().starts_with("N*"), "Modus: {s}");
    assert!(pruefsumme_ok(&s), "Prüfsumme: {s}");
}
#[test]
fn f6_rmc_mit_gps_bleibt_gueltig() {
    umgebung!(cm, cc, ms, _idle);
    cm.sensor.gps_state = GpsState::PosAvail;
    let s = rmc(&mut cc, &mut cm);
    let f: Vec<&str> = s.split(',').collect();
    assert_eq!(f[2], "A", "{s}");
    assert!(f.last().unwrap().starts_with("A*"), "{s}");
    assert!(pruefsumme_ok(&s), "{s}");
    cm.sensor.gps_state = GpsState::HeadingAvail;
    assert_eq!(rmc(&mut cc, &mut cm).split(',').nth(2), Some("A"));
}

// ---------- 7: '$' startet neu ----------
fn satz(body: &str) -> String {
    let cs = body.bytes().fold(0u8, |a, b| a ^ b);
    format!("${body}*{cs:02X}\r\n")
}
#[test]
fn f7_abgeschnittener_satz_verschluckt_naechsten_nicht() {
    let gut = satz("PLARS,H,MC,2.5");
    for rest in [
        "$PLARS,H,BAL,0".to_string(),
        "$PLARS,H,BAL,0.5*".to_string(),
    ] {
        umgebung!(cm, cc, ms, _idle);
        cc.nmea_recv_slice(&mut cm, rest.as_bytes());
        cc.nmea_recv_slice(&mut cm, gut.as_bytes());
        let mc = cm.config.mc_cready.to_m_s();
        assert!((mc - 2.5).abs() < 1e-3, "Rest {rest:?}: MC {mc}");
    }
}
// ---------- 8: Minuten ----------
fn lat(d: f64) -> String {
    tformat!(30, "{:n}", Latitude(Coord::from_deg(d)))
        .unwrap()
        .as_str()
        .to_string()
}
fn lon(d: f64) -> String {
    tformat!(30, "{:n}", Longitude(Coord::from_deg(d)))
        .unwrap()
        .as_str()
        .to_string()
}
#[test]
fn f8_uebertrag_statt_minuten_60() {
    assert_eq!(lat(49.99999999), "5000.00000,N");
    assert_eq!(lat(-49.99999999), "5000.00000,S");
    assert_eq!(lon(119.99999999), "12000.00000,E");
    assert_eq!(lon(-119.99999999), "12000.00000,W");
    assert_eq!(lat(49.0 + 59.999996 / 60.0), "5000.00000,N");
}
#[test]
fn f8_normale_werte_und_grenzen() {
    assert_eq!(lat(49.5), "4930.00000,N");
    assert_eq!(lat(-49.5), "4930.00000,S");
    assert_eq!(lon(8.25), "00815.00000,E");
    assert_eq!(lon(-8.25), "00815.00000,W");
    assert_eq!(lat(0.0), "0000.00000,N");
    assert_eq!(lat(49.0 + 59.99994 / 60.0), "4959.99994,N");
    assert_eq!(lat(90.0), "9000.00000,N");
    assert_eq!(lat(-90.0), "9000.00000,S");
    assert_eq!(lon(180.0), "18000.00000,E");
    assert_eq!(lon(-180.0), "18000.00000,W");
}
#[test]
fn f8_glatte_grade_nie_60() {
    for g in 0..=180i32 {
        let d = ((g * 10_000_000) as f64) * 1.0e-7;
        for s in [lon(d), lon(-d), lat(d), lat(-d)] {
            assert!(!s.contains("60.00000"), "{g}: {s}");
        }
        assert_eq!(lon(d), format!("{:03}00.00000,E", g));
    }
}

#[test]
fn f8_feste_stellen_mit_fuehrenden_nullen() {
    // Breite ddmm.mmmmm, Länge dddmm.mmmmm
    assert_eq!(lat(5.5), "0530.00000,N");
    assert_eq!(lat(-5.5), "0530.00000,S");
    assert_eq!(lat(0.0), "0000.00000,N");
    assert_eq!(lon(0.0), "00000.00000,E");
    assert_eq!(lon(8.0 + 5.0 / 60.0), "00805.00000,E");
    assert_eq!(lon(-(8.0 + 5.0 / 60.0)), "00805.00000,W");
    assert_eq!(lat(47.0 + 5.0 / 60.0), "4705.00000,N");
    assert_eq!(lat(-(47.0 + 5.0 / 60.0)), "4705.00000,S");
    assert_eq!(lon(120.0), "12000.00000,E");
    assert_eq!(lon(-120.0), "12000.00000,W");
    assert_eq!(lon(180.0), "18000.00000,E");
    assert_eq!(lon(-180.0), "18000.00000,W");
    assert_eq!(lat(0.0 + 0.5 / 60.0), "0000.50000,N");
}
#[test]
fn f8_saetze_mit_koordinaten_laenge_und_pruefsumme() {
    umgebung!(cm, cc, ms, _idle);
    cm.sensor.gps_state = GpsState::PosAvail;
    cm.sensor.gps_lat = Latitude(Coord::from_deg(-5.5));
    cm.sensor.gps_lon = Longitude(Coord::from_deg(-179.99999));
    cm.sensor.gps_altitude = 9999.9.m();
    cm.sensor.gps_geo_seperation = (-999.9).m();
    cm.sensor.gps_sats = 99;
    cc.nmea_buffer.to_send.clear();
    cc.nmea_cyclic_1s();
    let mut n = 0;
    while let Some(s) = cc.nmea_next(&mut cm) {
        let s = String::from_utf8_lossy(s).to_string();
        if s.starts_with("$GPRMC") || s.starts_with("$GPGGA") {
            n += 1;
            assert!(
                s.contains(",0530.00000,S,17959.99940,W,")
                    || s.contains(",0530.00000,S,18000.00000,W,"),
                "{s}"
            );
            assert!(s.ends_with("\r\n") && pruefsumme_ok(&s), "{s}");
            assert!(s.len() <= 82, "{s}");
        }
    }
    assert_eq!(n, 2);
}

// ---------- 9: Parser ----------
#[test]
fn f9_ohne_ziffer_ist_fehler() {
    for s in [&b"-"[..], b".", b"-.", b"1.5.3", b"1..5", b"+", b"1-"] {
        assert!(f32::from_slice(s).is_err(), "{:?}", s);
    }
    assert!(i32::from_slice(b"-").is_err());
    assert!(i32::from_slice(b"").is_err());
}
#[test]
fn f9_bisher_gueltige_eingaben_bleiben() {
    assert_eq!(f32::from_slice(b"-1.5"), Ok(-1.5));
    assert_eq!(f32::from_slice(b".5"), Ok(0.5));
    assert_eq!(f32::from_slice(b"5."), Ok(5.0));
    assert_eq!(f32::from_slice(b"0"), Ok(0.0));
    assert_eq!(f32::from_slice(b"-0.0"), Ok(-0.0));
    assert_eq!(i32::from_slice(b"-12"), Ok(-12));
    assert_eq!(i32::from_slice(b"0"), Ok(0));
}
#[test]
fn f9_satz_mit_minus_aendert_mc_nicht() {
    umgebung!(cm, cc, ms, _idle);
    cc.nmea_recv_slice(&mut cm, satz("PLARS,H,MC,1.5").as_bytes());
    cc.nmea_recv_slice(&mut cm, satz("PLARS,H,MC,-").as_bytes());
    assert!((cm.config.mc_cready.to_m_s() - 1.5).abs() < 1e-3);
}

// ---------- 25: Timer schließen fremde Overlays nicht ----------
fn generic(cc: &mut CoreController, cm: &mut CoreModel, id: u16, d: CanFrame) {
    cc.read_can_frame(
        cm,
        &Frame::Generic(GenericFrame {
            can_frame: d,
            generic_id: id,
        }),
    );
}
fn update_init(cc: &mut CoreController, cm: &mut CoreModel) {
    let p = TransmittingCommand::UpdateInit {
        image_len: 100_000,
        uuid: UUID,
    }
    .encode()
    .unwrap();
    generic(cc, cm, 3, CanFrame::from_slice(0, p.as_slice().unwrap()));
    assert!(
        cm.fw_update.state == DeviceEvent::PrepareFwUpload,
        "Update nicht angenommen"
    );
}
#[test]
fn f25_update_anzeige_bleibt_nach_editor_timer() {
    umgebung!(cm, cc, ms, _idle);
    taste(&mut cc, &mut cm, KeyEvent::Rotary1Right);
    lauf(&mut cc, &mut cm, &mut ms, 1000);
    update_init(&mut cc, &mut cm);
    let upload = cm.config.overlay1_display;
    lauf(&mut cc, &mut cm, &mut ms, 6000);
    assert!(
        cm.config.overlay1_display == upload,
        "Update-Anzeige verschwunden"
    );
    assert!(!cm.control.editor.active);
}
#[test]
fn f25_update_anzeige_bleibt_nach_menue_timer() {
    umgebung!(cm, cc, ms, _idle);
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    lauf(&mut cc, &mut cm, &mut ms, 25_000);
    update_init(&mut cc, &mut cm);
    let upload = cm.config.overlay1_display;
    lauf(&mut cc, &mut cm, &mut ms, 8_000);
    assert!(
        cm.config.overlay1_display == upload,
        "Update-Anzeige verschwunden"
    );
}
#[test]
fn f25_menue_timer_schliesst_eigenes_menue() {
    umgebung!(cm, cc, ms, _idle);
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    assert!(matches!(
        cm.config.overlay1_display,
        Overlay1Display::Menu(_)
    ));
    lauf(&mut cc, &mut cm, &mut ms, 35_000);
    assert!(cm.config.overlay1_display == Overlay1Display::None);
}
#[test]
fn f25_editor_timer_schliesst_eigenen_editor() {
    umgebung!(cm, cc, ms, _idle);
    taste(&mut cc, &mut cm, KeyEvent::Rotary1Right);
    assert!(matches!(
        cm.config.overlay1_display,
        Overlay1Display::Editor(_)
    ));
    lauf(&mut cc, &mut cm, &mut ms, 6000);
    assert!(cm.config.overlay1_display == Overlay1Display::None);
}

// ---------- 26: Reset-Editoren ----------
fn loeschungen(idle: &mut CIdleEvents) -> Vec<String> {
    let mut v = vec![];
    while let Some(e) = idle.dequeue() {
        match e {
            IdleEvent::ClearEepromItems(l) => v.push(format!("ClearEepromItems({} IDs)", l.len())),
            IdleEvent::SetEepromItem(i) if i.id == PersistenceId::DeleteAll => {
                v.push("DeleteAll".into())
            }
            _ => (),
        }
    }
    v
}
fn oeffne(cm: &mut CoreModel, cc: &mut CoreController, e: Editable) {
    if cm.control.menu_control.menu.name != menu::full::USAGE_MODE_AND_PROFILE.name {
        taste(cc, cm, KeyEvent::BtnEncS3);
        cm.control.menu_control.menu = &menu::full::USAGE_MODE_AND_PROFILE;
    }
    let lvl = cm.control.menu_control.menu.level;
    cm.control.menu_control.pos[lvl] = 0;
    let n = if e == Editable::ResetConfig { 2 } else { 3 };
    for _ in 0..n {
        taste(cc, cm, KeyEvent::Rotary2Right);
    }
    taste(cc, cm, KeyEvent::BtnEnc);
    assert!(
        cm.control.editor.active && cm.control.editor.target == e,
        "Editor nicht offen"
    );
}
#[test]
fn f26_config_reset_vorauswahl_ist_do_not_change() {
    umgebung!(cm, cc, ms, idle);
    loeschungen(&mut idle);
    oeffne(&mut cm, &mut cc, Editable::ResetConfig);
    assert_eq!(
        cm.control.editor.get_value_line(&cm).as_str(),
        "Do not change"
    );
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    lauf(&mut cc, &mut cm, &mut ms, 500);
    let l = loeschungen(&mut idle);
    assert!(l.is_empty(), "Enter ohne Drehen löst aus: {l:?}");
}
#[test]
fn f26_config_reset_drehen_und_enter_loest_aus() {
    umgebung!(cm, cc, ms, idle);
    loeschungen(&mut idle);
    oeffne(&mut cm, &mut cc, Editable::ResetConfig);
    taste(&mut cc, &mut cm, KeyEvent::Rotary2Right);
    assert_eq!(
        cm.control.editor.get_value_line(&cm).as_str(),
        "Default Config"
    );
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    lauf(&mut cc, &mut cm, &mut ms, 500);
    let l = loeschungen(&mut idle);
    assert!(
        l.len() == 1 && l[0].starts_with("ClearEepromItems("),
        "{l:?}"
    );
}
#[test]
fn f26_factory_reset_nach_timeout_nicht_vorgemerkt() {
    umgebung!(cm, cc, ms, idle);
    loeschungen(&mut idle);
    oeffne(&mut cm, &mut cc, Editable::FactoryReset);
    assert_eq!(
        cm.control.editor.get_value_line(&cm).as_str(),
        "Do not change"
    );
    taste(&mut cc, &mut cm, KeyEvent::Rotary2Right);
    assert_eq!(cm.control.editor.get_value_line(&cm).as_str(), "Delete all");
    lauf(&mut cc, &mut cm, &mut ms, 5000);
    assert!(!cm.control.editor.active);
    oeffne(&mut cm, &mut cc, Editable::FactoryReset);
    assert_eq!(
        cm.control.editor.get_value_line(&cm).as_str(),
        "Do not change"
    );
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    lauf(&mut cc, &mut cm, &mut ms, 500);
    assert!(loeschungen(&mut idle).is_empty());
}
#[test]
fn f26_factory_reset_drehen_und_enter_loest_aus() {
    umgebung!(cm, cc, ms, idle);
    loeschungen(&mut idle);
    oeffne(&mut cm, &mut cc, Editable::FactoryReset);
    taste(&mut cc, &mut cm, KeyEvent::Rotary2Right);
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    lauf(&mut cc, &mut cm, &mut ms, 500);
    assert_eq!(loeschungen(&mut idle), ["DeleteAll"]);
}

// ---------- 27: veralteter Wert ----------
#[test]
fn f27_ballast_editor_nutzt_aktuellen_wert() {
    umgebung!(cm, cc, ms, _idle);
    cm.glider_data.basic_glider_data.max_ballast = 200.0;
    cm.glider_data.water_ballast = 100.0.kg();
    taste(&mut cc, &mut cm, KeyEvent::Btn2);
    assert!(cm.control.editor.active && cm.control.editor.target == Editable::WaterBallast);
    cm.glider_data.water_ballast = 80.0.kg(); // von außen geändert
    taste(&mut cc, &mut cm, KeyEvent::Rotary2Right);
    assert!((cm.glider_data.water_ballast.to_kg() - 81.0).abs() < 0.01);
}
#[test]
fn f27_enter_ohne_aenderung_stellt_nichts_zurueck() {
    umgebung!(cm, cc, ms, _idle);
    cm.glider_data.basic_glider_data.max_ballast = 200.0;
    cm.glider_data.water_ballast = 100.0.kg();
    taste(&mut cc, &mut cm, KeyEvent::Btn2);
    cm.glider_data.water_ballast = 97.5.kg();
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    assert!((cm.glider_data.water_ballast.to_kg() - 97.5).abs() < 0.01);
}
#[test]
fn f27_mccready_von_aussen_wird_uebernommen() {
    umgebung!(cm, cc, ms, _idle);
    taste(&mut cc, &mut cm, KeyEvent::Btn1);
    assert!(cm.control.editor.target == Editable::McCready);
    cm.config.mc_cready = 3.0.m_s();
    taste(&mut cc, &mut cm, KeyEvent::BtnEnc);
    assert!(
        (cm.config.mc_cready.to_m_s() - 3.0).abs() < 0.01,
        "{}",
        cm.config.mc_cready.to_m_s()
    );
}

// ---------- 28: Tasten nur auf oberste Ebene ----------
fn enum_editor_im_menue(cc: &mut CoreController, cm: &mut CoreModel) {
    taste(cc, cm, KeyEvent::BtnEncS3);
    taste(cc, cm, KeyEvent::BtnEnc);
    taste(cc, cm, KeyEvent::Rotary2Right);
    taste(cc, cm, KeyEvent::Rotary2Right);
    taste(cc, cm, KeyEvent::BtnEnc);
    assert_eq!(cm.control.menu_control.menu.name, "Units");
    taste(cc, cm, KeyEvent::BtnEnc);
    assert!(cm.control.editor.active && cm.control.editor.target == Editable::UnitHorizontalSpeed);
}
#[test]
fn f28_rotary1_laesst_menue_unter_editor_in_ruhe() {
    umgebung!(cm, cc, ms, _idle);
    enum_editor_im_menue(&mut cc, &mut cm);
    let l = cm.control.menu_control.menu.level;
    let pos = cm.control.menu_control.pos[l];
    taste(&mut cc, &mut cm, KeyEvent::Rotary1Right);
    assert!(cm.control.editor.active);
    assert_eq!(cm.control.menu_control.pos[l], pos);
}
#[test]
fn f28_esc_schliesst_nur_den_editor() {
    umgebung!(cm, cc, ms, _idle);
    enum_editor_im_menue(&mut cc, &mut cm);
    taste(&mut cc, &mut cm, KeyEvent::BtnEsc);
    lauf(&mut cc, &mut cm, &mut ms, 300);
    assert!(!cm.control.editor.active, "Editor noch offen");
    assert_eq!(
        cm.control.menu_control.menu.name, "Units",
        "Menü gewechselt"
    );
    assert!(matches!(
        cm.config.overlay1_display,
        Overlay1Display::Menu(_)
    ));
}

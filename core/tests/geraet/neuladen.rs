use super::*;
use PersistenceId as P;

fn mit_ballast() -> i32 {
    (0..100)
        .find(|i| polar_store::from_raw_idx(*i).max_ballast >= 200.0)
        .unwrap() as i32
}
fn u8_wert(g: &mut Geraet, id: P, w: u8) {
    persist::persist_set(&mut g.cc, &mut g.cm, Variant::U8(w), id, Echo::None);
}
fn muster(g: &mut Geraet, i: i32) {
    persist::persist_set(&mut g.cc, &mut g.cm, Variant::I32(i), P::Glider, Echo::None);
}
fn sinken(g: &Geraet) -> f32 {
    let v = AirSpeed::from_speeds(150.0.km_h(), 150.0.km_h());
    g.cc.polar.sink_rate(v).to_m_s()
}

/// Nach dem Werksreset rechnet der Regler mit der Polare des Standardmusters
#[test]
fn polare_nach_werksreset() {
    let chip = leerer_chip();
    let mut g = drei_profile(&chip);
    muster(&mut g, mit_ballast());
    g.warte(3000);
    neu_laden(&mut g, "werk");
    g.warte(30_000);
    let mut n = Geraet::start(&chip);
    n.warte(30_000);
    assert_eq!(g.cm.config.glider_idx, n.cm.config.glider_idx);
    let (da, neu) = (sinken(&g), sinken(&n));
    assert!(
        (da - neu).abs() < 0.001,
        "Sinken 150 km/h: da {da}, nach Neustart {neu}"
    );
}

/// Filterzeit des übersprungenen Profils bleibt im Regler
#[test]
fn filterzeit_uebersprungenes_profil() {
    let mut falsch = vec![];
    for abstand in 0..250 {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        g.wechsle(1);
        g.warte(1500);
        g.setze(P::TcClimbRate, 120.0, Echo::None);
        g.warte(1500);
        g.wechsle(2);
        g.warte(3000);
        g.wechsle(1);
        g.warte(abstand);
        g.wechsle(2);
        g.warte(3000);
        let sprung = |g: &mut Geraet| {
            for i in 0..4000 {
                g.cm.sensor.climb_rate = if i < 3000 { 0.0.m_s() } else { 3.0.m_s() };
                g.warte(1);
            }
            g.cm.calculated.av2_climb_rate.to_m_s()
        };
        let mut n = Geraet::start(&chip);
        let (da, neu) = (sprung(&mut g), sprung(&mut n));
        if (da - neu).abs() > 0.01 {
            falsch.push((abstand, g.cm.config.av2_climb_rate_tc, da, neu));
        }
    }
    assert!(
        falsch.is_empty(),
        "{} von 250: {:?}",
        falsch.len(),
        &falsch[..falsch.len().min(3)]
    );
}

/// Zurücksetzen, während noch ein Profil geladen wird: Reste stehen im Regler
#[test]
fn werksreset_waehrend_des_ladens() {
    let mut falsch = vec![];
    for abstand in 0..250 {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        u8_wert(&mut g, P::GearPinConfig, 1);
        u8_wert(&mut g, P::GearAlarmMode, 0);
        g.setze(P::FlowEmpty, 90.0, Echo::None);
        g.warte(1500);
        g.wechsle(1);
        g.warte(abstand);
        neu_laden(&mut g, "werk");
        g.warte(3000);
        let (f, r) = (
            g.cc.gear_alarm_control.gear_pin_function() as u8,
            g.cc.drain_control.flow_rate_offset,
        );
        if (f, r) != (0, 30.0) {
            falsch.push((abstand, f, r));
        }
    }
    assert!(
        falsch.is_empty(),
        "{} von 250: {:?}",
        falsch.len(),
        &falsch[..falsch.len().min(3)]
    );
}

/// Blitzer an (über 40 km/h oder Probe), dann Werksreset: bleibt der Ausgang an?
#[test]
fn blitzer_nach_werksreset() {
    let mut g = drei_profile(&leerer_chip());
    u8_wert(&mut g, P::FlashControl, 2); // Opened: High = an
    g.warte(1500);
    g.cc.flash_control.activate_test();
    let mut aus = None;
    let mut lauf = |g: &mut Geraet, ms: u32| {
        for _ in 0..ms {
            g.ms = g.ms.wrapping_add(1);
            g.uhr += 1;
            g.cc.tick_1ms(g.ms, &mut g.cm);
            while let Some(e) = g.idle.dequeue() {
                if let IdleEvent::Output1(s) = e {
                    aus = Some(s);
                }
                g.auftrag(e);
            }
        }
        aus
    };
    assert_eq!(lauf(&mut g, 3000), Some(PinState::High));
    neu_laden(&mut g, "werk");
    assert_eq!(
        lauf(&mut g, 30_000),
        Some(PinState::Low),
        "30 s nach dem Werksreset"
    );
}

/// Unzulässiger Ballast über CAN während des Ladens: der Wert des Piloten bleibt
#[test]
fn zu_grosser_can_ballast_waehrend_des_ladens() {
    let mut falsch = vec![];
    for abstand in (0..600).step_by(5) {
        let mut g = drei_profile(&leerer_chip());
        muster(&mut g, mit_ballast());
        g.warte(1500);
        g.setze(P::WaterBallast, 50.0, Echo::None);
        g.warte(1500);
        let max = g.cm.glider_data.basic_glider_data.max_ballast;
        g.wechsle(2);
        g.warte(abstand);
        g.can_wert(CanConfigId::WaterBallast as u16, max + 20.0);
        g.warte(4000);
        let da = g.cm.glider_data.water_ballast.to_kg();
        if da != 50.0 {
            falsch.push((abstand, da));
        }
    }
    assert!(
        falsch.is_empty(),
        "{} von 120: {:?}",
        falsch.len(),
        &falsch[..falsch.len().min(3)]
    );
}

/// NMEA-Ballastanteil während des Ladens: kommt er an?
#[test]
fn ballastanteil_kommt_an() {
    let (mut verloren, mut verkehrt) = (vec![], vec![]);
    for m in [0, mit_ballast()] {
        for abstand in (0..600).step_by(5) {
            let mut g = drei_profile(&leerer_chip());
            muster(&mut g, m);
            g.warte(1500);
            g.setze(P::WaterBallast, 20.0, Echo::None);
            g.warte(1500);
            let max = g.cm.glider_data.basic_glider_data.max_ballast;
            g.wechsle(2);
            g.warte(abstand);
            anteil(&mut g, "nmea");
            g.warte(4000);
            let da = g.cm.glider_data.water_ballast.to_kg();
            if da == 20.0 {
                verloren.push((m, abstand));
            } else if (da - max / 2.0).abs() > 0.5 {
                verkehrt.push((m, abstand, da));
            }
        }
    }
    assert!(
        verloren.is_empty() && verkehrt.is_empty(),
        "verloren {} {:?}, verkehrt {} {:?}, von 240",
        verloren.len(),
        verloren.first(),
        verkehrt.len(),
        verkehrt.first()
    );
}

/// Zwischenspeicher zweimal voll, am Ende der Profilwechsel. `n` verschiedene Werte
fn stau(n: usize) -> Vec<(u32, f32, u8)> {
    let mut falsch = vec![];
    for abstand in (0..700).step_by(20) {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        let voll = |g: &mut Geraet| {
            muster(g, 5);
            for (id, w) in [
                (P::Bugs, 1.3),
                (P::PilotWeight, 88.0),
                (P::CenterFrequency, 700.0),
                (P::BatteryGood, 12.0),
                (P::BatteryLow, 11.0),
                (P::McCready, 1.5),
                (P::SoundSpreading, 1.5),
                (P::Qnh, 1000.0),
                (P::TcClimbRate, 20.0),
                (P::TcSpeedToFly, 5.0),
                (P::EnergyArrowMult, 1.0),
                (P::EmptyMass, 300.0),
                (P::StfUpperLimit, 5.0),
                (P::StfLowerLimit, -5.0),
                (P::MaxBallast, 100.0),
            ]
            .into_iter()
            .take(n - 1)
            {
                g.setze(id, w, Echo::None);
            }
        };
        voll(&mut g);
        g.warte(abstand);
        persist::restore_stanard_proflile(&mut g.cm, &mut g.cc);
        voll(&mut g);
        g.wechsle(1);
        g.warte(4000);
        g = Geraet::start(&chip);
        let ist = (g.cm.glider_data.bugs(), g.cm.config.user_profile);
        if ist != (1.10, 1) {
            falsch.push((abstand, ist.0, ist.1));
        }
    }
    falsch
}
#[test]
fn stau_mit_vollem_zwischenspeicher() {
    let f: Vec<_> = (8..=16).map(|n| (n, stau(n).len())).collect();
    assert!(
        f.iter().all(|x| x.1 == 0),
        "(Werte, Fehler von 35) {f:?} {:?}",
        stau(16).first()
    );
}

/// Ballastanteil in den ersten Millisekunden nach dem Einschalten
#[test]
fn ballastanteil_beim_einschalten() {
    let mut falsch = vec![];
    for abstand in 0..100 {
        let chip = leerer_chip();
        let mut g = drei_profile(&chip);
        muster(&mut g, mit_ballast());
        g.warte(1500);
        g.setze(P::WaterBallast, 100.0, Echo::None);
        g.warte(1500);
        let max = g.cm.glider_data.basic_glider_data.max_ballast;
        let mut g = roh(&chip);
        g.lade(0);
        g.warte(abstand);
        anteil(&mut g, "nmea");
        g.warte(4000);
        let da = g.cm.glider_data.water_ballast.to_kg();
        if (da - max / 2.0).abs() > 0.5 && da != 100.0 {
            falsch.push((abstand, da, max));
        }
    }
    assert!(
        falsch.is_empty(),
        "{} von 100: {:?}",
        falsch.len(),
        &falsch[..falsch.len().min(3)]
    );
}
/// Gerät, dessen Laden erst noch beginnt
fn roh(chip: &Chip) -> Geraet {
    let leer = leerer_chip();
    let mut g = Geraet::start(&leer);
    let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
    let (p_idle, idle) = Box::leak(Box::new(QIdleEvents::new())).split();
    let (to_app, c_pers) = Box::leak(Box::new(QPersistenceItems::new())).split();
    let (p_tx, tx) = Box::leak(Box::new(QTxFrames::<10>::new())).split();
    let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
    cc.recalc_glider(&mut cm);
    g.eeprom = Eeprom::new(chip.clone(), persist::profile_always_0)
        .ok()
        .unwrap();
    (g.cm, g.cc, g.idle, g.to_app, g.tx) = (cm, cc, idle, to_app, tx);
    (g.ms, g.uhr, g.frei) = (0, 0, 0);
    g
}

/// Fahrwerkswarnung stummgeschaltet, dann Profilwechsel: Symbol muss bleiben
#[test]
fn stumme_fahrwerkswarnung_behaelt_symbol() {
    for art in ["wechsel1", "loeschen"] {
        let mut g = drei_profile(&leerer_chip());
        u8_wert(&mut g, P::GearPinConfig, 1);
        u8_wert(&mut g, P::GearAlarmMode, 0);
        g.warte(1500);
        let Geraet { cm, cc, .. } = &mut g;
        assert!(cc.gear_alarm_control.set_gear_pin_state(cm, PinState::Low));
        cc.gear_alarm_control.silent_mode(cm);
        let vor = g.cm.control.vislible_icons.iter().count();
        neu_laden(&mut g, art);
        g.warte(5000);
        let nach = g.cm.control.vislible_icons.iter().count();
        assert!(
            g.cc.gear_alarm_control.is_audible() || vor == nach,
            "{art}: stumm, Symbol {vor} -> {nach}"
        );
    }
}

/// Der CAN-Verteiler meldet die Hauptrolle nur einmal nach dem Einschalten
#[test]
fn hauptrolle_am_can_ueberlebt_profilwechsel() {
    let mut g = drei_profile(&leerer_chip());
    g.cc.read_can_frame(&mut g.cm, &Frame::IsMaster(true));
    let zahl = |g: &mut Geraet| {
        g.gesendet.clear();
        g.warte(12_000);
        let soll = format!(
            "{:?}",
            g.cm.can_frame_sys_config(CanConfigId::Bugs).unwrap()
        );
        g.gesendet
            .iter()
            .filter(|f| format!("{f:?}") == soll)
            .count()
    };
    let vor = zahl(&mut g);
    g.wechsle(1);
    g.warte(3000);
    let nach = zahl(&mut g);
    assert!(
        vor > 0 && nach > 0,
        "Mücken-Meldungen in 12 s: vor {vor}, nach Wechsel {nach}"
    );
}

fn kg(g: &Geraet) -> f32 {
    g.cm.glider_data.water_ballast.to_kg()
}
/// Gerät mit einem Muster mit Ballast und 50 kg an Bord
fn mit_50_kg() -> (Geraet, f32) {
    let mut g = drei_profile(&leerer_chip());
    muster(&mut g, mit_ballast());
    g.warte(1500);
    g.setze(P::WaterBallast, 50.0, Echo::None);
    g.warte(1500);
    let max = g.cm.glider_data.basic_glider_data.max_ballast;
    (g, max)
}

/// Anteil und kg über CAN während des Ladens kommen an, auch nach verlorenem Ladeauftrag
#[test]
fn ballast_ueber_can_kommt_nach_dem_laden_an() {
    for (als_anteil, verloren) in [(true, false), (false, false), (true, true), (false, true)] {
        let (mut g, max) = mit_50_kg();
        g.laden_verloren = verloren;
        g.wechsle(2);
        if verloren {
            // ohne geladenes Muster gilt das bisherige weiter
            g.cm.glider_data.basic_glider_data.max_ballast = max;
        }
        if als_anteil {
            anteil(&mut g, "can");
        } else {
            g.can_wert(CanConfigId::WaterBallast as u16, max / 2.0);
        }
        assert_ne!(kg(&g), max / 2.0, "erst nach dem Laden");
        g.warte(12_000);
        assert_eq!(
            kg(&g),
            max / 2.0,
            "Anteil {als_anteil}, verloren {verloren}"
        );
    }
}

/// Stellt der Pilot nach der Meldung von außen selbst etwas ein, gilt seine Eingabe
#[test]
fn juengste_ballasteingabe_gilt() {
    let (mut g, _) = mit_50_kg();
    g.wechsle(2);
    anteil(&mut g, "can");
    g.setze(P::WaterBallast, 30.0, Echo::None);
    g.warte(3000);
    assert_eq!(kg(&g), 30.0);
    // und umgekehrt
    let (mut g, max) = mit_50_kg();
    g.wechsle(2);
    g.setze(P::WaterBallast, 30.0, Echo::None);
    anteil(&mut g, "can");
    g.warte(3000);
    assert_eq!(kg(&g), max / 2.0);
}

/// Ballast von vor dem Zurücksetzen gilt danach nicht mehr
#[test]
fn zuruecksetzen_verwirft_gemerkten_ballast() {
    for art in ["loeschen", "werk"] {
        let (mut g, _) = mit_50_kg();
        g.wechsle(2);
        anteil(&mut g, "can");
        neu_laden(&mut g, art);
        g.warte(3000);
        assert_eq!(kg(&g), 0.0, "{art}");
    }
}

/// Als Hauptgerät am Bus meldet die Anzeige während des Ladens keine Standardwerte
#[test]
fn hauptgeraet_meldet_keine_standardwerte() {
    let (mut g, _) = mit_50_kg();
    g.cc.read_can_frame(&mut g.cm, &Frame::IsMaster(true));
    let text = |g: &Geraet| {
        let f = g.cm.can_frame_sys_config(CanConfigId::WaterBallast);
        format!("{:?}", f.unwrap())
    };
    let (richtig, id) = (text(&g), CanConfigId::WaterBallast);
    g.laden_verloren = true; // längstes Laden
    g.wechsle(2);
    let falsch = text(&g);
    assert_ne!(richtig, falsch, "{}", id as u16);
    g.gesendet.clear();
    g.warte(8000);
    assert!(!g.gesendet.iter().any(|f| format!("{f:?}") == falsch));
}

/// Die Geräteseite zeigt die Schalter nach dem Neuladen, wie sie stehen
#[test]
fn schalterstellung_bleibt_sichtbar() {
    for art in ["wechsel1", "werk"] {
        let mut g = drei_profile(&leerer_chip());
        let Geraet { cm, cc, .. } = &mut g;
        let vorher = cm.control.hw_pins.in_gear;
        let neu = match vorher {
            PinState::Low => PinState::High,
            PinState::High => PinState::Low,
        };
        cc.gear_alarm_control.set_gear_pin_state(cm, neu);
        neu_laden(&mut g, art);
        g.warte(3000);
        assert!(g.cm.control.hw_pins.in_gear == neu, "{art}");
    }
}

/// Blitzer abgewählt: genau einmal der Aus-Zustand der bisherigen Funktion
#[test]
fn blitzer_abgewaehlt_geht_einmal_aus() {
    let mut g = drei_profile(&leerer_chip());
    for (funktion, aus) in [(1, PinState::High), (2, PinState::Low)] {
        u8_wert(&mut g, P::FlashControl, funktion);
        g.cc.flash_control.activate_test();
        assert!(g
            .cc
            .flash_control
            .tick_1s(&mut g.cm)
            .is_some_and(|s| s != aus));
        u8_wert(&mut g, P::FlashControl, 0);
        u8_wert(&mut g, P::FlashControl, 0);
        assert!(g.cc.flash_control.tick_1s(&mut g.cm) == Some(aus));
        assert!(g.cc.flash_control.tick_1s(&mut g.cm).is_none());
        // wieder angewählt: kein verspätetes Aus
        u8_wert(&mut g, P::FlashControl, funktion);
        u8_wert(&mut g, P::FlashControl, 0);
        u8_wert(&mut g, P::FlashControl, funktion);
        g.cc.flash_control.activate_test();
        assert!(g
            .cc
            .flash_control
            .tick_1s(&mut g.cm)
            .is_some_and(|s| s != aus));
    }
}

/// Bleibt beim Einschalten die Endmarke aus, gilt das Laden nach 10 s trotzdem als beendet
#[test]
fn einschalten_ohne_endmarke_wartet_nicht_ewig() {
    let mut g = roh(&leerer_chip());
    g.warte(5000);
    assert!(persist::is_loading(&g.cc));
    g.warte(6000);
    assert!(!persist::is_loading(&g.cc));
}

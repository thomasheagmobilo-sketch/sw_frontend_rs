use super::*;
use corelib::VarioModeControl;
use PersistenceId as P;

fn mit_ballast() -> i32 {
    (0..100)
        .find(|i| polar_store::from_raw_idx(*i).max_ballast >= 200.0)
        .unwrap() as i32
}
fn muster(g: &mut Geraet, i: i32) {
    persist::persist_set(&mut g.cc, &mut g.cm, Variant::I32(i), P::Glider, Echo::None);
}
fn sinken(g: &Geraet) -> f32 {
    let v = AirSpeed::from_speeds(150.0.km_h(), 150.0.km_h());
    g.cc.polar.sink_rate(v).to_m_s()
}

/// Der gemerkte Ballast geht am Bus-Hauptgerät nicht verloren
#[test]
fn hauptgeraet_verliert_gemerkten_ballast_nicht() {
    let mut falsch = vec![];
    for weg in ["nmea", "can"] {
        for vor in (0..1000).step_by(50) {
            let mut g = drei_profile(&leerer_chip());
            muster(&mut g, mit_ballast());
            g.warte(1500);
            g.setze(P::WaterBallast, 50.0, Echo::None);
            g.warte(1500);
            let soll = g.cm.glider_data.basic_glider_data.max_ballast / 2.0;
            g.cc.read_can_frame(&mut g.cm, &Frame::IsMaster(true));
            g.warte(4000 + vor);
            g.wechsle(2);
            anteil(&mut g, weg);
            g.warte(4000);
            let da = g.cm.glider_data.water_ballast.to_kg();
            if (da - soll).abs() > 0.5 {
                falsch.push((weg, vor, da, soll));
            }
        }
    }
    assert!(falsch.is_empty(), "{} von 40: {falsch:?}", falsch.len());
}

/// Wie `warte`, dazu alle 10 ms ein Vario-Frame (3 m/s); merkt sich den letzten SetGain
fn lauf_mit_vario(g: &mut Geraet, ms: u32, gain: &mut Option<u8>) {
    let mut d = [0u8; 8];
    d[..4].copy_from_slice(&3.0_f32.to_le_bytes());
    d[4..].copy_from_slice(&3.0_f32.to_le_bytes());
    // specific_id 3 = VARIO_AV_VARIO, object_id 2 = SENSOR
    let f = Frame::specific(CanFrame::from_slice(0, &d), 3, 2);
    for _ in 0..ms {
        if g.to_app.ready() {
            if let Some(i) = g.laden.pop() {
                let _ = g.to_app.enqueue(i);
            }
        }
        g.ms = g.ms.wrapping_add(1);
        g.uhr += 1;
        if g.uhr % 10 == 0 {
            g.cc.read_can_frame(&mut g.cm, &f);
        }
        g.cc.tick_1ms(g.ms, &mut g.cm);
        while let Some(e) = g.idle.dequeue() {
            if let IdleEvent::SetGain(v) = e {
                *gain = Some(v);
            }
            g.auftrag(e);
        }
        if let Some(n) = g.vorgemerkt.take() {
            g.lade(n);
        }
        while g.tx.dequeue().is_some() {}
    }
}

/// Der Verstärker folgt der angezeigten Lautstärke
#[test]
fn verstaerker_folgt_der_lautstaerke_nach_dem_laden() {
    let mut falsch = vec![];
    for (art, vor) in ["werk", "loeschen", "wechsel1"]
        .into_iter()
        .flat_map(|a| (0..100).step_by(10).map(move |v| (a, v)))
    {
        let mut g = drei_profile(&leerer_chip());
        let mut gain = None;
        let v = Variant::I8(20);
        persist::persist_set(&mut g.cc, &mut g.cm, v, P::Volume, Echo::None);
        lauf_mit_vario(&mut g, 2000 + vor, &mut gain);
        assert_eq!(gain, Some(20), "Vorbedingung");
        neu_laden(&mut g, art);
        lauf_mit_vario(&mut g, 5000, &mut gain);
        let anzeige = g.cm.config.volume as u8;
        if gain != Some(anzeige) {
            falsch.push((art, gain, anzeige));
        }
    }
    assert!(falsch.is_empty(), "(Art, Verstärker, Anzeige) {falsch:?}");
}

/// Ohne EEPROM kommt nur die Endmarke; die Polare gehört trotzdem zum angezeigten Muster
#[test]
fn polare_nach_wechsel_ohne_eeprom() {
    let mut g = Geraet::start(&leerer_chip());
    g.laden_verloren = true; // es wird nichts geladen
    muster(&mut g, mit_ballast());
    g.warte(3000);
    g.wechsle(1);
    g.warte(100);
    let _ = g.to_app.enqueue(PersistenceItem::loaded(1)); // erster Ladeauftrag
    g.warte(5000);
    let mut n = Geraet::start(&leerer_chip());
    n.warte(5000);
    assert_eq!(g.cm.config.glider_idx, n.cm.config.glider_idx);
    let (da, soll) = (sinken(&g), sinken(&n));
    assert!((da - soll).abs() < 0.001, "Sinken: da {da}, soll {soll}");
}

/// Der über NMEA befohlene Sollfahrtmodus bleibt beim Profilwechsel
#[test]
fn sollfahrtmodus_ueber_nmea_bleibt_beim_wechsel() {
    for vor in (0..1000).step_by(50) {
        let mut g = drei_profile(&leerer_chip());
        let v = Variant::U8(2); // VarioModeControl::Nmea
        persist::persist_set(&mut g.cc, &mut g.cm, v, P::VarioModeControl, Echo::None);
        g.warte(1500);
        let satz = "g,s1";
        let summe = satz.bytes().fold(0, |s, b| s ^ b);
        let z = format!("${satz}*{summe:02X}\r\n");
        g.cc.nmea_recv_slice(&mut g.cm, z.as_bytes());
        g.warte(1500 + vor);
        assert!(
            g.cm.control.vario_mode == VarioMode::SpeedToFly,
            "Vorbedingung"
        );
        g.wechsle(2);
        g.warte(4000);
        assert!(
            g.cm.control.vario_mode == VarioMode::SpeedToFly,
            "{vor}: nach dem Wechsel wieder Vario"
        );
    }
}

/// Während des Ladens geht keine fremde Kreisflugpolare an den Sensor
#[test]
fn keine_fremde_kreispolare_waehrend_des_ladens() {
    let mut falsch = vec![];
    for vor in (0..1000).step_by(50) {
        let mut g = drei_profile(&leerer_chip());
        muster(&mut g, mit_ballast());
        g.warte(3000 + vor);
        g.gesendet.clear();
        persist::restore_stanard_proflile(&mut g.cm, &mut g.cc);
        g.warte(12_000);
        let polaren: Vec<Vec<u8>> = g
            .gesendet
            .iter()
            .filter_map(|f| match f {
                Frame::Generic(f) if f.can_frame.data().starts_with(&[0x10, 0]) => {
                    Some(f.can_frame.data().to_vec())
                }
                _ => None,
            })
            .collect();
        let letzte = polaren.last().expect("Polare wird gesendet").clone();
        if polaren.iter().any(|p| *p != letzte) {
            falsch.push((vor, polaren));
        }
    }
    assert!(
        falsch.is_empty(),
        "{} von 20: {:?}",
        falsch.len(),
        falsch.first()
    );
}

/// Beim Ablassen meldet der Sekundentakt jede Sekunde den Ballast. Während des Ladens ist das der
/// Standardwert; er darf den gespeicherten und einen von außen gemeldeten Wert nicht ersetzen.
#[test]
fn ablassen_waehrend_des_ladens_verfaelscht_den_ballast_nicht() {
    let mut falsch = vec![];
    for weg in ["", "nmea", "can"] {
        for vor in (0..1000).step_by(5) {
            let mut g = drei_profile(&leerer_chip());
            muster(&mut g, mit_ballast());
            g.warte(1500);
            g.setze(P::WaterBallast, 50.0, Echo::None);
            let v = Variant::U8(1);
            persist::persist_set(&mut g.cc, &mut g.cm, v, P::DrainPinConfig, Echo::None);
            g.cc.drain_control.set_state(&mut g.cm, PinState::Low);
            assert!(g.cc.drain_control.is_flowing(), "Vorbedingung");
            g.warte(1500 + vor);
            let mut soll = g.cm.glider_data.water_ballast.to_kg();
            g.wechsle(g.cm.config.user_profile);
            if !weg.is_empty() {
                soll = g.cm.glider_data.basic_glider_data.max_ballast / 2.0;
                anteil(&mut g, weg);
                soll = soll.max(112.5);
            }
            g.warte(2000);
            let da = g.cm.glider_data.water_ballast.to_kg();
            // 30 l/min, also in 2 s höchstens 1,5 kg weniger
            if !(soll - 1.6..=soll + 0.1).contains(&da) {
                falsch.push((weg, vor, da, soll));
            }
        }
    }
    assert!(falsch.is_empty(), "{} von 600: {falsch:?}", falsch.len());
}

/// Getasteter Sollfahrtmodus bleibt, auch wenn ein Profil übersprungen wird
#[test]
fn getastete_sollfahrt_uebersteht_zwei_wechsel() {
    let mut falsch = vec![];
    for i in 0..2500 {
        let (abstand, phase) = (30 + i % 25, i / 25 * 10);
        let mut g = drei_profile(&leerer_chip());
        for (id, w) in [(P::SpeedToFlyPinConfig, 3), (P::VarioModeControl, 1)] {
            persist::persist_set(&mut g.cc, &mut g.cm, Variant::U8(w), id, Echo::None);
        }
        g.warte(1500);
        g.cc.speed_to_fly_control
            .set_state(&mut g.cm, PinState::Low);
        g.cc.speed_to_fly_control
            .set_state(&mut g.cm, PinState::High);
        g.warte(1500);
        assert!(
            g.cm.control.vario_mode == VarioMode::SpeedToFly,
            "Vorbedingung"
        );
        g.warte(phase);
        g.wechsle(1);
        g.warte(abstand);
        g.wechsle(2);
        g.warte(4000);
        if g.cm.control.vario_mode != VarioMode::SpeedToFly {
            falsch.push((phase, abstand));
        }
    }
    assert!(falsch.is_empty(), "{} von 2500: {falsch:?}", falsch.len());
}

/// Stummgeschaltet bleibt stumm, auch wenn ein Profil übersprungen wird
#[test]
fn stumme_fahrwerkswarnung_uebersteht_zwei_wechsel() {
    let mut falsch = vec![];
    for i in 0..2500 {
        let (abstand, phase) = (30 + i % 25, i / 25 * 10);
        let mut g = drei_profile(&leerer_chip());
        for (id, w) in [(P::GearPinConfig, 1), (P::GearAlarmMode, 0)] {
            persist::persist_set(&mut g.cc, &mut g.cm, Variant::U8(w), id, Echo::None);
        }
        g.warte(1500);
        let Geraet { cm, cc, .. } = &mut g;
        assert!(
            cc.gear_alarm_control.set_gear_pin_state(cm, PinState::Low),
            "Vorbedingung"
        );
        cc.gear_alarm_control.silent_mode(cm);
        g.warte(phase);
        g.wechsle(1);
        g.warte(abstand);
        g.wechsle(2);
        g.warte(4000);
        if g.cc.gear_alarm_control.is_audible() {
            falsch.push((phase, abstand));
        }
    }
    assert!(falsch.is_empty(), "{} von 2500: {falsch:?}", falsch.len());
}

/// Ein Sollfahrtbefehl während des Ladens gilt danach
#[test]
fn sollfahrtbefehl_waehrend_des_ladens() {
    let mut falsch = vec![];
    for abstand in (0..600).step_by(5) {
        let mut g = drei_profile(&leerer_chip());
        let v = Variant::U8(2); // VarioModeControl::Nmea
        persist::persist_set(&mut g.cc, &mut g.cm, v, P::VarioModeControl, Echo::None);
        g.warte(1500);
        g.wechsle(2);
        g.warte(abstand);
        let satz = "g,s1";
        let summe = satz.bytes().fold(0, |s, b| s ^ b);
        let z = format!("${satz}*{summe:02X}\r\n");
        g.cc.nmea_recv_slice(&mut g.cm, z.as_bytes());
        g.warte(4000);
        if g.cm.control.vario_mode != VarioMode::SpeedToFly {
            falsch.push(abstand);
        }
    }
    assert!(falsch.is_empty(), "{} von 120: {falsch:?}", falsch.len());
}

/// Befehle zweier Quellen während des Ladens: Es gilt der letzte der eingestellten Quelle
#[test]
fn sollfahrtbefehl_der_eingestellten_quelle_gilt() {
    use VarioModeControl::{Can, Nmea};
    let mut falsch = vec![];
    for (eigen, fremd) in [(Can as u8, "nmea"), (Nmea as u8, "can")] {
        for i in 0..1000 {
            let (phase, vor) = (i / 20 * 20, i % 20 * 20);
            let mut g = drei_profile(&leerer_chip());
            let v = Variant::U8(eigen);
            persist::persist_set(&mut g.cc, &mut g.cm, v, P::VarioModeControl, Echo::None);
            g.warte(1500 + phase);
            g.wechsle(2);
            g.warte(vor);
            let (eigen, fremd) = if fremd == "nmea" {
                (Can, Nmea)
            } else {
                (Nmea, Can)
            };
            for (modus, quelle) in [
                (VarioMode::Vario, fremd),
                (VarioMode::Vario, eigen),
                (VarioMode::SpeedToFly, eigen),
            ] {
                persist::set_vario_mode(&mut g.cm, &mut g.cc, modus, quelle);
            }
            g.warte(4000);
            if g.cm.control.vario_mode != VarioMode::SpeedToFly {
                falsch.push((eigen as u8, phase, vor));
            }
        }
    }
    assert!(falsch.is_empty(), "{} von 2000: {falsch:?}", falsch.len());
}

/// Nach dem Werksreset gilt weder ein getasteter noch ein vorher gemerkter Modus
#[test]
fn werksreset_vergisst_den_sollfahrtmodus() {
    let mut g = drei_profile(&leerer_chip());
    let pin = |g: &mut Geraet| {
        for (id, w) in [(P::SpeedToFlyPinConfig, 3), (P::VarioModeControl, 1)] {
            persist::persist_set(&mut g.cc, &mut g.cm, Variant::U8(w), id, Echo::None);
        }
    };
    pin(&mut g);
    g.warte(1500);
    g.cc.speed_to_fly_control
        .set_state(&mut g.cm, PinState::Low);
    g.warte(1500);
    persist::factory_reset(&mut g.cm, &mut g.cc);
    g.warte(4000);
    pin(&mut g);
    g.warte(1500);
    assert!(g.cm.control.vario_mode == VarioMode::Vario);
}

/// Auch ein Werksreset während des Ladens vergisst den Sollfahrtmodus
#[test]
fn werksreset_waehrend_des_ladens_vergisst_den_sollfahrtmodus() {
    let mut falsch = vec![];
    for (pin, abstand) in (1..=3).flat_map(|p| (0..250).map(move |a| (p, a))) {
        let mut g = drei_profile(&leerer_chip());
        for (id, w) in [(P::SpeedToFlyPinConfig, pin), (P::VarioModeControl, 1)] {
            persist::persist_set(&mut g.cc, &mut g.cm, Variant::U8(w), id, Echo::None);
        }
        g.warte(1500);
        let lage = if pin == 2 {
            PinState::High
        } else {
            PinState::Low
        };
        g.cc.speed_to_fly_control.set_state(&mut g.cm, lage);
        g.warte(1500);
        assert!(
            g.cm.control.vario_mode == VarioMode::SpeedToFly,
            "Vorbedingung {pin}"
        );
        g.wechsle(0);
        g.warte(abstand);
        persist::factory_reset(&mut g.cm, &mut g.cc);
        g.warte(4000);
        let v = Variant::U8(1);
        persist::persist_set(&mut g.cc, &mut g.cm, v, P::VarioModeControl, Echo::None);
        g.warte(2500);
        if g.cm.control.vario_mode != VarioMode::Vario {
            falsch.push((pin, abstand));
        }
    }
    assert!(falsch.is_empty(), "{} von 750: {falsch:?}", falsch.len());
}

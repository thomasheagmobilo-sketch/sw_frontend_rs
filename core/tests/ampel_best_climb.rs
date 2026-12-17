//! Ruhige Ampel: Die Stufe (grün/gelb/rot) wechselt erst, wenn die gezeigte Stufe drei Sekunden
//! lang nicht mehr gilt.
//!
//! Anlass: In vier aufgezeichneten Flügen (72 min Kreisflug, 1 Hz) wechselte die Ampel mit der
//! Polare des geflogenen Musters 191-mal (17 m) bzw. 452-mal (15 m). Ursache ist nicht der
//! Schaltabstand der Schwellen, sondern die Querneigung: der Verlust durch Querneigung ändert
//! sich von Sekunde zu Sekunde im Median um 0,12 m/s, die Stufen liegen 0,15 m/s auseinander.
//!
//! Die Zeiten hier sind von Hand gesetzt und benutzen die Konstanten der Bibliothek nicht.

use corelib::best_climb::*;

const P: CirclePolar = CirclePolar {
    v_ms: 22.5,
    s_min: 0.62,
    a: 0.0021,
    v_stall: 19.0,
};
const G0: f32 = 9.80665;
const GRAD: f32 = core::f32::consts::PI / 180.0;
const TAS: f32 = 27.0;
/// Verweildauer, die diese Tests verlangen
const WARTEN_S: f32 = 3.0;

/// Kreisflug mit festem Kern; je Schritt die beruhigte Empfehlung und die unberuhigte
struct Kreisflug {
    heading: f32,
    prev: Advice,
    tick: u32,
    r_bekannt: bool,
}

impl Kreisflug {
    fn neu() -> Self {
        Kreisflug {
            heading: 0.3,
            prev: Advice::default(),
            tick: 100,
            r_bekannt: true,
        }
    }

    fn schritt(&mut self, roll: f32, tas: f32, ticks: u32) -> (Advice, Advice) {
        self.heading += G0 * roll.tan() / tas * ticks as f32 * 0.1;
        self.tick += ticks;
        // Kern querab rechts in der Mitte eines Kreises mit 40° Querneigung bei 27 m/s
        let (s, c) = self.heading.sin_cos();
        let quer = TAS * TAS / (G0 * (40.0 * GRAD).tan());
        let msg = ThermalMsg {
            w0: 3.0,
            r: 120.0,
            confidence: 0.8,
            valid: true,
            circling: true,
            r_known: self.r_bekannt,
            polar_from_display: true,
            counter: 1,
            core_east: quer * c,
            core_north: -quer * s,
        };
        let mut rx = ThermalRx::default();
        rx.receive(msg, self.tick);
        let roh = advise(
            &rx,
            self.tick,
            Some(&P),
            &FlightState {
                roll,
                heading: self.heading,
                tas,
            },
        );
        let mut adv = roh;
        settle(&self.prev, &mut adv);
        self.prev = adv;
        (adv, roh)
    }
}

/// Sucht eine Querneigung, bei der die unberuhigte Rechnung die Stufe `stufe` liefert, mit
/// Abstand zu den Nachbarstufen (die Mitte des Bereichs)
fn roll_fuer(stufe: Level) -> f32 {
    let treffer: Vec<f32> = (30..=130)
        .map(|k| k as f32 * 0.5 * GRAD)
        .filter(|&roll| {
            let (_, roh) = Kreisflug::neu().schritt(roll, TAS, 10);
            roh.status == Status::Ok && !roh.stall_warning && roh.level == stufe
        })
        .collect();
    assert!(treffer.len() >= 3, "{stufe:?}: {treffer:?}");
    // erster zusammenhängender Bereich, davon die Mitte
    let ende = treffer
        .windows(2)
        .position(|w| w[1] - w[0] > 0.6 * GRAD)
        .unwrap_or(treffer.len() - 1);
    treffer[ende / 2]
}

fn wechsel(stufen: &[Level]) -> usize {
    stufen.windows(2).filter(|w| w[0] != w[1]).count()
}

/// Die Querneigung pendelt jede Sekunde zwischen „grün“ und „rot“: unberuhigt wechselt die
/// Stufe jede Sekunde, gezeigt bleibt sie stehen.
#[test]
fn ampel_flackert_nicht_mit_der_querneigung() {
    let (gruen, rot) = (roll_fuer(Level::Green), roll_fuer(Level::Red));
    let mut flug = Kreisflug::neu();
    let (mut gezeigt, mut roh_stufen) = (vec![], vec![]);
    for k in 0..300 {
        let (adv, roh) = flug.schritt(if k % 2 == 0 { gruen } else { rot }, TAS, 10);
        assert_eq!(adv.status, Status::Ok);
        gezeigt.push(adv.level);
        roh_stufen.push(roh.level);
    }
    assert_eq!(wechsel(&roh_stufen), 299, "Eingabe wechselt nicht");
    assert_eq!(wechsel(&gezeigt), 0, "Ampel flackert");
    assert_eq!(gezeigt[0], Level::Green);
}

/// Zeit in Sekunden vom ersten Schritt mit der neuen Querneigung bis die Ampel `ziel` zeigt
fn zeit_bis(flug: &mut Kreisflug, roll: f32, ziel: Level, ticks: u32) -> f32 {
    for k in 0..200 {
        let (adv, roh) = flug.schritt(roll, TAS, ticks);
        assert_eq!(roh.level, ziel);
        if adv.level == ziel {
            return (k * ticks) as f32 * 0.1;
        }
    }
    panic!("{ziel:?} wird nie gezeigt");
}

/// Ein bleibender Wechsel wird nach drei Sekunden gezeigt, nicht früher und nicht später –
/// in beide Richtungen und über alle Stufen.
#[test]
fn bleibender_wechsel_kommt_nach_drei_sekunden() {
    let stufen = [Level::Green, Level::Yellow, Level::Red];
    for von in stufen {
        for nach in stufen {
            if von == nach {
                continue;
            }
            let mut flug = Kreisflug::neu();
            for _ in 0..50 {
                let (adv, _) = flug.schritt(roll_fuer(von), TAS, 1);
                assert_eq!(adv.level, von);
            }
            let zeit = zeit_bis(&mut flug, roll_fuer(nach), nach, 1);
            assert!(
                (zeit - WARTEN_S).abs() < 0.11,
                "{von:?} -> {nach:?} nach {zeit} s"
            );
        }
    }
}

/// Die Verweildauer ist Zeit, nicht eine Zahl von Aufrufen: bei 1 Hz, 5 Hz und 10 Hz gleich.
#[test]
fn verweildauer_zaehlt_zeit_nicht_aufrufe() {
    let (gruen, rot) = (roll_fuer(Level::Green), roll_fuer(Level::Red));
    for ticks in [1, 2, 5, 10] {
        let mut flug = Kreisflug::neu();
        for _ in 0..20 {
            flug.schritt(gruen, TAS, ticks);
        }
        let zeit = zeit_bis(&mut flug, rot, Level::Red, ticks);
        assert!((zeit - WARTEN_S).abs() < 0.11, "{ticks} Takte: {zeit} s");
    }
}

/// Ein Ausschlag von 2,5 s wird nicht gezeigt; kurze Ausschläge zählen auch nicht zusammen.
#[test]
fn kurzer_ausschlag_wird_nicht_gezeigt() {
    let (gruen, rot) = (roll_fuer(Level::Green), roll_fuer(Level::Red));
    let mut flug = Kreisflug::neu();
    for _ in 0..50 {
        let (adv, _) = flug.schritt(gruen, TAS, 1);
        assert_eq!(adv.level, Level::Green);
    }
    for runde in 0..20 {
        for k in 0..50 {
            // 2,5 s rot, 2,5 s grün
            let (adv, roh) = flug.schritt(if k < 25 { rot } else { gruen }, TAS, 1);
            assert_eq!(roh.level == Level::Red, k < 25);
            assert_eq!(adv.level, Level::Green, "Runde {runde}, Schritt {k}");
        }
    }
}

/// Die Verzögerung ist begrenzt: Verlässt der Verlust die gezeigte Stufe über eine
/// Zwischenstufe, zählt die Zeit seit dem Verlassen, nicht seit der letzten Zwischenstufe.
#[test]
fn verzoegerung_ist_begrenzt_auch_ueber_eine_zwischenstufe() {
    let mut flug = Kreisflug::neu();
    for _ in 0..50 {
        flug.schritt(roll_fuer(Level::Green), TAS, 1);
    }
    // 2 s gelb, dann rot: nach 3 s ab dem Verlassen von Grün steht Rot
    for _ in 0..20 {
        let (adv, _) = flug.schritt(roll_fuer(Level::Yellow), TAS, 1);
        assert_eq!(adv.level, Level::Green);
    }
    let zeit = zeit_bis(&mut flug, roll_fuer(Level::Red), Level::Red, 1);
    assert!((zeit - 1.1).abs() < 0.11, "{zeit} s");
}

/// Fester Zufallsgenerator (xorshift), Wert in −1..1
fn rausch(z: &mut u32) -> f32 {
    *z ^= *z << 13;
    *z ^= *z >> 17;
    *z ^= *z << 5;
    (*z >> 8) as f32 / 8_388_608.0 - 1.0
}

/// Zufällig unruhige Querneigung um die Grenze zwischen zwei Stufen: deutlich weniger Wechsel
/// als unberuhigt, und keine Stufe steht kürzer als die Verweildauer.
#[test]
fn zufaellige_querneigung_weniger_wechsel_keine_kurzen_anzeigen() {
    let mitte = (roll_fuer(Level::Green) + roll_fuer(Level::Red)) / 2.0;
    let mut z = 0x2545_f491u32;
    let mut flug = Kreisflug::neu();
    let (mut gezeigt, mut roh_stufen) = (vec![], vec![]);
    for _ in 0..1800 {
        let roll = mitte + 8.0 * GRAD * rausch(&mut z);
        let (adv, roh) = flug.schritt(roll, TAS, 10);
        assert_eq!(adv.status, Status::Ok);
        gezeigt.push(adv.level);
        roh_stufen.push(roh.level);
    }
    let (w_roh, w_gezeigt) = (wechsel(&roh_stufen), wechsel(&gezeigt));
    assert!(w_roh > 600, "Eingabe zu ruhig: {w_roh}");
    assert!(w_gezeigt * 4 < w_roh, "gezeigt {w_gezeigt}, roh {w_roh}");
    // jede gezeigte Stufe steht mindestens 3 s (außer der ersten und der letzten im Lauf)
    let mut dauer = 1;
    let mut erste = true;
    for w in gezeigt.windows(2) {
        if w[0] == w[1] {
            dauer += 1;
        } else {
            assert!(erste || dauer >= 3, "Stufe stand nur {dauer} s");
            (dauer, erste) = (1, false);
        }
    }
}

/// Nur die Ampelstufe wartet. Überziehwarnung, Verlust, Soll-Querneigung und der Wechsel nach
/// „unbekannt“ kommen im selben Schritt wie in der unberuhigten Rechnung.
#[test]
fn warnung_zahlen_und_unbekannt_warten_nicht() {
    let (gruen, rot) = (roll_fuer(Level::Green), roll_fuer(Level::Red));
    let mut flug = Kreisflug::neu();
    let (mut warnungen, mut gehalten) = (0, 0);
    for k in 0..400 {
        // jede Sekunde anders: Querneigung grün/rot, alle 7 Schritte zu langsam
        let roll = if (k / 10) % 2 == 0 { gruen } else { rot };
        let tas = if k % 7 == 3 { 20.0 } else { TAS };
        flug.r_bekannt = (k / 40) % 3 != 2;
        let (adv, roh) = flug.schritt(roll, tas, 1);
        assert_eq!(adv.stall_warning, roh.stall_warning, "Schritt {k}");
        assert_eq!(
            (
                adv.loss,
                adv.loss_bank,
                adv.bank_opt,
                adv.band_lo,
                adv.band_hi
            ),
            (
                roh.loss,
                roh.loss_bank,
                roh.bank_opt,
                roh.band_lo,
                roh.band_hi
            )
        );
        assert_eq!(adv.level == Level::Unknown, roh.level == Level::Unknown);
        assert_eq!(adv.level == Level::Unknown, !flug.r_bekannt);
        warnungen += roh.stall_warning as u32;
        gehalten += (adv.level != roh.level) as u32;
    }
    // der Test ist nur etwas wert, wenn gewarnt wurde und die Ampel wirklich gewartet hat
    assert!(warnungen > 20 && gehalten > 20, "{warnungen} {gehalten}");
}

/// Kommt die Schätzung zurück, steht sofort die Stufe des Augenblicks – keine alte Stufe von
/// vor der Lücke.
#[test]
fn nach_unbekannt_sofort_die_stufe_des_augenblicks() {
    let (gruen, rot) = (roll_fuer(Level::Green), roll_fuer(Level::Red));
    let mut flug = Kreisflug::neu();
    for _ in 0..50 {
        flug.schritt(gruen, TAS, 1);
    }
    flug.r_bekannt = false;
    let (adv, _) = flug.schritt(rot, TAS, 1);
    assert_eq!(adv.level, Level::Unknown);
    flug.r_bekannt = true;
    let (adv, _) = flug.schritt(rot, TAS, 1);
    assert_eq!(adv.level, Level::Red);
}

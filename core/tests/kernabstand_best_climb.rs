//! Ruhiger Kernabstand: Der eigene Kreisradius geht über etwa einen Viertelkreis gemittelt in
//! den gezeigten Abstand ein.
//!
//! Anlass: In aufgezeichneten Flügen sprang der gezeigte Kernabstand 147-mal von einer Sekunde
//! zur nächsten um mehr als 50 m, die Kernlage des Sensors im selben Zeitraum 7-mal. Ursache war
//! der eigene Kreisradius v²/(g·tan φ), der mit jeder Böe in der Querneigung neu gerechnet wurde.
//!
//! Die Zahlen hier sind von Hand gerechnet und benutzen die Konstanten der Bibliothek nicht.

use corelib::best_climb::*;

const P: CirclePolar = CirclePolar {
    v_ms: 22.5,
    s_min: 0.62,
    a: 0.0021,
    v_stall: 19.0,
};
const G0: f32 = 9.80665;
const GRAD: f32 = core::f32::consts::PI / 180.0;
const VIERTELKREIS: f32 = core::f32::consts::FRAC_PI_2;

/// Kreisflug mit dem Kern fest in der Mitte eines Kreises vom Radius `r_kreis`; je Schritt
/// liefert `roll_tas` Querneigung und Fahrt. Gibt je Schritt die beruhigte Empfehlung und die
/// unberuhigte (nur `advise`) zurück.
struct Kreisflug {
    heading: f32,
    prev: Advice,
    tick: u32,
    r_kreis: f32,
    rechts: bool,
    r_bekannt: bool,
}

impl Kreisflug {
    fn neu(r_kreis: f32, rechts: bool) -> Self {
        Kreisflug {
            heading: 0.3,
            prev: Advice::default(),
            tick: 100,
            r_kreis,
            rechts,
            r_bekannt: true,
        }
    }

    /// Ein Schritt von `dt` Sekunden; die Drehung folgt aus Querneigung und Fahrt
    fn schritt(&mut self, roll_betrag: f32, tas: f32, dt: f32) -> (Advice, Advice) {
        let sinn = if self.rechts { 1.0 } else { -1.0 };
        self.heading += sinn * G0 * roll_betrag.tan() / tas * dt;
        self.tick += (dt * 10.0) as u32;
        // Kern querab auf der Innenseite im Abstand r_kreis, erdfest ausgedrückt
        let (s, c) = self.heading.sin_cos();
        let quer = sinn * self.r_kreis;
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
                roll: sinn * roll_betrag,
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

/// Fester Zufallsgenerator (xorshift), Wert in −1..1
fn rausch(z: &mut u32) -> f32 {
    *z ^= *z << 13;
    *z ^= *z >> 17;
    *z ^= *z << 5;
    (*z >> 8) as f32 / 8_388_608.0 - 1.0
}

fn radius(roll: f32, tas: f32) -> f32 {
    tas * tas / (G0 * roll.tan())
}

/// Böige Querneigung: Der gezeigte Abstand darf nicht mit jedem Ausschlag springen.
/// 38° ± 8° bei 27 m/s: der Radius pendelt zwischen 72 m und 129 m, die ungeglättete Rechnung
/// springt damit in jeder Sekunde um 57 m.
#[test]
fn kernabstand_springt_nicht_mit_der_querneigung() {
    for rechts in [true, false] {
        // Kern in der Mitte des engen Kreises: ungeglättet abwechselnd 0 m und 57 m Abstand
        let r0 = radius(46.0 * GRAD, 27.0);
        let mut flug = Kreisflug::neu(r0, rechts);
        let (mut spruenge, mut spruenge_roh, mut groesster) = (0, 0, 0.0f32);
        let (mut vor, mut vor_roh) = (f32::NAN, f32::NAN);
        for k in 0..600 {
            let roll = if k % 2 == 0 { 30.0 } else { 46.0 } * GRAD;
            let (adv, roh) = flug.schritt(roll, 27.0, 1.0);
            assert_eq!(adv.status, Status::Ok);
            // der erste Viertelkreis gehört dem Einschwingen
            if k > 10 {
                spruenge += ((adv.shift_m - vor).abs() > 50.0) as u32;
                spruenge_roh += ((roh.shift_m - vor_roh).abs() > 50.0) as u32;
                groesster = groesster.max((adv.shift_m - vor).abs());
            }
            (vor, vor_roh) = (adv.shift_m, roh.shift_m);
        }
        // Der Test ist nur etwas wert, wenn die Eingabe ungeglättet wirklich springt
        assert!(spruenge_roh > 500, "Eingabe springt nur {spruenge_roh}-mal");
        assert_eq!(spruenge, 0, "rechts={rechts}: {spruenge} Sprünge über 50 m");
        assert!(groesster < 15.0, "größter Schritt {groesster} m");
    }
}

/// Zufällige Böen wie im Flug (Querneigung 25°..50°, Fahrt 25..31 m/s), 1 Hz und 10 Hz
#[test]
fn kernabstand_ruhig_bei_zufaelligen_boeen() {
    for (dt, schritte) in [(1.0f32, 1800), (0.1, 18_000)] {
        let mut z = 0x2545_f491u32;
        let mut flug = Kreisflug::neu(radius(38.0 * GRAD, 28.0), true);
        let (mut spruenge, mut spruenge_roh) = (0, 0);
        let mut verlauf: Vec<(f32, f32)> = Vec::new();
        let (mut roll, mut tas) = (38.0 * GRAD, 28.0);
        let n = (1.0 / dt + 0.5) as usize;
        for k in 0..schritte {
            // einmal je Sekunde eine neue Böe
            if k % n == 0 {
                roll = (37.5 + 12.5 * rausch(&mut z)) * GRAD;
                tas = 28.0 + 3.0 * rausch(&mut z);
            }
            let (adv, roh) = flug.schritt(roll, tas, dt);
            assert_eq!(adv.status, Status::Ok);
            verlauf.push((adv.shift_m, roh.shift_m));
        }
        // Vergleich immer über eine Sekunde
        for k in (20 * n..verlauf.len()).step_by(n) {
            spruenge += ((verlauf[k].0 - verlauf[k - n].0).abs() > 50.0) as u32;
            spruenge_roh += ((verlauf[k].1 - verlauf[k - n].1).abs() > 50.0) as u32;
        }
        assert!(
            spruenge_roh > 100,
            "dt={dt}: Eingabe springt nur {spruenge_roh}-mal"
        );
        assert_eq!(spruenge, 0, "dt={dt}: {spruenge} Sprünge über 50 m");
    }
}

/// Die Glättung verschiebt nichts: Bei gleichmäßigem Kreis ist der gezeigte Abstand der
/// gerechnete, und ein Kern, der 60 m neben der Kreismitte liegt, wird mit 60 m gezeigt.
#[test]
fn gleichmaessiger_kreis_bleibt_unveraendert() {
    for rechts in [true, false] {
        let r = radius(40.0 * GRAD, 26.0);
        let mut flug = Kreisflug::neu(r + 60.0, rechts);
        for _ in 0..200 {
            let (adv, roh) = flug.schritt(40.0 * GRAD, 26.0, 0.1);
            assert_eq!(adv.shift_m, roh.shift_m);
            assert_eq!(adv.shift_bearing, roh.shift_bearing);
            assert!((adv.shift_m - 60.0).abs() < 0.5, "{}", adv.shift_m);
            // der Kern liegt weiter innen: Pfeil zur Kurveninnenseite
            let innen = if rechts { 90.0 } else { -90.0 };
            assert!((adv.shift_bearing / GRAD - innen).abs() < 1.0);
        }
    }
}

/// Trifft der gemittelte Radius die Wirklichkeit besser? Flugbahn mit böiger Querneigung
/// wirklich geflogen (Ort aus Kurs und Fahrt aufsummiert), Kern erdfest. Maßstab ist der Abstand
/// des Kerns vom Schwerpunkt der Bahn über den letzten Vollkreis – das, was der Pilot als
/// „Mitte meines Kreises" erlebt. Der gezeigte Abstand muss diesem Maßstab näher kommen als die
/// ungeglättete Rechnung und darf seltener in die falsche Halbebene zeigen.
#[test]
fn gemittelter_radius_trifft_die_geflogene_kreismitte_besser() {
    let dt = 0.1f32;
    let mut z = 0x0bad_5eedu32;
    let (mut x, mut y, mut kurs) = (0.0f32, 0.0f32, 0.0f32);
    // Kern 40 m neben der Mitte des mittleren Kreises (Radius bei 38° und 27 m/s: 95 m)
    let (kern_x, kern_y) = (95.0 + 40.0, 10.0);
    let mut bahn: Vec<(f32, f32, f32)> = Vec::new();
    let mut prev = Advice::default();
    let (mut roll, mut fehler_neu, mut fehler_roh) = (38.0 * GRAD, 0.0f64, 0.0f64);
    let (mut n, mut halb_neu, mut halb_roh) = (0u32, 0u32, 0u32);
    for k in 0..12_000u32 {
        if k % 10 == 0 {
            roll = (38.0 + 10.0 * rausch(&mut z)) * GRAD;
        }
        let tas = 27.0;
        kurs += G0 * roll.tan() / tas * dt;
        x += tas * kurs.sin() * dt;
        y += tas * kurs.cos() * dt;
        bahn.push((x, y, kurs));
        let mut rx = ThermalRx::default();
        rx.receive(
            ThermalMsg {
                w0: 3.0,
                r: 120.0,
                confidence: 0.8,
                valid: true,
                circling: true,
                r_known: true,
                polar_from_display: true,
                counter: 1,
                core_east: kern_x - x,
                core_north: kern_y - y,
            },
            100 + k,
        );
        let fs = FlightState {
            roll,
            heading: kurs,
            tas,
        };
        let roh = advise(&rx, 100 + k, Some(&P), &fs);
        let mut adv = roh;
        settle(&prev, &mut adv);
        prev = adv;
        assert_eq!(adv.status, Status::Ok);
        // Schwerpunkt der Bahn über den letzten Vollkreis
        let Some(anfang) = bahn.iter().rposition(|p| kurs - p.2 >= 4.0 * VIERTELKREIS) else {
            continue;
        };
        let stueck = &bahn[anfang..];
        let mx = stueck.iter().map(|p| p.0).sum::<f32>() / stueck.len() as f32;
        let my = stueck.iter().map(|p| p.1).sum::<f32>() / stueck.len() as f32;
        let (soll_x, soll_y) = (kern_x - mx, kern_y - my);
        // gezeigte Verlagerung erdfest: rechts/voraus um den Kurs gedreht
        let erdfest = |a: &Advice| {
            let (s, c) = kurs.sin_cos();
            (
                a.shift_right * c + a.shift_ahead * s,
                -a.shift_right * s + a.shift_ahead * c,
            )
        };
        let (nx, ny) = erdfest(&adv);
        let (rx_, ry_) = erdfest(&roh);
        fehler_neu += ((nx - soll_x).powi(2) + (ny - soll_y).powi(2)) as f64;
        fehler_roh += ((rx_ - soll_x).powi(2) + (ry_ - soll_y).powi(2)) as f64;
        halb_neu += (nx * soll_x + ny * soll_y > 0.0) as u32;
        halb_roh += (rx_ * soll_x + ry_ * soll_y > 0.0) as u32;
        n += 1;
    }
    let (neu, roh) = (
        (fehler_neu / n as f64).sqrt(),
        (fehler_roh / n as f64).sqrt(),
    );
    println!(
        "Abweichung von der geflogenen Kreismitte (quadr. Mittel): gemittelt {neu:.1} m, \
         ungeglättet {roh:.1} m; gleiche Halbebene {halb_neu} gegen {halb_roh} von {n}"
    );
    assert!(n > 10_000);
    assert!(
        neu < 0.6 * roh,
        "gemittelt {neu:.1} m, ungeglättet {roh:.1} m"
    );
    assert!(
        halb_neu >= halb_roh,
        "Halbebene {halb_neu} gegen {halb_roh}"
    );
    assert!(halb_neu as f32 > 0.97 * n as f32, "{halb_neu} von {n}");
}

/// Zeitverhalten: Nach einem Sprung der Querneigung ist nach einem Viertelkreis Drehung rund
/// 63 % des Wegs zurückgelegt (1 − 1/e), nach einem Vollkreis über 98 % – gleich bei 1 Hz und
/// bei 10 Hz, weil die Drehung zählt und nicht die Zahl der Aufrufe.
#[test]
fn radius_folgt_ueber_einen_viertelkreis() {
    let (r_alt, r_neu) = (radius(30.0 * GRAD, 27.0), radius(45.0 * GRAD, 27.0));
    let mut anteile = Vec::new();
    for dt in [1.0f32, 0.1] {
        let mut flug = Kreisflug::neu(r_alt, true);
        for _ in 0..(30.0 / dt) as usize {
            flug.schritt(30.0 * GRAD, 27.0, dt);
        }
        let start = flug.heading;
        let (mut viertel, mut voll) = (f32::NAN, f32::NAN);
        for _ in 0..(40.0 / dt) as usize {
            let (adv, roh) = flug.schritt(45.0 * GRAD, 27.0, dt);
            // der Messwert selbst bleibt unverzögert
            assert!((adv.radius - r_neu).abs() < 0.01 && adv.radius == roh.radius);
            // der Kern bleibt in der Mitte des alten Kreises: der gezeigte Abstand wächst von
            // 0 auf r_alt − r_neu, so wie der gemittelte Radius von r_alt auf r_neu fällt
            let anteil = adv.shift_m / (r_alt - r_neu);
            let fehler = adv.radius_shift - (r_alt - adv.shift_m);
            assert!(fehler.abs() < 0.5, "{fehler} m bei {adv:?}");
            let gedreht = flug.heading - start;
            if viertel.is_nan() && gedreht >= VIERTELKREIS {
                viertel = anteil;
            }
            if voll.is_nan() && gedreht >= 4.0 * VIERTELKREIS {
                voll = anteil;
            }
        }
        // bei 1 Hz liegt der Messpunkt bis zu einen Schritt (0,36 rad) hinter dem Viertelkreis
        assert!((0.60..0.72).contains(&viertel), "dt={dt}: {viertel}");
        assert!(voll > 0.98, "dt={dt}: {voll}");
        anteile.push(viertel);
    }
    assert!((anteile[0] - anteile[1]).abs() < 0.08, "{anteile:?}");
}

/// Die Glättung betrifft nur den gezeigten Abstand samt Pfeilrichtung. Überziehwarnung,
/// Soll-Querneigung, Band, Verlust und der eigene Radius bleiben die des Augenblicks.
#[test]
fn glaettung_laesst_warnung_optimum_und_verlust_unberuehrt() {
    let mut z = 0x1234_5678u32;
    let mut flug = Kreisflug::neu(radius(38.0 * GRAD, 27.0), true);
    let (mut geglaettet, mut gewarnt) = (0, 0);
    for _ in 0..900 {
        let roll = (40.0 + 15.0 * rausch(&mut z)) * GRAD;
        // Fahrt bis unter die Warngrenze, damit die Warnung in beiden Zuständen vorkommt
        let tas = 24.0 + 4.0 * rausch(&mut z);
        let (adv, roh) = flug.schritt(roll, tas, 1.0);
        assert_eq!(adv.status, Status::Ok);
        assert_eq!(adv.stall_warning, roh.stall_warning);
        assert_eq!(
            (adv.bank, adv.bank_opt, adv.band_lo, adv.band_hi, adv.radius),
            (roh.bank, roh.bank_opt, roh.band_lo, roh.band_hi, roh.radius)
        );
        assert_eq!(
            (adv.loss, adv.loss_bank, adv.loss_shift, adv.climb_opt),
            (roh.loss, roh.loss_bank, roh.loss_shift, roh.climb_opt)
        );
        geglaettet += ((adv.shift_m - roh.shift_m).abs() > 5.0) as u32;
        gewarnt += adv.stall_warning as u32;
    }
    // sonst vergliche der Test zwei gleiche Rechnungen
    assert!(
        geglaettet > 300,
        "Glättung wirkt nur in {geglaettet} Schritten"
    );
    assert!(
        (50..850).contains(&gewarnt),
        "Warnung in {gewarnt} Schritten"
    );
}

/// Nach einer Lücke (kein Kreisflug) und nach einem Wechsel der Kreisrichtung beginnt die
/// Mittelung neu: Ein alter Radius darf nicht in den neuen Kreis hineinwirken.
#[test]
fn mittelung_beginnt_nach_luecke_und_richtungswechsel_neu() {
    let r_weit = radius(25.0 * GRAD, 30.0);
    let mut flug = Kreisflug::neu(r_weit, true);
    for _ in 0..60 {
        flug.schritt(25.0 * GRAD, 30.0, 1.0);
    }
    // Richtungswechsel: erster Schritt des Linkskreises ungeglättet
    flug.rechts = false;
    flug.r_kreis = radius(45.0 * GRAD, 25.0);
    let (adv, roh) = flug.schritt(45.0 * GRAD, 25.0, 1.0);
    assert!(!adv.turn_right);
    assert_eq!(adv.shift_m, roh.shift_m);
    assert!(adv.shift_m < 0.5, "{}", adv.shift_m);
    // Lücke: vorige Empfehlung ohne Zahlen
    let mut flug = Kreisflug::neu(r_weit, true);
    for _ in 0..60 {
        flug.schritt(25.0 * GRAD, 30.0, 1.0);
    }
    flug.prev = Advice::default();
    flug.r_kreis = radius(45.0 * GRAD, 25.0);
    let (adv, roh) = flug.schritt(45.0 * GRAD, 25.0, 1.0);
    assert_eq!(adv.shift_m, roh.shift_m);
    assert!(adv.shift_m < 0.5, "{}", adv.shift_m);
}

/// Meldet der Sensor den Radius des Aufwinds zwischendurch als nicht belastbar, betrifft das den
/// eigenen Kreisradius nicht: Das Mittel läuft weiter, die Zahl springt nicht auf den
/// Augenblickswert (in den Echtdaten die letzten drei Sprünge über 50 m).
#[test]
fn mittelung_laeuft_ueber_wechsel_der_radiusgueltigkeit_weiter() {
    let r_eng = radius(46.0 * GRAD, 27.0);
    let mut flug = Kreisflug::neu(r_eng, true);
    for _ in 0..60 {
        flug.schritt(46.0 * GRAD, 27.0, 1.0);
    }
    // aufrichten auf 25°: roh springt der Abstand um den Unterschied der Radien (über 80 m)
    for k in 0..4 {
        flug.r_bekannt = k % 2 == 1;
        let vorher = flug.prev.shift_m;
        let (adv, roh) = flug.schritt(25.0 * GRAD, 27.0, 1.0);
        assert!(roh.shift_m > 80.0, "{}", roh.shift_m);
        assert!(
            (adv.shift_m - vorher).abs() < 50.0 && adv.shift_m < roh.shift_m - 10.0,
            "Schritt {k}: {vorher} -> {} (roh {})",
            adv.shift_m,
            roh.shift_m
        );
    }
}

/// Unsinnige Werte in einer von Hand gebauten Empfehlung (keine Zahl, Radius 0 oder unendlich,
/// Zeit läuft rückwärts) vergiften den gezeigten Abstand nicht
#[test]
fn unsinnige_werte_vergiften_die_mittelung_nicht() {
    let mut flug = Kreisflug::neu(radius(38.0 * GRAD, 27.0), true);
    for _ in 0..30 {
        flug.schritt(38.0 * GRAD, 27.0, 1.0);
    }
    let gut = flug.prev;
    let nan = f32::NAN;
    let inf = f32::INFINITY;
    for (bank, r, r_vorher, takte) in [
        (nan, 60.0, 95.0, 10i64),
        (0.66, nan, 95.0, 10),
        (0.66, 0.0, 95.0, 10),
        (0.66, inf, 95.0, 10),
        (0.66, 60.0, nan, 10),
        (0.66, 60.0, inf, 10),
        (0.66, 60.0, -5.0, 10),
        (0.0, 60.0, 95.0, 10),
        (0.66, 60.0, 95.0, -10),
        (0.66, 60.0, 95.0, 0),
    ] {
        let mut prev = gut;
        prev.radius_shift = r_vorher;
        let mut adv = gut;
        adv.bank = bank;
        adv.radius = r;
        adv.radius_shift = r;
        adv.tick = (gut.tick as i64 + takte) as u32;
        settle(&prev, &mut adv);
        for v in [adv.shift_m, adv.shift_bearing, adv.shift_right] {
            assert!(v.is_finite(), "{bank} {r} {r_vorher} {takte}: {adv:?}");
        }
    }
}

/// Die Mittelung hängt nicht am gemessenen Kurs: Steht der Kurs (Prüfstand, Simulator mit
/// festem Kurs), folgt der gezeigte Abstand einer neuen Querneigung trotzdem.
#[test]
fn stehender_kurs_haelt_die_mittelung_nicht_an() {
    let (r_alt, r_neu) = (radius(30.0 * GRAD, 27.0), radius(45.0 * GRAD, 27.0));
    let mut prev = Advice::default();
    let mut letzte = prev;
    for k in 0..600u32 {
        let roll = if k < 200 { 30.0 } else { 45.0 } * GRAD;
        let mut rx = ThermalRx::default();
        rx.receive(
            ThermalMsg {
                w0: 3.0,
                r: 120.0,
                confidence: 0.8,
                valid: true,
                circling: true,
                r_known: true,
                polar_from_display: true,
                counter: 1,
                core_east: r_alt,
                core_north: 0.0,
            },
            100 + k,
        );
        let fs = FlightState {
            roll,
            heading: 0.0,
            tas: 27.0,
        };
        let mut adv = advise(&rx, 100 + k, Some(&P), &fs);
        settle(&prev, &mut adv);
        prev = adv;
        letzte = adv;
        if k == 199 {
            assert!(adv.shift_m < 0.5, "{}", adv.shift_m);
        }
    }
    // 40 s nach dem Wechsel: mehr als zwei Vollkreise, der neue Radius ist übernommen
    let soll = r_alt - r_neu;
    assert!(
        (letzte.shift_m - soll).abs() < 0.5,
        "{} gegen {soll}",
        letzte.shift_m
    );
}

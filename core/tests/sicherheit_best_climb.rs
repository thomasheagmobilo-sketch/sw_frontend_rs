//! Sicherheitsrelevante Grenzen von Best Climb, gegen feste Zahlen gerechnet.
//!
//! Anlass: Gegenprüfung vom 17.12.2026 (Befunde A–D) und Mutationsproben, die kein Test bemerkte.
//! Jede Zahl hier ist von Hand gerechnet und benutzt die Konstanten der Bibliothek bewusst nicht:
//! ein Test, der seine Grenze aus derselben Konstante holt wie der Code, bemerkt deren Änderung
//! nicht.

use corelib::best_climb::*;
use corelib::flight_physics::polar_store::POLARS;
use corelib::*;

const P: CirclePolar = CirclePolar {
    v_ms: 22.5,
    s_min: 0.62,
    a: 0.0021,
    v_stall: 19.0,
};

fn rx(m: ThermalMsg) -> ThermalRx {
    let mut r = ThermalRx::default();
    r.receive(m, 100);
    r
}

/// Kern genau in der Kreismitte eines Rechtskreises mit Kurs Nord
fn centered(w0: f32, r_thermal: f32, roll: f32, tas: f32) -> ThermalMsg {
    ThermalMsg {
        w0,
        r: r_thermal,
        confidence: 0.8,
        valid: true,
        circling: true,
        r_known: true,
        polar_from_display: true,
        counter: 1,
        core_east: circle_radius(roll, tas),
        core_north: 0.0,
    }
}

fn fly(p: &CirclePolar, m: ThermalMsg, roll: f32, tas: f32) -> Advice {
    advise(
        &rx(m),
        100,
        Some(p),
        &FlightState {
            roll,
            heading: 0.0,
            tas,
        },
    )
}

fn polare(name: &str, dichte: f32, pilot: f32, wasser: f32) -> CirclePolar {
    let basic = *POLARS.iter().find(|p| p.name == name).expect("Muster");
    let mut gd = GliderData::from_basic_glider_data(basic);
    gd.pilot_weight = pilot.kg();
    gd.water_ballast = wasser.kg();
    let mut polar = Polar::default();
    polar.recalc_glider(&gd);
    polar.recalc(&gd, Density::from_kg_m3(dichte));
    polar.circle_polar().expect("Polare plausibel")
}

/// Befund A: Die Überziehgeschwindigkeit wächst auch über 70° Querneigung mit √(1/cos φ).
/// 75°, Vs 19 m/s: Vs·√n = 19·1,9656 = 37,35 m/s. Mit 34,2 m/s liegt man 8 % darunter.
#[test]
fn fahrt_warnung_auch_ueber_70_grad() {
    let roll = 75.0_f32.to_radians();
    assert!(
        (P.stall_speed(roll) - 37.35).abs() < 0.15,
        "{}",
        P.stall_speed(roll)
    );
    let a = fly(&P, centered(3.0, 120.0, roll, 34.2), roll, 34.2);
    assert!(
        a.stall_warning,
        "34,2 m/s bei 75° ohne FAHRT, Zustand {:?}",
        a.status
    );
    // auch nach links und bei 80°: 19·2,3998 = 45,6 m/s
    let a = fly(&P, centered(3.0, 120.0, roll, 34.2), -roll, 34.2);
    assert!(a.stall_warning);
    let steep = 80.0_f32.to_radians();
    assert!((P.stall_speed(steep) - 45.6).abs() < 0.3);
    // weit über der Grenze bleibt die Warnung aus: 75° mit 45 m/s (1,20·Vs·√n)
    assert!(!fly(&P, centered(3.0, 120.0, roll, 45.0), roll, 45.0).stall_warning);
}

/// Lastvielfaches und Eigensinken bis 70° ungekappt: 65° → n = 2,3662, n^1,5 = 3,6398.
/// Bei der Fahrt des geringsten Sinkens (22,5·√n) ist das Sinken 0,62·3,6398 = 2,2567 m/s,
/// die Überziehgeschwindigkeit 19·1,5382 = 29,23 m/s.
#[test]
fn lastvielfaches_bei_65_grad() {
    let b = 65.0_f32.to_radians();
    assert!(
        (load_factor(b) - 2.3662).abs() < 0.004,
        "{}",
        load_factor(b)
    );
    let v = 22.5 * 2.3662_f32.sqrt();
    assert!((P.sink(b, v) - 2.2567).abs() < 0.01, "{}", P.sink(b, v));
    assert!(
        (P.stall_speed(b) - 29.23).abs() < 0.05,
        "{}",
        P.stall_speed(b)
    );
}

/// Warnschwelle und Sollfahrt mit festen Zahlen. Vs 20 m/s, 60° → Vs·√2 = 28,284 m/s.
/// Gewarnt wird unter 1,08·28,284 = 30,55 m/s; empfohlen werden mindestens 1,12·28,284 = 31,68.
#[test]
fn warnschwelle_und_sollfahrt_fest() {
    let p = CirclePolar {
        v_ms: 19.0,
        v_stall: 20.0,
        ..P
    };
    let b = 60.0_f32.to_radians();
    assert!(
        (p.speed_opt(b) - 31.68).abs() < 0.08,
        "Sollfahrt {}",
        p.speed_opt(b)
    );
    // 1,07 und 1,09 der Überziehgeschwindigkeit im Kreis
    for (tas, warn) in [(30.26_f32, true), (30.83, false)] {
        let a = fly(&p, centered(3.0, 110.0, b, tas), b, tas);
        assert_eq!(a.status, Status::Ok);
        assert_eq!(a.stall_warning, warn, "{tas} m/s");
    }
    // Geradeausnah, 30°: Vs·√1,1547 = 21,49; Warnung unter 23,21
    let b = 30.0_f32.to_radians();
    assert!(fly(&p, centered(3.0, 110.0, b, 23.0), b, 23.0).stall_warning);
    assert!(!fly(&p, centered(3.0, 110.0, b, 23.45), b, 23.45).stall_warning);
}

/// Befund B: Bei Polaren, deren Scheitel unter der Sollfahrt liegt, darf langsamer als die
/// Sollfahrt nie besser bewertet werden als die Sollfahrt selbst, und unterhalb der Warnschwelle
/// steht nie „grün“ ohne FAHRT. Beispiel der Gegenprüfung: v_ms 19, Vs 20, Querneigung im Optimum.
#[test]
fn langsam_wird_nicht_belohnt() {
    let p = CirclePolar {
        v_ms: 19.0,
        v_stall: 20.0,
        ..P
    };
    // Sensor meldet 3,0 m/s und 110 m, bewertet wird mit 0,85·3,0 = 2,55 und 1,15·110 = 126,5
    let o = optimum(&p, 2.55, 126.5);
    let at = |bank: f32, f: f32| {
        let tas = 20.0 * f * (1.0 / bank.cos()).sqrt();
        fly(&p, centered(3.0, 110.0, bank, tas), bank, tas)
    };
    // im Optimum, 15° zu flach und 10° zu steil: der Verlust bei Sollfahrt ist die Untergrenze
    let mut verlust_bei_sollfahrt = [0.0_f32; 3];
    for (i, d_bank) in [0.0_f32, -15.0, 10.0].into_iter().enumerate() {
        let bank = o.bank + d_bank.to_radians();
        let soll = at(bank, 1.12);
        assert_eq!(soll.status, Status::Ok);
        assert!(!soll.stall_warning, "Sollfahrt warnt: {soll:?}");
        verlust_bei_sollfahrt[i] = soll.loss;
        for step in 0..=24 {
            let f = 1.00 + 0.005 * step as f32;
            let a = at(bank, f);
            assert_eq!(a.status, Status::Ok, "{f}");
            // 0,005 m/s Spielraum für die Näherungen von Cosinus und Wurzel
            assert!(
                a.loss >= soll.loss - 0.005 && a.loss_bank >= soll.loss_bank - 0.005,
                "{d_bank}° neben dem Optimum, {f}·Vs·√n: Verlust {} kleiner als bei Sollfahrt {}",
                a.loss,
                soll.loss
            );
            if f < 1.075 {
                assert!(a.stall_warning, "{f}·Vs·√n ohne FAHRT, Ampel {:?}", a.level);
            }
        }
    }
    println!("Verlust bei Sollfahrt (Optimum, −15°, +10°): {verlust_bei_sollfahrt:?}");
    assert!(verlust_bei_sollfahrt[0] < 0.01);
    // die Probe taugt nur, wenn neben dem Optimum wirklich etwas zu verlieren ist
    assert!(verlust_bei_sollfahrt[1] > 0.05 && verlust_bei_sollfahrt[2] > 0.02);
    // der gemeldete Fall: 1,045·Vs·√n im Optimum
    let a = at(o.bank, 1.045);
    println!(
        "1,045·Vs·√n bei {:.1}°: Verlust {:.3}, Ampel {:?}, FAHRT {}",
        o.bank.to_degrees(),
        a.loss,
        a.level,
        a.stall_warning
    );
    assert!(a.stall_warning);
}

/// Befund D: FAHRT hängt nicht an einer gültigen Thermikschätzung. Sobald der Sensor Kreisflug
/// meldet und Polare, Fahrt und Querneigung bekannt sind, wird geprüft – auch bei „SUCHE KERN“.
#[test]
fn fahrt_warnung_auch_ohne_empfehlung() {
    let roll = 45.0_f32.to_radians();
    let slow = P.stall_speed(roll) * 0.98; // 19·1,1892·0,98 = 22,14 m/s
    assert!((slow - 22.14).abs() < 0.05);
    let good = centered(3.0, 120.0, roll, slow);
    let cases = [
        (
            "Konfidenz zu klein",
            ThermalMsg {
                confidence: 0.1,
                ..good
            },
        ),
        (
            "Schätzung ungültig",
            ThermalMsg {
                valid: false,
                ..good
            },
        ),
        ("kein Aufwind", ThermalMsg { w0: 0.0, ..good }),
        ("Radius fehlt", ThermalMsg { r: 0.0, ..good }),
        (
            "Kern nicht endlich",
            ThermalMsg {
                core_east: f32::NAN,
                ..good
            },
        ),
    ];
    for (name, m) in cases {
        let a = fly(&P, m, roll, slow);
        assert_eq!(a.status, Status::Searching, "{name}");
        assert!(a.stall_warning, "{name}: keine FAHRT-Warnung");
        // und mit genug Fahrt keine: 1,20·Vs·√n
        let a = fly(&P, m, roll, P.stall_speed(roll) * 1.20);
        assert!(!a.stall_warning, "{name}: Warnung trotz 1,20·Vs·√n");
    }
    // Zustände ohne Prüfung: dort darf nichts stehen, was wie ein Ergebnis aussieht
    let a = advise(
        &rx(good),
        100,
        None,
        &FlightState {
            roll,
            heading: 0.0,
            tas: slow,
        },
    );
    assert_eq!((a.status, a.stall_warning), (Status::NoPolar, false));
    let straight = ThermalMsg {
        circling: false,
        ..good
    };
    let a = fly(&P, straight, roll, slow);
    assert_eq!((a.status, a.stall_warning), (Status::NotCircling, false));
    let a = advise(
        &rx(good),
        100_000,
        Some(&P),
        &FlightState {
            roll,
            heading: 0.0,
            tas: slow,
        },
    );
    assert_eq!((a.status, a.stall_warning), (Status::NoData, false));
    // nicht endliche Fahrt oder Querneigung: keine Aussage
    for (r, t) in [(f32::NAN, slow), (roll, f32::NAN), (roll, f32::INFINITY)] {
        let a = fly(&P, good, r, t);
        assert!(!a.stall_warning && a.status != Status::Ok);
    }
    // am Boden / ohne Fahrtmessung (unter der halben Überziehgeschwindigkeit) keine Warnung
    assert!(!fly(&P, good, roll, 5.0).stall_warning);
}

/// Wasserballast und Dichte gehen in die Überziehgeschwindigkeit und in die Polare ein.
/// LS-3 WL (295 kg leer, 10,5 m²), Dichte 1,112:
///   385 kg → √(2·385·9,80665/(1,112·10,5·1,5)) = 20,764 m/s
///   485 kg (100 kg Wasser) → 20,764·√(485/385) = 23,305 m/s
/// Die Fahrt des geringsten Sinkens und das Sinken selbst wachsen mit demselben Faktor 1,1224.
#[test]
fn ballast_geht_in_ueberziehgeschwindigkeit_und_polare() {
    let leer = polare("LS-3 WL", 1.112, 90.0, 0.0);
    let voll = polare("LS-3 WL", 1.112, 90.0, 100.0);
    assert!((leer.v_stall - 20.764).abs() < 0.021, "{}", leer.v_stall);
    assert!((voll.v_stall - 23.305).abs() < 0.024, "{}", voll.v_stall);
    for (name, a, b) in [
        ("v_ms", leer.v_ms, voll.v_ms),
        ("s_min", leer.s_min, voll.s_min),
    ] {
        assert!((b / a - 1.1224).abs() < 0.002, "{name}: {a} → {b}");
    }
    assert!((leer.a / voll.a - 1.1224).abs() < 0.002);
    // schwererer Pilot wirkt wie Wasser
    let schwer = polare("LS-3 WL", 1.112, 190.0, 0.0);
    assert!((schwer.v_stall - voll.v_stall).abs() < 1.0e-3);
    // dünnere Luft: 0,9 kg/m³ → 20,764·√(1,112/0,9) = 23,080 m/s (wahre Fahrt)
    let hoch = polare("LS-3 WL", 0.9, 90.0, 0.0);
    assert!((hoch.v_stall - 23.080).abs() < 0.024, "{}", hoch.v_stall);
}

/// Was der Ballast an der Empfehlung ändert (Massenverhältnis 1,0 gegen 1,3, LS-3 WL, 385 kg →
/// 500,5 kg): Das erreichbare Steigen wird in jedem Bart kleiner; die Soll-Querneigung ändert
/// sich um wenige Grad, meist steiler, im engen Bart flacher (nicht geprüft, nur ausgegeben).
/// Wer mit Ballast die Sollfahrt für „leer“ flöge, läge unter der Überziehfahrt für „voll“ –
/// deshalb muss der Ballast eingehen.
#[test]
fn ballastverhaeltnis_1_3_gegen_1_0() {
    let leer = polare("LS-3 WL", 1.225, 90.0, 0.0);
    let voll = polare("LS-3 WL", 1.225, 90.0, 115.5);
    assert!((voll.v_stall / leer.v_stall - 1.3_f32.sqrt()).abs() < 1.0e-3);
    for (w0, rt) in [
        (2.0_f32, 80.0_f32),
        (3.0, 110.0),
        (2.0, 150.0),
        (4.0, 200.0),
    ] {
        let (a, b) = (optimum(&leer, w0, rt), optimum(&voll, w0, rt));
        // die Empfehlung für „leer“ mit dem vollen Flugzeug geflogen
        let v_leer = leer.speed_opt(a.bank);
        let unter_vs = v_leer / voll.stall_speed(a.bank);
        println!(
            "w0 {w0} R {rt}: leer {:.1}° {:.1} km/h Steigen {:.2} | voll {:.1}° {:.1} km/h Steigen {:.2} | Fahrt für leer = {:.3}·Vs(voll)",
            a.bank.to_degrees(),
            v_leer * 3.6,
            a.climb,
            b.bank.to_degrees(),
            voll.speed_opt(b.bank) * 3.6,
            b.climb,
            unter_vs
        );
        assert!(b.climb < a.climb, "mit Ballast steigt es nicht besser");
        assert!(voll.speed_opt(b.bank) >= 1.119 * voll.stall_speed(b.bank));
        // 1,12/√1,3 = 0,982: die Sollfahrt für „leer“ liegt unter der Überziehfahrt für „voll“
        assert!(unter_vs < 1.0, "{unter_vs}");
    }
}

/// Der angenommene Höchstauftriebsbeiwert gegen die Polarendaten: Am langsamsten Polarpunkt
/// fliegt das Muster nachweislich stationär; die geschätzte Überziehgeschwindigkeit bei
/// Bezugsmasse darf deshalb nicht darüber liegen. Das begrenzt die Annahme nach unten (zu
/// vorsichtig). Nach oben (zu optimistisch) gibt es im Speicher keine Daten – dafür bräuchte es
/// Handbuchwerte je Muster; diese Richtung bleibt eine Annahme.
#[test]
fn ueberziehschaetzung_gegen_langsamsten_polarpunkt() {
    let (mut n, mut drueber, mut in_warnung) = (0, Vec::new(), Vec::new());
    for basic in POLARS {
        if basic.wing_area <= 1.0 || basic.reference_weight <= basic.empty_mass {
            continue;
        }
        let mut gd = GliderData::from_basic_glider_data(*basic);
        gd.pilot_weight = (basic.reference_weight - basic.empty_mass).kg();
        let mut polar = Polar::default();
        polar.recalc_glider(&gd);
        polar.recalc(&gd, Density::from_kg_m3(1.225));
        let Some(cp) = polar.circle_polar() else {
            continue;
        };
        n += 1;
        let v1 = basic.polar_values[0][0] / 3.6;
        if cp.v_stall > v1 {
            drueber.push(basic.name);
        }
        if 1.08 * cp.v_stall > v1 {
            in_warnung.push(basic.name);
        }
    }
    println!("{n} Muster; Vs über langsamstem Polarpunkt: {drueber:?}; Warnschwelle darüber: {in_warnung:?}");
    assert!(n >= 150, "{n}");
    // ASW 28 18m: 345 kg auf 10,5 m² bei 65 km/h verlangt CL 1,61 (Fläche der 15-m-Version im
    // Speicher). Kein anderes Muster hat einen Polarpunkt unter der geschätzten Vs.
    assert_eq!(drueber, ["ASW 28 18m"]);
    assert_eq!(in_warnung.len(), 3, "{in_warnung:?}");
}

/// Zählung für Spezifikation und Kommentar in `polar.rs`: bei wie vielen Mustern liegt der
/// Scheitel der Näherungsparabel unter der geschätzten Überziehgeschwindigkeit (90 kg Pilot,
/// Dichte 1,225)? Bei diesen bestimmt allein der Abstand zur Überziehgeschwindigkeit die
/// Sollfahrt.
#[test]
fn scheitel_unter_ueberziehgeschwindigkeit_gezaehlt() {
    let (mut alle, mut unter_vs, mut unter_108, mut unter_112) = (0, 0, 0, 0);
    for basic in POLARS {
        let mut gd = GliderData::from_basic_glider_data(*basic);
        gd.pilot_weight = 90.0.kg();
        let mut polar = Polar::default();
        polar.recalc_glider(&gd);
        polar.recalc(&gd, Density::from_kg_m3(1.225));
        let Some(cp) = polar.circle_polar() else {
            continue;
        };
        alle += 1;
        unter_vs += (cp.v_ms < cp.v_stall) as i32;
        unter_108 += (cp.v_ms < 1.08 * cp.v_stall) as i32;
        unter_112 += (cp.v_ms < 1.12 * cp.v_stall) as i32;
    }
    println!("{alle} Muster; Scheitel unter Vs {unter_vs}, unter 1,08·Vs {unter_108}, unter 1,12·Vs {unter_112}");
    assert_eq!((POLARS.len(), alle), (172, 168));
    assert_eq!((unter_vs, unter_108, unter_112), (26, 49, 64));
}

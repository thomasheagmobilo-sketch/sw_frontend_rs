//! Best Climb muss auf Gerät, Host und Simulator dieselben Zahlen liefern.
//!
//! Anlass: `f32::sqrt` ist ohne Standardbibliothek die Bit-Näherung von micromath (0 bis 6 % zu
//! groß), mit Standardbibliothek die genaue Wurzel. Dieser Test liegt bewusst unter `tests/`: die
//! Bibliothek wird hier wie für das Gerät ohne Standardbibliothek übersetzt. In den Modultests
//! unter `src/` ist sie eingebunden, dort fiele der Unterschied nicht auf.

use corelib::best_climb::{sqrt, CirclePolar};
use corelib::flight_physics::polar_store::POLARS;
use corelib::*;

fn polare(name: &str, dichte: f32) -> (Polar, GliderData) {
    let basic = *POLARS.iter().find(|p| p.name == name).expect("Muster");
    let gd = GliderData::from_basic_glider_data(basic); // 90 kg Pilot, kein Wasser
    let mut polar = Polar::default();
    polar.recalc_glider(&gd);
    polar.recalc(&gd, Density::from_kg_m3(dichte));
    (polar, gd)
}

/// Dieselbe Rechnung von Hand in doppelter Genauigkeit mit genauer Wurzel
fn von_hand(gd: &GliderData, dichte: f64) -> CirclePolar {
    let b = &gd.basic_glider_data;
    let p: Vec<(f64, f64)> = b
        .polar_values
        .iter()
        .map(|v| (v[0] as f64 / 3.6, v[1] as f64))
        .collect();
    let ((v1, w1), (v2, w2), (v3, w3)) = (p[0], p[1], p[2]);
    let a = ((v2 - v3) * (w1 - w3) + (v3 - v1) * (w2 - w3))
        / (v1 * v1 * (v2 - v3) + v2 * v2 * (v3 - v1) + v3 * v3 * (v1 - v2));
    let bb = (w2 - w3 - a * (v2 * v2 - v3 * v3)) / (v2 - v3);
    let c = w3 - a * v3 * v3 - bb * v3;
    let masse = b.empty_mass as f64 + 90.0;
    let ratio = (masse / b.reference_weight as f64).sqrt() * (1.225 / dichte).sqrt();
    let (a, c) = (a / ratio, c * ratio);
    CirclePolar {
        v_ms: (-bb / (2.0 * a)) as f32,
        s_min: (c - bb * bb / (4.0 * a)).abs() as f32,
        a: a.abs() as f32,
        v_stall: (2.0 * masse * 9.80665 / (dichte * b.wing_area as f64 * 1.5)).sqrt() as f32,
    }
}

#[test]
fn wurzel_gegen_genaue_wurzel() {
    let mut worst = 0.0_f64;
    let mut x = 1.0e-4_f32;
    while x < 1.0e7 {
        let (a, b) = (sqrt(x) as f64, (x as f64).sqrt());
        worst = worst.max(((a - b) / b).abs());
        x *= 1.003;
    }
    println!("groesster relativer Fehler der Wurzel {worst:.2e}");
    assert!(worst < 1.0e-3, "{worst}");
    assert!(worst < 1.0e-5, "{worst}"); // tatsächlich viel besser als gefordert
}

/// Handrechnung: LS-3 WL, 295 + 90 kg, 10,5 m², Dichte 1,112 → √(2·385·9,80665/(1,112·10,5·1,5))
/// = 20,764 m/s. Die Näherung lieferte 21,473.
#[test]
fn ueberziehgeschwindigkeit_ls3_wl_von_hand() {
    let (polar, _) = polare("LS-3 WL", 1.112);
    let cp = polar.circle_polar().expect("Polare");
    println!("LS-3 WL: {cp:?}");
    assert!((cp.v_stall - 20.764).abs() < 0.0208, "{}", cp.v_stall); // 0,1 %
                                                                     // derselbe Frame, den der Simulator (genaue Wurzel) vor der Änderung sendete
    assert_eq!(
        cp.encode().expect("plausibel"),
        [0xb0, 0x08, 0x70, 0x02, 0x34, 0x06]
    );
}

/// Muster, deren Speicherpolare keine brauchbare Kreispolare ergibt (bei jeder Dichte)
const OHNE_KREISPOLARE: [&str; 4] = ["304 CZ", "Delta USHPA-2", "Delta USHPA-3", "Delta USHPA-4"];

#[test]
fn alle_muster_gegen_handrechnung() {
    let (mut worst, mut n) = (0.0_f32, 0);
    let mut ohne: Vec<&str> = Vec::new();
    for basic in POLARS {
        for dichte in [1.225_f32, 1.112, 0.9] {
            let (polar, gd) = polare(basic.name, dichte);
            let Some(cp) = polar.circle_polar() else {
                if !ohne.contains(&basic.name) {
                    ohne.push(basic.name);
                }
                continue;
            };
            let hand = von_hand(&gd, dichte as f64);
            for (ist, soll) in [
                (cp.v_ms, hand.v_ms),
                (cp.s_min, hand.s_min),
                (cp.a, hand.a),
                (cp.v_stall, hand.v_stall),
            ] {
                let rel = ((ist - soll) / soll).abs();
                worst = worst.max(rel);
                assert!(
                    rel < 1.0e-3,
                    "{} Dichte {dichte}: {ist} / {soll}",
                    basic.name
                );
            }
            n += 1;
        }
    }
    println!("{n} Polaren, groesste relative Abweichung {worst:.2e}");
    println!("ohne Kreispolare: {ohne:?}");
    // Keine Polare darf still übersprungen werden: Auslassungen stehen hier mit Namen.
    assert_eq!(ohne, OHNE_KREISPOLARE);
    assert_eq!(n, 3 * (POLARS.len() - ohne.len()));
}

/// Der Tangens darf nicht an der micromath-Version hängen: Geräte und Simulator sind auf 2.0/2.1
/// festgeschrieben (tan = sin/cos der groben Näherungen), dieser Test läuft mit der neuesten
/// Fassung (ab 2.2 eigene Reihe). Mit `F32Ext::tan` kam hier 45,590° heraus, im Simulator 45,601° (Stand mit Abstand 1,08;
/// seit Abstand 1,12 liegt das Optimum bei 46,254°, in doppelter Genauigkeit nachgerechnet 46,268°).
#[test]
fn tangens_haengt_nicht_an_der_micromath_version() {
    let (mut worst, mut x) = (0.0_f64, -1.5_f32);
    while x <= 1.5 {
        let (ist, soll) = (corelib::best_climb::tan(x) as f64, (x as f64).tan());
        if soll.abs() > 1.0e-3 {
            worst = worst.max(((ist - soll) / soll).abs());
        }
        x += 0.001;
    }
    println!("groesster relativer Fehler des Tangens {worst:.2e}");
    assert!(worst < 1.0e-5, "{worst}");
    assert_eq!(corelib::best_climb::tan(0.0), 0.0);
    assert!(corelib::best_climb::tan(f32::NAN).is_nan());

    let (polar, _) = polare("LS-3 WL", 1.112);
    let cp = polar.circle_polar().expect("Polare");
    let opt = corelib::best_climb::optimum(&cp, 3.0, 110.0);
    let grad = |x: f32| x * 180.0 / core::f32::consts::PI;
    println!(
        "Optimum {:.4} Band {:.4}..{:.4}",
        grad(opt.bank),
        grad(opt.band_lo),
        grad(opt.band_hi)
    );
    assert!(
        (grad(opt.bank) - 46.2538).abs() < 2.0e-4,
        "{}",
        grad(opt.bank)
    );
}

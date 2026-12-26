//! Der Schätzer überschätzt bei Böen den Kern: Bewertet wird mit gedämpfter Glocke.
//! Herleitung: vier Thermikflüge und künstliche Aufwinde bekannter Form, 26.12.2026.
use corelib::best_climb::*;

const POLAR: CirclePolar = CirclePolar {
    v_ms: 25.7,
    s_min: 0.61,
    a: 0.00138,
    v_stall: 21.8,
};

fn rx(w0: f32, r: f32, east: f32) -> ThermalRx {
    let mut rx = ThermalRx::default();
    rx.receive(
        ThermalMsg {
            w0,
            r,
            confidence: 0.8,
            valid: true,
            circling: true,
            r_known: true,
            polar_from_display: true,
            counter: 1,
            core_east: east,
            core_north: 0.0,
        },
        100,
    );
    rx
}

fn flug(bank_deg: f32) -> FlightState {
    let roll = bank_deg * DEG;
    FlightState {
        roll,
        heading: 0.0,
        tas: POLAR.speed_opt(roll),
    }
}

fn rat(w0: f32, r: f32, bank_deg: f32) -> Advice {
    let fs = flug(bank_deg);
    let mitte = circle_radius(fs.roll, fs.tas);
    advise(&rx(w0, r, mitte), 100, Some(&POLAR), &fs)
}

#[test]
fn soll_und_verlust_mit_gedaempfter_glocke() {
    for (w0, r) in [(2.0_f32, 100.0_f32), (3.5, 130.0), (5.0, 170.0)] {
        let a = rat(w0, r, 36.0);
        assert_eq!(a.status, Status::Ok);
        let (w, rr) = (w0 * 0.85, r * 1.15);
        let o = optimum(&POLAR, w, rr);
        assert!((a.bank_opt - o.bank).abs() < 1e-5, "Soll {w0}/{r}");
        let soll = o.climb - climb_centered(&POLAR, w, rr, 36.0 * DEG);
        assert!((a.loss - soll).abs() < 2e-3, "Verlust {} / {soll}", a.loss);
    }
}

/// Weniger steil und weniger Verlust als mit den rohen Werten, aber keine Umkehr des Rats
#[test]
fn milder_aber_gleiche_richtung() {
    for (w0, r) in [(2.0_f32, 100.0_f32), (3.5, 130.0), (5.0, 170.0)] {
        let a = rat(w0, r, 30.0);
        let roh = optimum(&POLAR, w0, r).bank;
        assert!(
            a.bank_opt < roh - 1.0 * DEG,
            "{} / {}",
            a.bank_opt / DEG,
            roh / DEG
        );
        assert!(a.bank_opt > roh - 8.0 * DEG);
    }
}

/// Kernlage und angezeigte Rohwerte des Sensors bleiben unberührt
#[test]
fn kernpfeil_unveraendert() {
    let fs = flug(36.0);
    let radius = circle_radius(fs.roll, fs.tas);
    let a = advise(&rx(3.5, 130.0, radius + 60.0), 100, Some(&POLAR), &fs);
    assert!((a.shift_m - 60.0).abs() < 0.1);
    assert_eq!((a.w0, a.r_thermal), (3.5, 130.0));
}

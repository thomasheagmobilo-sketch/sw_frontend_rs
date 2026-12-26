//! Fehlerbehebungen Gruppe D (Funde 18, 19, 23, 24, 29, 30, 31, 32 und Kreisstatistik).
//! Jeder Test beschreibt das RICHTIGE Verhalten.
use corelib::*;

fn ls3() -> GliderData {
    let mut b = *polar_store::POLARS
        .iter()
        .find(|p| p.name == "LS-3 WL")
        .unwrap();
    b.empty_mass = 306.0; // mit 90 kg Pilot = Bezugsmasse 396 kg
    GliderData::from_basic_glider_data(b)
}

fn polar(gd: &GliderData, rho: f32) -> Polar {
    let mut p = Polar::default();
    p.recalc_glider(gd);
    p.recalc(gd, Density::from_kg_m3(rho));
    p
}

// ---------------------------------------------------------------- Fund 18

/// Netto Plus in ruhiger Luft knapp unter und knapp über dem besten Gleiten: stetig, auch mit Mücken.
#[test]
fn f18_netto_plus_stetig_am_besten_gleiten_mit_muecken() {
    for bugs in [1.0f32, 1.1, 1.25, 1.5] {
        let mut gd = ls3();
        gd.set_bugs(bugs);
        let p = polar(&gd, 1.225);
        // v_ld_max aus der Polare: Gleitzahl-Maximum liegt dort, wo das Sinken eine Tangente durch 0 hat
        let z = |kmh: f32| {
            let v = AirSpeed::from_tas_at_nn(kmh.km_h());
            p.netto_plus_sink_rate(p.sink_rate(v), v).to_m_s()
        };
        // Sinken im Gleiten bei bestem Gleiten: Vario liegt ueber v_ld_max auf dem Wert dort
        let unten = z(100.0);
        let oben = z(120.0);
        assert!(
            (unten - oben).abs() < 0.12,
            "Mücken {bugs}: Netto Plus springt von {unten:.3} auf {oben:.3}"
        );
        // oberhalb der Grenze weitgehend unabhaengig von der Geschwindigkeit (Handbuch)
        assert!(
            (z(120.0) - z(180.0)).abs() < 0.01,
            "Mücken {bugs}: {} / {}",
            z(120.0),
            z(180.0)
        );
    }
}

/// Ohne Mücken bleiben die Werte unverändert (Werte vom Prüfer gemessen: -0,695 über dem besten Gleiten).
#[test]
fn f18_netto_plus_ohne_muecken_unveraendert() {
    let p = polar(&ls3(), 1.225);
    let v = AirSpeed::from_tas_at_nn(180.0.km_h());
    let w = p.netto_plus_sink_rate(p.sink_rate(v), v).to_m_s();
    assert!((w + 0.695).abs() < 0.001, "{w}");
}

/// Wert oberhalb des besten Gleitens muss mit Mücken dem Sinken im besten Gleiten folgen.
#[test]
fn f18_netto_plus_folgt_dem_muecken_sinken() {
    let mut gd = ls3();
    gd.set_bugs(1.5);
    let p = polar(&gd, 1.225);
    let v = AirSpeed::from_tas_at_nn(180.0.km_h());
    let w = p.netto_plus_sink_rate(p.sink_rate(v), v).to_m_s();
    // mit 50 % Mücken doppeltes Sinken von -0,695 (Prüfer: -1,285 knapp unter dem besten Gleiten)
    assert!((w + 1.39).abs() < 0.02, "{w}");
}

// ---------------------------------------------------------------- Fund 19

fn hoechstfahrt_ias_kmh(gd: &GliderData) -> f32 {
    gd.basic_glider_data.max_speed
}

/// Die Sollfahrt darf nie eine höhere IAS als die zulässige verlangen, auch in dichter Luft nicht.
#[test]
fn f19_sollfahrt_ueberschreitet_nie_die_zulaessige_ias() {
    let gd = ls3();
    let vne = hoechstfahrt_ias_kmh(&gd);
    for rho in [1.5f32, 1.4, 1.3, 1.225, 1.1, 1.0, 0.9, 0.8] {
        let p = polar(&gd, rho);
        for met in [-3.0f32, -5.0, -7.0, -10.0] {
            for mc in [0.0f32, 2.0, 5.0] {
                let s = p.speed_to_fly(met.m_s(), mc.m_s());
                assert!(
                    s.ias().to_km_h() <= vne + 0.01,
                    "rho {rho} Saldo {met} MC {mc}: IAS {} über {vne}",
                    s.ias().to_km_h()
                );
            }
        }
    }
}

/// Flattergrenze in der Höhe nicht verschlechtern: die Sollfahrt bleibt dort auf Vne als TAS gedeckelt.
#[test]
fn f19_sollfahrt_in_der_hoehe_bleibt_bei_vne_als_tas() {
    let gd = ls3();
    let vne = hoechstfahrt_ias_kmh(&gd);
    for rho in [1.0f32, 0.9, 0.8] {
        let s = polar(&gd, rho).speed_to_fly((-10.0).m_s(), 0.0.m_s());
        assert!(
            s.tas().to_km_h() <= vne + 0.01,
            "rho {rho}: TAS {}",
            s.tas().to_km_h()
        );
    }
}

/// Das Eigensinken (Netto, Vario) darf bei zulässiger IAS nicht einfrieren, auch in der Höhe nicht.
#[test]
fn f19_eigensinken_friert_in_der_hoehe_nicht_ein() {
    let gd = ls3();
    let rho = 0.9f32;
    let r = (1.225f32 / rho).sqrt();
    let p = polar(&gd, rho);
    let ias = |k: f32| AirSpeed::new(k / 3.6, k / 3.6 * r);
    let (a, b) = (
        p.sink_rate(ias(235.0)).to_m_s(),
        p.sink_rate(ias(245.0)).to_m_s(),
    );
    assert!(b < a - 0.01, "Sinken bei IAS 235: {a}, bei 245: {b}");
}

// ------------------------------------------------------------ Fund 23 und 24

mod best_climb_luecke {
    use corelib::best_climb::*;

    fn msg(confidence: f32, counter: u8) -> ThermalMsg {
        ThermalMsg {
            valid: true,
            circling: true,
            confidence,
            counter,
            ..Default::default()
        }
    }

    /// Nach einer Sensorlücke gilt wieder die Einschaltschwelle, wie beim Kaltstart.
    #[test]
    fn f23_nach_luecke_gilt_die_einschaltschwelle() {
        let mut kalt = ThermalRx::default();
        kalt.receive(msg(0.22, 1), 500);
        assert!(!kalt.trusted);

        let mut r = ThermalRx::default();
        r.receive(msg(0.8, 1), 100);
        assert!(r.trusted);
        r.receive(msg(0.22, 2), 500); // 40 s Lücke
        assert!(!r.trusted, "nach der Lücke darf 0,22 nicht tragen");
    }

    /// Ohne Lücke bleibt die Haltegrenze (kein Flackern).
    #[test]
    fn f23_ohne_luecke_bleibt_die_hysterese() {
        let mut r = ThermalRx::default();
        r.receive(msg(0.8, 1), 100);
        r.receive(msg(0.22, 2), 101);
        assert!(r.trusted);
        r.receive(msg(0.22, 3), 120); // genau STALE_RX_TICKS später: noch keine Lücke
        assert!(r.trusted);
    }

    /// Auch nach stehendem Zähler (Schätzer pausiert) beginnt es wie frisch.
    #[test]
    fn f23_nach_stehendem_zaehler_gilt_die_einschaltschwelle() {
        let mut r = ThermalRx::default();
        r.receive(msg(0.8, 1), 100);
        for t in 101..=140 {
            r.receive(msg(0.8, 1), t); // Frames leben, Zähler steht
        }
        assert!(r.is_stale(140));
        r.receive(msg(0.22, 2), 141);
        assert!(!r.trusted);
    }

    /// Der erste frische Frame nach einer Lücke ist nicht "Zähler steht", auch bei gleichem Zähler.
    #[test]
    fn f24_erster_frame_nach_luecke_ist_frisch() {
        for c in 0..16u8 {
            let mut r = ThermalRx::default();
            r.receive(msg(0.9, 5), 100);
            assert!(r.is_stale(200));
            r.receive(msg(0.9, c), 200);
            assert!(
                !r.is_stale(200),
                "Zähler {c}: erster frischer Frame gilt als stumm"
            );
            assert!(!r.is_stale(210));
        }
    }

    /// Ein wirklich stehender Zähler bei lebenden Frames wird weiter erkannt.
    #[test]
    fn f24_stehender_zaehler_wird_weiter_erkannt() {
        let mut r = ThermalRx::default();
        r.receive(msg(0.9, 5), 100);
        r.receive(msg(0.9, 5), 200); // nach Lücke
        for t in 201..=230 {
            r.receive(msg(0.9, 5), t);
        }
        assert!(!r.is_stale(230), "Zähler steht erst seit 30 Takten");
        r.receive(msg(0.9, 5), 231);
        assert!(r.is_stale(231), "Zähler steht seit 31 Takten");
    }
}

// ------------------------------------------------------------ Kreisstatistik

mod kreisstatistik {
    use corelib::CircleStats;

    const BINS: usize = 24;

    /// Gierwinkel in Bogenmaß mitten im Sektor i
    fn yaw(i: usize) -> f32 {
        (i as f32 + 0.5) / BINS as f32 * core::f32::consts::TAU
    }

    /// Mit nur einem Sektor ist der Unterschied null; ein zweiter Sektor mit Wert 0 zeigt den Mittelwert
    /// des ersten: zwei Werte 4 und 8 im selben Sektor ergeben den Mittelwert 6, nicht 8.
    #[test]
    fn mittelwert_ist_der_mittelwert_der_letzten_werte() {
        let mut s = CircleStats::default();
        s.update_max_min(yaw(0), 4.0, true);
        s.update_max_min(yaw(0), 8.0, true);
        // zweiter Sektor mit Wert 0 macht den Mittelwert von Sektor 0 als Unterschied sichtbar
        let d = s.update_max_min(yaw(1), 0.0, true).unwrap();
        assert!((d - 6.0).abs() < 1e-4, "Unterschied {d} statt 6");
    }

    /// Drei Werte 3, 6, 9: Mittelwert 6
    #[test]
    fn drei_werte_mitteln_gleichmaessig() {
        let mut s = CircleStats::default();
        for v in [3.0, 6.0, 9.0] {
            s.update_max_min(yaw(5), v, true);
        }
        let d = s.update_max_min(yaw(6), 0.0, true).unwrap();
        assert!((d - 6.0).abs() < 1e-4, "{d}");
    }

    /// Das Gedächtnis ist auf 24 Werte begrenzt: nach vielen Nullen zählt ein einzelner neuer Wert 1/24.
    #[test]
    fn gedaechtnis_hoechstens_24_werte() {
        let mut s = CircleStats::default();
        for _ in 0..100 {
            s.update_max_min(yaw(2), 0.0, true);
        }
        // zweiter Sektor mit 0 als Bezug
        s.update_max_min(yaw(3), 0.0, true);
        let d = s.update_max_min(yaw(2), 24.0, true).unwrap();
        assert!((d - 1.0).abs() < 1e-3, "ein Ausreißer zählt 1/24: {d}");
        // bei vollem Gedächtnis ist das Gewicht eines neuen Werts 1/24 (gleitender Mittelwert)
        let mut d = 0.0;
        for _ in 0..23 {
            d = s.update_max_min(yaw(2), 24.0, true).unwrap();
        }
        let erwartet = 24.0 * (1.0 - (23.0f32 / 24.0).powi(24));
        assert!((d - erwartet).abs() < 1e-2, "{d} statt {erwartet}");
    }

    /// Nicht endliche Eingaben vergiften die Sektoren nicht.
    #[test]
    fn nicht_endliche_werte_werden_ignoriert() {
        let mut s = CircleStats::default();
        s.update_max_min(yaw(0), 2.0, true);
        s.update_max_min(yaw(1), 0.0, true);
        s.update_max_min(yaw(0), f32::NAN, true);
        s.update_max_min(f32::NAN, 5.0, true);
        s.update_max_min(f32::INFINITY, 5.0, true);
        let d = s.update_max_min(yaw(1), 0.0, true).unwrap();
        assert!(d.is_finite() && (d - 2.0).abs() < 1e-4, "{d}");
    }

    /// Der Kreisdurchmesser: nach 24 Werten der Mittelwert, ein NaN darf die Summe nicht dauerhaft zerstören.
    #[test]
    fn durchmesser_mittelwert_und_nan() {
        let mut s = CircleStats::default();
        for _ in 0..30 {
            s.update_diameter(Some(100.0), true);
        }
        s.update_diameter(Some(f32::NAN), true);
        let mut d = None;
        for _ in 0..30 {
            d = s.update_diameter(Some(100.0), true);
        }
        assert_eq!(d, Some(100.0));
    }
}

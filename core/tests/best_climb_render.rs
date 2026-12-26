//! Zeichnet die Ansicht „Best Climb“ ohne Gerät in einen Bildspeicher.
//!
//! Die Prüfungen laufen immer. Bilder werden nur geschrieben, wenn die Umgebungsvariable
//! `BC_BILDER` ein Verzeichnis nennt (rohe RGB-Dateien 480×480, drei Byte je Bildpunkt).

#![allow(clippy::field_reassign_with_default)]

use corelib::best_climb::*;
use corelib::{draw_advice, draw_compact, Colors, CoreError, Look};
use embedded_graphics::{pixelcolor::Rgb888, prelude::*, primitives::Rectangle};
use u8g2_fonts::{fonts, FontRenderer};

const W: usize = 480;

struct Fb {
    px: Vec<Colors>,
    /// einzeln gesetzte Bildpunkte
    puts: usize,
    /// Läufe (`fill_solid`) und die Bildpunkte darin
    runs: usize,
    run_px: usize,
}

impl Fb {
    fn new() -> Self {
        Fb {
            px: vec![Colors::Black; W * W],
            puts: 0,
            runs: 0,
            run_px: 0,
        }
    }
    fn lit(&self, x: usize, y: usize) -> bool {
        self.px[y * W + x] != Colors::Black
    }
    fn save(&self, name: &str) {
        if let Ok(dir) = std::env::var("BC_BILDER") {
            let mut raw = Vec::with_capacity(W * W * 3);
            for c in &self.px {
                let rgb = Rgb888::from(*c);
                raw.extend_from_slice(&[rgb.r(), rgb.g(), rgb.b()]);
            }
            std::fs::write(format!("{dir}/{name}.rgb"), raw).unwrap();
        }
    }
}

impl OriginDimensions for Fb {
    fn size(&self) -> Size {
        Size::new(W as u32, W as u32)
    }
}

impl DrawTarget for Fb {
    type Color = Colors;
    type Error = CoreError;
    // Löschen ist auf dem Gerät ein schnelles Füllen und zählt nicht zum Zeichenaufwand
    fn clear(&mut self, color: Colors) -> Result<(), CoreError> {
        self.px.fill(color);
        Ok(())
    }
    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), CoreError>
    where
        I: IntoIterator<Item = Pixel<Colors>>,
    {
        for Pixel(p, c) in pixels {
            if p.x >= 0 && p.y >= 0 && (p.x as usize) < W && (p.y as usize) < W {
                self.px[p.y as usize * W + p.x as usize] = c;
                self.puts += 1;
            }
        }
        Ok(())
    }
    // Auf den Geräten ein Speicherfüllen je Zeile
    fn fill_solid(&mut self, area: &Rectangle, color: Colors) -> Result<(), CoreError> {
        let area = area.intersection(&self.bounding_box());
        for p in area.points() {
            self.px[p.y as usize * W + p.x as usize] = color;
        }
        self.runs += area.size.height as usize;
        self.run_px += (area.size.width * area.size.height) as usize;
        Ok(())
    }
}

// Hauptzahl wie auf dem Gerät mit 480er Display: dessen große Schrift
const MAIN: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub30_tf>();
const VALUE: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub20_tr>();
const LABEL: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub11_tr>();

fn render(adv: &Advice) -> Fb {
    render_with(adv, true)
}

fn render_with(adv: &Advice, shading: bool) -> Fb {
    let mut fb = Fb::new();
    let look = Look {
        main: &MAIN,
        value: &VALUE,
        label: &LABEL,
        shading,
    };
    draw_advice(&mut fb, adv, &look, W as u32).unwrap();
    fb
}

const POLAR: CirclePolar = CirclePolar {
    v_ms: 22.5,
    s_min: 0.65,
    a: 0.0011,
    v_stall: 19.0,
};
const W0: f32 = 3.0;
const R: f32 = 110.0;

/// Empfehlung für einen Kreis mit Querneigung `bank_deg` (rechts positiv), Nase nach Norden.
/// `off` ist die Lage des Kerns relativ zur Kreismitte: rechts, voraus in m.
fn scene(bank_deg: f32, tas: f32, off: (f32, f32), r_known: bool, confidence: f32) -> Advice {
    let roll = bank_deg * DEG;
    let radius = circle_radius(roll, tas);
    let centre = if roll > 0.0 { radius } else { -radius };
    let msg = ThermalMsg {
        w0: W0,
        r: R,
        confidence,
        valid: true,
        circling: true,
        r_known,
        polar_from_display: true,
        counter: 1,
        core_east: centre + off.0,
        core_north: off.1,
    };
    let mut rx = ThermalRx::default();
    rx.receive(msg, 100);
    advise(
        &rx,
        101,
        Some(&POLAR),
        &FlightState {
            roll,
            heading: 0.0,
            tas,
        },
    )
}

fn opt_bank_deg() -> f32 {
    // Bewertet wird mit der gedämpften Glocke
    optimum(&POLAR, 0.85 * W0, 1.15 * R).bank / DEG
}

fn scenes() -> Vec<(&'static str, Advice)> {
    let b = opt_bank_deg();
    let v = 26.0;
    let silent = Advice::default();
    let mut straight = scene(b, v, (0.0, 0.0), true, 0.9);
    straight.status = Status::NotCircling;
    let mut no_polar = Advice::default();
    no_polar.status = Status::NoPolar;
    vec![
        ("01_zentriert_optimal", scene(b, v, (0.0, 0.0), true, 0.9)),
        ("02_zu_flach", scene(24.0, v, (0.0, 0.0), true, 0.9)),
        ("03_zu_steil", scene(56.0, 29.0, (0.0, 0.0), true, 0.9)),
        ("04_kern_links", scene(b, v, (-60.0, 0.0), true, 0.9)),
        ("05_kern_rechts", scene(b, v, (60.0, 0.0), true, 0.9)),
        ("06_kern_vorne", scene(b, v, (-70.0, 70.0), true, 0.9)),
        (
            "07_linkskreis_kern_hinten",
            scene(-b, v, (30.0, -50.0), true, 0.9),
        ),
        ("08_radius_unbekannt", scene(b, v, (45.0, 35.0), false, 0.6)),
        ("09_wenig_konfidenz", scene(b, v, (45.0, 35.0), true, 0.2)),
        ("10_sensor_stumm", silent),
        ("11_kein_kreisflug", straight),
        ("12_zu_langsam", scene(50.0, 23.5, (0.0, 30.0), true, 0.9)),
        ("13_polare_fehlt", no_polar),
    ]
}

#[test]
fn bilderreihe() {
    for (name, adv) in scenes() {
        // ohne Schattierung (Stufenregler aus): flache Flächen, weniger Läufe
        let flat = render_with(&adv, false);
        flat.save(&format!("flach_{name}"));
        println!(
            "Flach {name}: {} Bildpunkte einzeln, {} Läufe mit {} Bildpunkten",
            flat.puts, flat.runs, flat.run_px
        );
        assert!(flat.puts < 9_000 && flat.runs < 3_000, "{name} flach");
        let fb = render(&adv);
        fb.save(&format!("band_{name}"));
        // Rundes Display: außerhalb des Kreises bleibt alles schwarz
        for y in 0..W {
            for x in 0..W {
                let (dx, dy) = (x as f32 - 240.0, y as f32 - 240.0);
                assert!(
                    !fb.lit(x, y) || dx * dx + dy * dy < 240.0 * 240.0,
                    "{name}: Bildpunkt {x},{y} außerhalb des Runds"
                );
            }
        }
        // Aufwandsgrenze: so viele einzelne Bildpunkte und Läufe setzt ein Bild höchstens.
        // Vor dem Umbau auf Läufe waren es 32 202 bis 41 875 einzelne Bildpunkte.
        assert!(fb.puts < 9_000, "{name}: {} Bildpunkte", fb.puts);
        assert!(fb.runs < 6_000, "{name}: {} Läufe", fb.runs);
        // Flächen gehen als Läufe hinaus, nicht Punkt für Punkt
        assert!(
            fb.run_px > 4 * fb.puts,
            "{name}: {} / {}",
            fb.run_px,
            fb.puts
        );
        println!(
            "Band {name}: {} Bildpunkte einzeln, {} Läufe mit {} Bildpunkten",
            fb.puts, fb.runs, fb.run_px
        );
    }
}

#[test]
fn szenen_haben_den_gemeinten_zustand() {
    let s = scenes();
    let get = |n: &str| s.iter().find(|(name, _)| name.contains(n)).unwrap().1;
    assert_eq!(get("optimal").level, Level::Green);
    assert_ne!(get("zu_flach").level, Level::Green);
    assert_ne!(get("zu_steil").level, Level::Green);
    assert!(get("kern_links").shift_right < -50.0);
    assert!(get("kern_rechts").shift_right > 50.0);
    assert!(get("kern_vorne").shift_ahead > 50.0);
    assert!(!get("linkskreis").turn_right);
    assert_eq!(get("unbekannt").level, Level::Unknown);
    assert_eq!(get("konfidenz").status, Status::Searching);
    assert_eq!(get("stumm").status, Status::NoData);
    assert!(get("langsam").stall_warning);
}

/// Der Kern rechts muss rechts gezeichnet werden: das Bild der gespiegelten Lage ist das
/// Spiegelbild. Geprüft wird oberhalb der Zahlen, denn Ziffern spiegeln nicht.
#[test]
fn spiegelbild() {
    let b = opt_bank_deg();
    let right = render(&scene(b, 26.0, (55.0, 40.0), true, 0.9));
    let left = render(&scene(-b, 26.0, (-55.0, 40.0), true, 0.9));
    let (mut differ, mut lit_right, mut lit_left) = (0, 0, 0);
    // Fenster der Draufsicht (Mitte 240/212, Halbmesser 58): dort stehen keine Ziffern
    for y in 150..290 {
        for x in 150..=330 {
            if right.lit(x, y) != left.lit(W - x, y) {
                differ += 1;
            }
            if right.lit(x, y) {
                if x > 240 {
                    lit_right += 1;
                } else {
                    lit_left += 1;
                }
            }
        }
    }
    assert!(differ < 40, "{differ} Bildpunkte nicht gespiegelt");
    // Flugzeug links auf dem Kreis, Kern rechts: rechts liegt deutlich mehr
    assert!(lit_right > lit_left + 200, "{lit_right} / {lit_left}");
    // Zeiger und Soll-Zone liegen auf der Seite des Kreises: farbige Bildpunkte im Band
    let colored = |fb: &Fb, x0: usize| {
        let mut n = 0;
        for y in 0..150 {
            for x in x0..x0 + 240 {
                let rgb = Rgb888::from(fb.px[y * W + x]);
                n += (rgb.r() != rgb.g() || rgb.g() != rgb.b()) as usize;
            }
        }
        n
    };
    assert!(colored(&right, 240) > 100 && colored(&right, 0) == 0);
    assert!(colored(&left, 0) > 100 && colored(&left, 240) == 0);
}

/// Lage eines Bildpunkts zur Skalenmitte: Abstand und Winkel ab oben (rechts positiv), in Grad
fn polar(x: usize, y: usize) -> (f32, f32) {
    let (dx, dy) = (x as f32 - 240.0, y as f32 - 240.0);
    ((dx * dx + dy * dy).sqrt(), dx.atan2(-dy).to_degrees())
}

/// Das Band wird ohne Winkelfunktion je Bildpunkt und in Läufen gezeichnet. Gegen die
/// Beschreibung geprüft: Mitte 240/240, innen 179, außen 233, von −65° bis +65°, runde Enden.
#[test]
fn band_geometrie() {
    let mut adv = Advice::default();
    adv.status = Status::NoData;
    // Helligkeit der Stufen quer über das Band
    let level = |c: Colors| match c {
        Colors::Silver => 1,
        Colors::LightGray => 2,
        Colors::Gainsboro => 3,
        Colors::WhiteSmoke => 4,
        Colors::White => 5,
        _ => 0,
    };
    for shading in [false, true] {
        let fb = render_with(&adv, shading);
        let (mut inside, mut beyond, mut shadow, mut rim) = (0, 0, 0, 0);
        for y in 0..W {
            for x in 0..W {
                let (rho, ang) = polar(x, y);
                let c = fb.px[y * W + x];
                // Streifen am Innenrand: frei von Ziffern und Teilstrichen
                if (180.5..=188.0).contains(&rho) && ang.abs() < 64.5 {
                    if shading {
                        assert!(level(c) > 0 && level(c) < 5, "{x}/{y}: {c:?} im Schatten");
                        shadow += usize::from(rho < 181.5 && c == Colors::Silver);
                    } else {
                        assert!(c == Colors::White, "{x}/{y}: {c:?} im Band");
                    }
                    inside += 1;
                }
                // Bandmitte zwischen den Ziffern: immer weiß, dort stehen die Zahlen
                if (196.0..=226.0).contains(&rho) && (17.0..=23.0).contains(&ang.abs()) {
                    assert!(c == Colors::White, "{x}/{y}: {c:?} in der Bandmitte");
                }
                // Außenrand zwischen den Teilstrichen (die stehen alle 15°)
                let between = ((ang.abs() + 7.5) % 15.0 - 7.5).abs() > 3.0;
                if (222.0..=231.5).contains(&rho) && ang.abs() < 64.5 && between {
                    if shading {
                        assert!(level(c) >= 3, "{x}/{y}: {c:?} am Außenrand");
                        rim += usize::from(rho > 231.0 && c == Colors::Gainsboro);
                    } else {
                        assert!(c == Colors::White, "{x}/{y}: {c:?} am Außenrand");
                    }
                }
                // innerhalb und außerhalb des Bands sowie hinter den runden Enden: schwarz
                let ring = (170.0..=239.0).contains(&rho);
                if ring && (!(177.5..=234.5).contains(&rho) || ang.abs() > 74.0) {
                    assert!(c == Colors::Black, "{x}/{y}: {c:?} neben dem Band");
                    beyond += 1;
                }
            }
        }
        assert!(inside > 2_500 && beyond > 10_000, "{inside} / {beyond}");
        if shading {
            // Schatten innen und Kante außen sind wirklich da
            assert!(shadow > 150 && rim > 100, "{shadow} / {rim}");
            // von innen zur Bandmitte wird es nie dunkler
            let a = 20.0f32.to_radians();
            let mut last = 0;
            for rho in 181..=200 {
                let x = (240.0 + rho as f32 * a.sin()) as usize;
                let y = (240.0 - rho as f32 * a.cos()) as usize;
                let l = level(fb.px[y * W + x]);
                assert!(l >= last && l > 0, "Stufe bei {rho}: {l} nach {last}");
                last = l;
            }
            assert_eq!(last, 5);
        }
        // Runde Enden: Mitte der Kappe bei ±65° ist weiß, auch 20 Bildpunkte dahinter
        for sgn in [-1.0f32, 1.0] {
            for back in [0.0f32, 20.0] {
                let a = (65.0f32 * sgn).to_radians();
                let x = 240.0 + 206.0 * a.sin() + sgn * back * a.cos();
                let y = 240.0 - 206.0 * a.cos() + back * a.sin().abs();
                let c = fb.px[y as usize * W + x as usize];
                assert!(c == Colors::White, "Kappe {sgn} {back}: {c:?}");
            }
        }
    }
}

/// Die Schattierung ist ein Stufenregler: aus heißt flache Flächen, an bringt die Lichtseite am
/// Kernpfeil, die Schattenseite am Zeiger und den Hof um den Zielkreis. Die Aussage des Bilds
/// (Zahlen, Lage von Kern und Flugzeug) hängt nicht davon ab.
#[test]
fn schattierung_ist_nur_optik() {
    let all = scenes();
    let (_, adv) = all.iter().find(|(n, _)| *n == "04_kern_links").unwrap();
    let (flat, lit) = (render_with(adv, false), render_with(adv, true));
    let count = |fb: &Fb, c: Colors, y0: usize, y1: usize| {
        (y0 * W..y1 * W).filter(|i| fb.px[*i] == c).count()
    };
    // Lichtseite des Pfeils (Draufsicht liegt zwischen den Zeilen 140 und 300)
    let (a, b) = (
        count(&flat, Colors::LightSkyBlue, 140, 300),
        count(&lit, Colors::LightSkyBlue, 140, 300),
    );
    assert!(b > a + 40, "Lichtseite Pfeil: {a} -> {b}");
    // Hof um den Zielkreis: dunkles Grau kommt dazu
    let (a, b) = (
        count(&flat, Colors::DimGray, 140, 300),
        count(&lit, Colors::DimGray, 140, 300),
    );
    assert!(b > a + 300, "Hof: {a} -> {b}");
    // Unterhalb der Draufsicht (Zahlen und Beschriftung) sind beide Bilder gleich
    assert!(
        flat.px[310 * W..] == lit.px[310 * W..],
        "Textbereich verschieden"
    );
    // Die Dienstfarben des Pfeils bleiben
    for c in [Colors::DodgerBlue, Colors::White] {
        assert!(count(&lit, c, 140, 300) > 100, "{c:?} fehlt");
    }
}

/// Die Skala gilt nach beiden Seiten: L und R stehen an der Nullmarke, im Kreisflug ist die
/// abgewandte Seite grau. Die Soll-Zone liegt als Streifen am Innenrand auf der Kreisseite.
#[test]
fn skala_links_rechts_und_soll_zone() {
    let gray = |fb: &Fb, right: bool| {
        let mut n = 0;
        for y in 0..240 {
            for x in 0..W {
                let (rho, ang) = polar(x, y);
                let band = (182.0..=230.0).contains(&rho) && ang.abs() > 3.0;
                n +=
                    (band && (ang > 0.0) == right && fb.px[y * W + x] == Colors::DarkGray) as usize;
            }
        }
        n
    };
    let right = render(&scene(40.0, 26.0, (0.0, 0.0), true, 0.9));
    let left = render(&scene(-40.0, 26.0, (0.0, 0.0), true, 0.9));
    // Die geglätteten Kanten der Teilstriche und der Marke ergeben einige graue Bildpunkte;
    // graue Ziffern und der graue Buchstabe sind mehrere hundert.
    assert!(gray(&right, false) > 400 && gray(&right, true) < 60);
    assert!(gray(&left, true) > 400 && gray(&left, false) < 60);
    let mut none = Advice::default();
    none.status = Status::NotCircling;
    let idle = render(&none);
    assert!(gray(&idle, false) < 60 && gray(&idle, true) < 60);
    // Buchstaben: ohne Kreisflug stehen beide schwarz neben der Nullmarke
    let letter = |fb: &Fb, x0: usize| {
        let mut n = 0;
        for y in 20..62 {
            for x in x0..x0 + 34 {
                n += (fb.px[y * W + x] == Colors::Black) as usize;
            }
        }
        n
    };
    assert!(letter(&idle, 190) > 40 && letter(&idle, 256) > 40);
    assert!(letter(&right, 256) > 40 && letter(&right, 190) == 0);

    // Soll-Zone: farbig nur im Streifen am Innenrand und nur zwischen den Grenzen
    let adv = scene(40.0, 26.0, (0.0, 0.0), true, 0.9);
    let (lo, hi) = (adv.band_lo.to_degrees(), adv.band_hi.to_degrees());
    assert!(hi > lo + 2.0);
    let mut n = 0;
    for y in 0..240 {
        for x in 0..W {
            let (rho, ang) = polar(x, y);
            let rgb = Rgb888::from(right.px[y * W + x]);
            let colored = rgb.r() != rgb.g() || rgb.g() != rgb.b();
            if colored && rho > 178.0 {
                assert!(
                    (179.5..=193.5).contains(&rho) && ang > lo - 1.0 && ang < hi + 1.0,
                    "{x}/{y}: Farbe bei {rho} / {ang}°, Zone {lo}°–{hi}°"
                );
                n += 1;
            }
        }
    }
    assert!(n > 150, "{n}");
}

/// Ohne gültige Daten darf keine Zahl durchsickern, auch wenn im Datensatz welche stehen.
#[test]
fn ohne_daten_keine_zahl() {
    let mut leak = scene(40.0, 26.0, (60.0, 30.0), true, 0.9);
    for status in [
        Status::NoData,
        Status::NotCircling,
        Status::Searching,
        Status::NoPolar,
    ] {
        leak.status = status;
        let mut clean = Advice::default();
        clean.status = status;
        clean.confidence = leak.confidence;
        let (a, b) = (render(&leak), render(&clean));
        assert!(
            a.px == b.px,
            "{status:?}: Bild hängt von ungültigen Zahlen ab"
        );
        // und es steht überhaupt etwas da (Fragezeichen und Grund)
        assert!(a.px.iter().filter(|c| **c != Colors::Black).count() > 1500);
    }
    // Die drei Zustände sind unterscheidbar
    let img = |s| {
        let mut adv = Advice::default();
        adv.status = s;
        render(&adv).px
    };
    assert!(img(Status::NoData) != img(Status::NotCircling));
    assert!(img(Status::NotCircling) != img(Status::Searching));
    assert!(img(Status::Searching) != img(Status::NoPolar));
    assert!(img(Status::NoData) != img(Status::NoPolar));
}

/// Unbekannter Aufwindradius: Richtung ja, aber Soll-Querneigung, Verlust und Band nicht.
#[test]
fn radius_unbekannt_ohne_band_und_ampel() {
    let known = render(&scene(40.0, 26.0, (45.0, 35.0), true, 0.9));
    let unknown = render(&scene(40.0, 26.0, (45.0, 35.0), false, 0.9));
    let colored = |fb: &Fb| {
        fb.px
            .iter()
            .filter(|c| {
                let rgb = Rgb888::from(**c);
                // Ampelfarben; das Blau des Kernpfeils zählt nicht
                (rgb.r() != rgb.g() || rgb.g() != rgb.b()) && rgb.b() <= rgb.r()
            })
            .count()
    };
    assert!(colored(&known) > 100);
    assert_eq!(colored(&unknown), 0);
    // Die nur angenommenen Zahlen dürfen das Bild nicht beeinflussen
    let mut other = scene(40.0, 26.0, (45.0, 35.0), false, 0.9);
    other.bank_opt = 20.0 * DEG;
    other.band_lo = 15.0 * DEG;
    other.band_hi = 25.0 * DEG;
    other.loss = 1.7;
    assert!(render(&other).px == unknown.px);
    other.r_known = true;
    assert!(render(&other).px != known.px);
}

/// Rechtskreis: die Kreismitte liegt rechts, das Flugzeug sitzt also links auf dem Kreis.
#[test]
fn flugzeug_auf_der_richtigen_kreisseite() {
    let count = |fb: &Fb, x0: usize| {
        let mut n = 0;
        for y in 206..=212 {
            for x in x0 - 20..=x0 + 20 {
                n += fb.lit(x, y) as usize;
            }
        }
        n
    };
    let right = render(&scene(40.0, 26.0, (0.0, 0.0), true, 0.9));
    let left = render(&scene(-40.0, 26.0, (0.0, 0.0), true, 0.9));
    // Kreis: Mitte 240/212, Halbmesser 58. Die Tragfläche ist gut 50 Bildpunkte breit.
    assert!(count(&right, 174) > 80 && count(&right, 306) < 40);
    assert!(count(&left, 306) > 80 && count(&left, 174) < 40);
}

#[test]
fn unsinnige_zahlen_zeichnen_ohne_absturz() {
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e30, -1e30] {
        let mut adv = scene(40.0, 26.0, (45.0, 35.0), true, 0.9);
        adv.shift_m = bad;
        adv.shift_bearing = bad;
        adv.bank = bad;
        adv.bank_opt = bad;
        adv.band_lo = bad;
        adv.band_hi = bad;
        adv.radius = bad;
        adv.r_thermal = bad;
        adv.loss = bad;
        adv.confidence = bad;
        for status in [Status::Ok, Status::Searching] {
            adv.status = status;
            let fb = render(&adv);
            assert!(fb.puts + fb.run_px < 400_000);
        }
    }
}

/// Bildfolge: ein Rechtskreis neben dem Kern, nach acht Sekunden verlagert der Pilot.
#[test]
fn bildfolge() {
    let (tas, bank) = (26.0f32, 40.0 * DEG);
    let radius = circle_radius(bank, tas);
    let omega = tas / radius;
    let core = (0.0f32, 0.0f32);
    let mut last_shift = f32::MAX;
    for i in 0..110 {
        let t = i as f32 * 0.2;
        let k = ((t - 8.0) / 6.0).clamp(0.0, 1.0);
        let centre = (-75.0 * (1.0 - k), 45.0 * (1.0 - k));
        let psi = omega * t;
        let pos = (centre.0 - radius * psi.cos(), centre.1 + radius * psi.sin());
        let msg = ThermalMsg {
            w0: W0,
            r: R,
            confidence: 0.9,
            valid: true,
            circling: true,
            r_known: true,
            polar_from_display: true,
            counter: (i % 16) as u8,
            core_east: core.0 - pos.0,
            core_north: core.1 - pos.1,
        };
        let mut rx = ThermalRx::default();
        rx.receive(msg, i);
        let adv = advise(
            &rx,
            i,
            Some(&POLAR),
            &FlightState {
                roll: bank,
                heading: psi,
                tas,
            },
        );
        assert_eq!(adv.status, Status::Ok);
        // Die Verlagerung hängt nur von der Kreismitte ab, nicht davon, wo auf dem Kreis man ist
        let expect = (centre.0 * centre.0 + centre.1 * centre.1).sqrt();
        assert!(
            (adv.shift_m - expect).abs() < 1.5,
            "t={t}: {} / {expect}",
            adv.shift_m
        );
        assert!(adv.shift_m <= last_shift + 1.5);
        last_shift = adv.shift_m;
        render(&adv).save(&format!("folge_{i:03}"));
    }
}

/// Kleine Displays (240 und 227 Bildpunkte breit) mit ihren Geräteschriften:
/// alle Szenen zeichnen fehlerfrei und bleiben im Quadrat `width × width`.
#[test]
fn kleine_displays() {
    const BIG_V1: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub20_tf>();
    // wie auf den Geräten mit kleinem Display: deren große und kleine Schrift
    const VALUE: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB14_tf>();
    const LABEL: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB08_tr>();
    for width in [240usize, 227] {
        for (name, adv) in scenes() {
            let mut fb = Fb::new();
            let look = Look {
                main: &BIG_V1,
                value: &VALUE,
                label: &LABEL,
                shading: true,
            };
            draw_advice(&mut fb, &adv, &look, width as u32).unwrap();
            for y in 0..W {
                for x in 0..W {
                    assert!(
                        !fb.lit(x, y) || (x < width && y < width),
                        "{name} {width}: {x}/{y}"
                    );
                }
            }
            assert!(
                fb.puts > 500 && fb.puts < 6_000 && fb.runs < 1_500,
                "{name} {width}: {}",
                fb.puts
            );
            if width == 240 {
                fb.save(&format!("klein_{name}"));
            }
        }
    }
}

/// Die große Zahl unten ist der Abstand zum Kern und heißt immer „KERN“. Die Warnung „FAHRT“
/// (zu langsam) steht als eigene Marke darüber und verändert den Zahlenblock nicht – sonst liest
/// man „FAHRT 30 m“. Geprüft für das große Display und die beiden kleinen.
#[test]
fn fahrt_marke_getrennt_vom_kernabstand() {
    const BIG_V1: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub20_tf>();
    const VALUE_S: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB14_tf>();
    const LABEL_S: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB08_tr>();
    let slow = scenes().remove(11).1;
    assert!(slow.stall_warning && slow.status == Status::Ok);
    let mut calm = slow;
    calm.stall_warning = false;
    calm.shift_now = false;
    for width in [480usize, 240, 227] {
        let look = if width == 480 {
            Look {
                main: &MAIN,
                value: &VALUE,
                label: &LABEL,
                shading: true,
            }
        } else {
            Look {
                main: &BIG_V1,
                value: &VALUE_S,
                label: &LABEL_S,
                shading: true,
            }
        };
        let (mut fs, mut fc) = (Fb::new(), Fb::new());
        draw_advice(&mut fs, &slow, &look, width as u32).unwrap();
        draw_advice(&mut fc, &calm, &look, width as u32).unwrap();
        let u = width as f32 / 480.0;
        let label_h = look.label.get_ascent() as f32;
        // Zahlenblock: von der Oberkante der Beschriftung „KERN“ bis zum unteren Bildrand
        let block = (436.0 * u - look.main.get_ascent() as f32 - 10.0 * u - label_h) as usize - 1;
        // darüber, unter der Draufsicht: der Platz der Marke
        let free = (336.0 * u - label_h - 4.0 * u) as usize;
        for y in block..width {
            for x in 0..width {
                assert!(
                    fs.px[y * W + x] == fc.px[y * W + x],
                    "{width}: Warnung ändert den Zahlenblock bei {x}/{y}"
                );
            }
        }
        let mid = |x: usize| (x as f32 - 240.0 * u).abs();
        let (mut n, mut lowest) = (0, 0);
        for y in free..block {
            for x in 0..width {
                let red = fs.px[y * W + x] == Colors::OrangeRed;
                if red && mid(x) < 70.0 * u {
                    assert!(mid(x) < 60.0 * u, "{width}: Marke zu breit");
                    n += 1;
                    lowest = y;
                }
                if mid(x) < 70.0 * u {
                    assert!(
                        fc.px[y * W + x] != Colors::OrangeRed,
                        "{width}: Marke ohne Warnung"
                    );
                }
            }
        }
        assert!(n > 40, "{width}: Marke FAHRT fehlt ({n})");
        assert!(
            (block - lowest) as f32 >= 10.0 * u,
            "{width}: Marke klebt am Zahlenblock ({lowest}/{block})"
        );
        if width != 227 {
            fs.save(&format!("fahrt_marke_{width}"));
        }
    }
}

/// Eigene Seite: die Tendenz steht als Form links neben dem Kernabstand, frei und nur bei
/// belastbarem Abstand mit Kernpfeil. Verglichen wird nur hell/dunkel.
#[test]
fn tendenz_neben_dem_kernabstand() {
    let all = scenes();
    let lit = |adv: &Advice| -> Vec<bool> {
        render(adv).px.iter().map(|c| *c != Colors::Black).collect()
    };
    let mut probes = 0;
    for (name, base) in &all {
        let none = lit(base);
        let shown = base.status == Status::Ok && base.has_shift && base.r_known;
        let mut marks = Vec::new();
        for trend in [Trend::Closer, Trend::Farther] {
            let with = lit(&Advice { trend, ..*base });
            let mark: Vec<bool> = with.iter().zip(&none).map(|(a, b)| a != b).collect();
            let n = mark.iter().filter(|b| **b).count();
            if !shown {
                assert_eq!(n, 0, "{name} {trend:?}: Marke ohne Grund");
                continue;
            }
            assert!((60..400).contains(&n), "{name} {trend:?}: {n} Bildpunkte");
            for (i, _) in mark.iter().enumerate().filter(|(_, b)| **b) {
                assert!(!none[i], "{name} {trend:?}: überdeckt");
                for d in 1..=4 {
                    for j in [i - d, i + d, i - d * W, i + d * W] {
                        assert!(
                            mark[j] || !none[j],
                            "{name} {trend:?}: berührt die Umgebung"
                        );
                    }
                }
            }
            marks.push(mark);
        }
        if shown {
            probes += 1;
            let diff = marks[0]
                .iter()
                .zip(&marks[1])
                .filter(|(a, b)| a != b)
                .count();
            assert!(
                diff >= 40,
                "{name}: Formen unterscheiden sich nur in {diff}"
            );
        }
    }
    assert!(probes >= 4, "nur {probes} Szenen mit Kernpfeil");
    for (tag, trend) in [("naeher", Trend::Closer), ("weiter", Trend::Farther)] {
        let (_, base) = all.iter().find(|(n, _)| n.starts_with("06")).unwrap();
        render(&Advice { trend, ..*base }).save(&format!("tendenz_{tag}"));
    }
}

/// Wiedergabe aufgezeichneter Sensor-Frames (1 Hz): `BC_ECHTFLUG` nennt eine CSV-Datei mit den
/// Spalten `t_s,yaw_rad,roll_rad,tas_ms,…,can` (letzte Spalte: die 8 Byte des Frames 0x12c als
/// Hex). Ohne die Variable tut der Test nichts. Geprüft wird, dass jede Zeile gezeichnet werden
/// kann und nur endliche Zahlen entstehen; Bilder gehen nach `BC_BILDER` (ein Bild je Zeile,
/// 0,7 MB – nur für kurze Auszüge setzen). `BC_ECHT_SPRUNG_MAX` nennt, wie oft der gezeigte
/// Kernabstand von einer Sekunde zur nächsten um mehr als 50 m springen darf. `BC_ECHT_REIHE`
/// nennt eine Datei für die Zeitreihe (Abstand vor und nach der Mittelung des Kreisradius).
#[test]
fn echtflug_wiedergabe() {
    let Ok(path) = std::env::var("BC_ECHTFLUG") else {
        return;
    };
    let text = std::fs::read_to_string(&path).expect("Datei lesbar");
    // Polare: ohne Angabe die des Tests; `BC_ECHT_MUSTER` nennt ein Muster des Polarenspeichers,
    // dazu Pilotenmasse `BC_ECHT_PILOT_KG` (sonst 90) und Luftdichte `BC_ECHT_DICHTE` (sonst 1,1)
    let env_num = |name: &str, default: f32| {
        std::env::var(name).map_or(default, |v| v.parse().expect("Zahl"))
    };
    let (polar, polar_name) = match std::env::var("BC_ECHT_MUSTER") {
        Ok(name) => {
            use corelib::flight_physics::polar_store::POLARS;
            use corelib::*;
            let basic = *POLARS.iter().find(|p| p.name == name).expect("Muster");
            let mut gd = GliderData::from_basic_glider_data(basic);
            gd.pilot_weight = env_num("BC_ECHT_PILOT_KG", 90.0).kg();
            let mut polar = Polar::default();
            polar.recalc_glider(&gd);
            polar.recalc(&gd, Density::from_kg_m3(env_num("BC_ECHT_DICHTE", 1.1)));
            let cp = polar.circle_polar().expect("Polare plausibel");
            println!("Polare {name}: {cp:?}");
            (cp, name)
        }
        Err(_) => (POLAR, "LS-3-Polare des Tests".to_string()),
    };
    let mut rx = ThermalRx::default();
    let mut counts = std::collections::BTreeMap::new();
    // Kennzahlen der Anzeige: Sprünge von Sekunde zu Sekunde und Wechsel der Ampel
    let mut prev = Advice::default();
    let mut prev_t = -10.0f32;
    let (mut ok_s, mut shift_s, mut now_s, mut warn_s) = (0u32, 0u32, 0u32, 0u32);
    let (mut jump_shift, mut jump_bank, mut level_changes) = (0u32, 0u32, 0u32);
    let (mut now_changes, mut trend_changes, mut arrow_changes) = (0u32, 0u32, 0u32);
    let mut levels = [0u32; 4];
    // Verteilungen im Zustand Ok: Verlust gesamt / durch Querneigung / durch Versatz, Versatz,
    // Querneigung ist − soll (Grad), Fahrt, Aufwind im Kern, Radius des Aufwinds
    let mut dist: [Vec<f32>; 8] = Default::default();
    let mut series = String::from(
        "t_s,ok,roh_m,gezeigt_m,radius_m,radius_mittel_m,roll_grad,verlust,stufe_roh,stufe,\
         verlust_qn,verlust_versatz,fahrt\n",
    );
    for (i, line) in text.lines().skip(1).enumerate() {
        let col: Vec<&str> = line.split(',').collect();
        let num = |k: usize| col[k].parse::<f32>().expect("Zahl");
        let hex = col[col.len() - 1];
        let frame: Vec<u8> = (0..8)
            .map(|k| u8::from_str_radix(&hex[2 * k..2 * k + 2], 16).expect("Hex"))
            .collect();
        // Zeit in 100-ms-Takten wie im Gerät
        let tick = (num(0) * 10.0) as u32 + 1000;
        rx.receive(ThermalMsg::decode(&frame).expect("Frame"), tick);
        let mut adv = advise(
            &rx,
            tick,
            Some(&polar),
            &FlightState {
                heading: num(1),
                roll: num(2),
                tas: num(3),
            },
        );
        // Schaltabstände wie im Gerät
        let raw_shift = adv.shift_m;
        let raw_level = adv.level;
        settle(&prev, &mut adv);
        series.push_str(&format!(
            "{},{},{:.1},{:.1},{:.1},{:.1},{:.1},{:.3},{},{},{:.3},{:.3},{}\n",
            num(0),
            (adv.status == Status::Ok) as u8,
            raw_shift,
            adv.shift_m,
            adv.radius,
            adv.radius_shift,
            num(2) / DEG,
            adv.loss,
            raw_level as u8,
            adv.level as u8,
            adv.loss_bank,
            adv.loss_shift,
            adv.stall_warning as u8
        ));
        let follows = num(0) - prev_t <= 1.5 && prev.status == Status::Ok;
        if adv.status == Status::Ok {
            ok_s += 1;
            shift_s += adv.has_shift as u32;
            now_s += adv.shift_now as u32;
            levels[adv.level as usize] += 1;
            for (d, v) in dist.iter_mut().zip([
                adv.loss,
                adv.loss_bank,
                adv.loss_shift,
                adv.shift_m,
                (adv.bank.abs() - adv.bank_opt) / DEG,
                num(3),
                adv.w0,
                adv.r_thermal,
            ]) {
                d.push(v);
            }
            if follows {
                jump_shift += ((adv.shift_m - prev.shift_m).abs() > 50.0) as u32;
                jump_bank += ((adv.bank_opt_deg - prev.bank_opt_deg).abs() > 10) as u32;
                level_changes += (adv.level != prev.level) as u32;
                now_changes += (adv.shift_now != prev.shift_now) as u32;
                trend_changes += (adv.trend != prev.trend) as u32;
                arrow_changes += (adv.has_shift != prev.has_shift) as u32;
            }
        }
        warn_s += adv.stall_warning as u32;
        prev = adv;
        prev_t = num(0);
        for v in [
            adv.shift_m,
            adv.shift_bearing,
            adv.bank,
            adv.loss,
            adv.radius,
        ] {
            assert!(v.is_finite(), "Zeile {i}: {adv:?}");
        }
        // `BC_ECHT_NUR_ZAHLEN` lässt das Zeichnen aus (nur die Kennzahlen, zehnmal schneller)
        if std::env::var("BC_ECHT_NUR_ZAHLEN").is_err() {
            let fb = render(&adv);
            fb.save(&format!("echt_{:05}", num(0) as u32));
        }
        let key = format!("{:?} r_known={}", adv.status, adv.r_known);
        *counts.entry(key).or_insert(0u32) += 1;
    }
    println!("Echtflug {path}: {counts:?}");
    println!(
        "Anzeige: Ok {ok_s} s, Kernpfeil {shift_s} s, AUFRICHTEN {now_s} s, FAHRT {warn_s} s \
         ({polar_name}); Ampel unbekannt/grün/gelb/rot {levels:?}; von Sekunde zu Sekunde: \
         Kernabstand springt über 50 m {jump_shift}, Soll-Querneigung über 10° {jump_bank}, \
         Ampelwechsel {level_changes}, AUFRICHTEN an/aus {now_changes}, Tendenz-Marke wechselt \
         {trend_changes}, Kernpfeil an/aus {arrow_changes}"
    );
    if let Ok(file) = std::env::var("BC_ECHT_REIHE") {
        std::fs::write(file, series).expect("Zeitreihe schreibbar");
    }
    // Obergrenze für Sprünge des Kernabstands, wenn der Aufrufer eine nennt
    if let Ok(max) = std::env::var("BC_ECHT_SPRUNG_MAX") {
        let max: u32 = max.parse().expect("Zahl");
        assert!(
            jump_shift <= max,
            "Kernabstand springt {jump_shift}-mal über 50 m, erlaubt {max}"
        );
    }
    // Obergrenze für Wechsel der Ampelstufe, wenn der Aufrufer eine nennt
    if let Ok(max) = std::env::var("BC_ECHT_AMPEL_MAX") {
        let max: u32 = max.parse().expect("Zahl");
        assert!(
            level_changes <= max,
            "Ampel wechselt {level_changes}-mal, erlaubt {max}"
        );
    }
    if !dist[0].is_empty() {
        let names = [
            "Verlust m/s",
            "davon Querneigung",
            "davon Versatz",
            "Versatz m",
            "Querneigung ist-soll Grad",
            "Fahrt m/s",
            "Aufwind im Kern m/s",
            "Radius Aufwind m",
        ];
        for (name, d) in names.iter().zip(dist.iter_mut()) {
            d.sort_by(|a, b| a.total_cmp(b));
            let q = |p: usize| d[(d.len() - 1) * p / 100];
            println!(
                "  {name}: 10 % {:.2}, Median {:.2}, 90 % {:.2}",
                q(10),
                q(50),
                q(90)
            );
        }
    }
}

/// Die Warnung „FAHRT“ hängt nicht an einer Empfehlung: Sie steht auch bei „SUCHE KERN“ im
/// Bild, groß und in der kompakten Fassung. In den übrigen Zuständen ohne Empfehlung läuft
/// keine Prüfung; dort erscheint sie nie, auch wenn das Feld versehentlich gesetzt wäre.
#[test]
fn fahrt_marke_auch_bei_suche_kern() {
    let red = |fb: &Fb| fb.px.iter().filter(|c| **c == Colors::OrangeRed).count();
    let look = Look {
        main: &MAIN,
        value: &VALUE,
        label: &LABEL,
        shading: true,
    };
    let compact = |adv: &Advice| {
        let mut fb = Fb::new();
        draw_compact(&mut fb, adv, &look, Point::new(240, 240), 2.0).unwrap();
        fb
    };
    for status in [
        Status::Searching,
        Status::NoData,
        Status::NotCircling,
        Status::NoPolar,
    ] {
        let mut adv = Advice::default();
        adv.status = status;
        assert_eq!(red(&render(&adv)), 0, "{status:?} ohne Warnung rot");
        assert_eq!(
            red(&compact(&adv)),
            0,
            "{status:?} kompakt ohne Warnung rot"
        );
        adv.stall_warning = true;
        let (big, small) = (render(&adv), compact(&adv));
        if status == Status::Searching {
            assert!(red(&big) > 300, "groß: {} rote Punkte", red(&big));
            assert!(red(&small) > 150, "kompakt: {} rote Punkte", red(&small));
            big.save("suche_kern_fahrt");
            small.save("kompakt_suche_kern_fahrt");
            // der Grund steht weiter darunter
            let mut calm = adv;
            calm.stall_warning = false;
            let calm = render(&calm);
            let rows = (W * 3 / 5..W)
                .filter(|y| (0..W).any(|x| calm.lit(x, *y)))
                .count();
            assert!(rows > 8);
            for y in W * 3 / 5..W {
                for x in 0..W {
                    assert!(
                        big.px[y * W + x] == calm.px[y * W + x],
                        "Beschriftung {x}/{y}"
                    );
                }
            }
        } else {
            assert_eq!(red(&big), 0, "{status:?}");
            assert_eq!(red(&small), 0, "{status:?} kompakt");
        }
    }
}

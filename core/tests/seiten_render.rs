//! Zeichnet ganze Seiten (Vario, Best Climb) mit den Größen und Bildern des Geräts v2 in einen
//! Bildspeicher. Geprüft wird die Einbindung von Best Climb in die Vario-Seite.
//!
//! Bilder werden nur geschrieben, wenn die Umgebungsvariable `BC_BILDER` ein Verzeichnis nennt.

#![allow(clippy::field_reassign_with_default)]

use corelib::best_climb::*;
use corelib::*;

mod seiten;
use seiten::*;

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [2, 0, 0, 0],
};

#[allow(dead_code, unused_imports)]
#[rustfmt::skip]
#[path = "../../device/larus_frontend_v2/src/dev_const.rs"]
mod dev_const;
use dev_const::DEVICE_CONST;

const W: usize = 480;

/// Bildspeicher des Geräts v2
type Fb = Screen<480, 480>;

/// Modell im Kreisflug rechts mit 40° Querneigung, Steigen 2,2 m/s
fn circling_model() -> CoreModel {
    circling_model_of(&DEVICE_CONST)
}

fn draw(cm: &mut CoreModel) -> Fb {
    draw_on(cm)
}

#[test]
fn mitte_ueberdeckt_nichts() {
    check_small::<480, 480>(&DEVICE_CONST, "v2");
}

#[test]
fn mitte_tendenz_als_form() {
    check_trend::<480, 480>(&DEVICE_CONST, "v2");
}

#[test]
fn mitte_kreise_hell() {
    check_circles::<480, 480>(&DEVICE_CONST, "v2");
}

#[test]
fn vario_seite_zeichnet() {
    let mut cm = circling_model();
    let fb = draw(&mut cm);
    fb.save("seite_vario");
    assert!(fb.px.iter().filter(|c| **c != Colors::Black).count() > 20_000);
}

// ---------------------------------------------------------------------------------------------
// Best Climb als Mitte der Vario-Seite

use heapless::spsc::Queue;

fn page(center: CenterView, adv: &Advice) -> Fb {
    let mut cm = circling_model();
    cm.config.center_circling = center;
    cm.calculated.best_climb = *adv;
    if adv.status == Status::Ok {
        cm.sensor.euler_roll = adv.bank.rad();
        if !adv.turn_right {
            cm.control.circling_direction = CirclingDirection::Left;
        }
    }
    draw(&mut cm)
}

fn dist(i: usize) -> f32 {
    let (dx, dy) = ((i % W) as f32 - 240.0, (i / W) as f32 - 240.0);
    (dx * dx + dy * dy).sqrt()
}

/// Die Mitte zeichnet nur im freien Kreis und überdeckt keine Anzeige der Vario-Seite: Skala,
/// Zeiger, Infofelder und Symbole sind Bildpunkt für Bildpunkt dieselben wie ohne Mitte.
#[test]
fn mitte_laesst_die_vario_seite_stehen() {
    for (name, adv) in scenes() {
        let empty = page(CenterView::None, &adv);
        let bc = page(CenterView::BestClimb, &adv);
        bc.save(&format!("mitte_{name}"));
        let mut changed = 0;
        for i in 0..W * W {
            if empty.px[i] != bc.px[i] {
                changed += 1;
                assert!(dist(i) < 101.0, "{name}: Bildpunkt {i} außerhalb der Mitte");
                assert!(
                    empty.px[i] == Colors::Black,
                    "{name}: Bildpunkt {i} überdeckt eine Vario-Anzeige"
                );
            }
        }
        assert!(changed > 1500, "{name}: Mitte fehlt ({changed})");
    }
    page(CenterView::SingleArrowCircling, &scenes()[0].1).save("mitte_0_windpfeil");
}

/// Soll-Zone in Ampelfarbe auf dem kleinen Band, Zeiger innen bei der eigenen Querneigung
#[test]
fn mitte_zeigt_soll_und_ist() {
    let all = scenes();
    let count = |fb: &Fb, colors: &[Colors], lo: f32, hi: f32, right: bool| {
        (0..W * W)
            .filter(|&i| {
                let d = dist(i);
                colors.contains(&fb.px[i]) && d > lo && d < hi && ((i % W) > 240) == right
            })
            .count()
    };
    let greens = [Colors::ForestGreen, Colors::Green];
    let reds = [Colors::Crimson, Colors::FireBrick];
    // gut zentriert mit bester Querneigung: grüne Zone rechts, keine links
    let fb = page(CenterView::BestClimb, &all[4].1);
    assert_eq!(all[4].1.level, Level::Green);
    assert!(count(&fb, &greens, 82.0, 100.0, true) > 150);
    assert_eq!(count(&fb, &greens, 82.0, 100.0, false), 0);
    // Linkskreis: Zone links
    let fb = page(CenterView::BestClimb, &all[3].1);
    assert!(count(&fb, &greens, 82.0, 100.0, true) + count(&fb, &reds, 82.0, 100.0, true) == 0);
    let colored = |right: bool| {
        (0..W * W)
            .filter(|&i| {
                let c = embedded_graphics::pixelcolor::Rgb888::from(fb.px[i]);
                let (hi, lo) = {
                    use embedded_graphics::prelude::RgbColor;
                    (c.r().max(c.g()).max(c.b()), c.r().min(c.g()).min(c.b()))
                };
                hi - lo > 40
                    && dist(i) > 82.0
                    && dist(i) < 100.0
                    && i / W < 240
                    && ((i % W) > 240) == right
            })
            .count()
    };
    assert!(
        colored(false) > 150 && colored(true) == 0,
        "{} / {}",
        colored(false),
        colored(true)
    );
    // zu flach: rote Zone, Zeiger (weiß, innen am Band) bei 24° und damit unterhalb der Zone
    let adv = &all[1].1;
    assert_eq!(adv.level, Level::Red);
    let fb = page(CenterView::BestClimb, adv);
    assert!(count(&fb, &reds, 82.0, 100.0, true) > 150);
    let (mut sx, mut sy, mut n) = (0.0, 0.0, 0.0);
    for (i, px) in fb.px.iter().enumerate() {
        let d = dist(i);
        if *px == Colors::White && d > 66.0 && d < 80.0 && i / W < 215 {
            sx += (i % W) as f32 - 240.0;
            sy += 240.0 - (i / W) as f32;
            n += 1.0;
        }
    }
    assert!(n > 60.0, "Zeiger fehlt ({n})");
    let angle = (sx / n).atan2(sy / n) / DEG;
    assert!((angle - 24.0).abs() < 2.5, "Zeiger bei {angle}°");
    assert!(adv.band_lo / DEG > 27.0);
    // ohne Daten: keine Zone, kein Zeiger, keine Ziffer; nur Fragezeichen und Hinweis
    let fb = page(CenterView::BestClimb, &all[6].1);
    assert_eq!(
        count(&fb, &greens, 0.0, 101.0, true) + count(&fb, &reds, 0.0, 101.0, true),
        0
    );
    let empty = page(CenterView::None, &all[6].1);
    let white = (0..W * W)
        .filter(|&i| fb.px[i] == Colors::White && empty.px[i] != Colors::White)
        .count();
    assert_eq!(white, 0, "ohne Daten steht nichts Weißes in der Mitte");
}

/// Auswahl im Menü und gespeicherte Zahl: Best Climb hängt hinten an, die alten Werte bleiben
#[test]
fn auswahl_und_speicherwert() {
    assert_eq!(CenterView::max(CenterType::Circling), 4);
    let last = CenterView::from_sorted(4, CenterType::Circling);
    assert!(last == CenterView::BestClimb);
    assert_eq!(last.name(), "Best Climb");
    assert_eq!(last.sorted_as_i32(CenterType::Circling), 4);
    assert_eq!(CenterView::BestClimb as u8, 7);
    assert!(CenterView::from(7u8) == CenterView::BestClimb);
    let old = [
        "None",
        "Single Arrow",
        "Single Arrow",
        "Double Arrow",
        "Double Arrow",
        "Dotted Assistant",
        "Spider Assistant",
    ];
    for (value, name) in old.iter().enumerate() {
        assert_eq!(CenterView::from(value as u8).name(), *name);
    }
    // Geradeausflug bietet es nicht an; Standard bleibt der Windpfeil
    assert_eq!(CenterView::max(CenterType::Straight), 1);
    let cm = CoreModel::new(&DEVICE_CONST, 1);
    assert!(cm.config.center_circling == CenterView::SingleArrowCircling);
}

macro_rules! controller {
    ($cm:expr) => {{
        let (p_idle, c_idle) = spsc_queue!(QIdleEvents);
        let (p_pers, c_pers) = spsc_queue!(QPersistenceItems);
        let (p_tx, c_tx) = spsc_queue!(QTxFrames<10>);
        (
            CoreController::new($cm, p_idle, c_pers, p_tx),
            c_idle,
            p_pers,
            c_tx,
        )
    }};
}

/// Ton je 100 ms, gesendete Frames, Ereignisse an die Leerlaufschleife, Modell
type Lauf = (Vec<(u16, bool, i8)>, Vec<Frame>, usize, CoreModel);

/// Lässt den Controller 20 s laufen; liefert Ton (Frequenz, Dauerton, Lautstärke) je 100 ms,
/// die gesendeten CAN-Frames, die Zahl der Ereignisse an die Leerlaufschleife und das Modell.
fn run(center: CenterView, base: BaseDisplay) -> Lauf {
    let mut cm = circling_model();
    cm.config.center_circling = center;
    cm.config.base_display = base;
    let (mut cc, mut c_idle, _p_pers, mut c_tx) = match center {
        CenterView::BestClimb => controller!(&mut cm),
        _ => match base {
            BaseDisplay::Vario => controller!(&mut cm),
            _ => controller!(&mut cm),
        },
    };
    let (mut sound, mut frames, mut events) = (Vec::new(), Vec::new(), 0);
    let roll = 40.0 * DEG;
    for ms in 1..=20_000u32 {
        if ms % 100 == 0 {
            let t = ms as f32 * 0.001;
            cm.sensor.climb_rate = (1.5 + 1.5 * (t * 0.6).sin()).m_s();
            cm.sensor.vario_or_netto_rate = cm.sensor.climb_rate;
            // der simulierte Sensor sendet alle 100 ms, sonst gilt der Vario nach 3 s als ausgefallen
            cm.control.vario_last_tick = cm.control.alive_ticks;
            cm.sensor.euler_roll = roll.rad();
            cm.sensor.euler_yaw = ((t * 18.0) % 360.0).deg();
            let tick = cm.control.alive_ticks;
            cm.sensor
                .thermal
                .receive(msg(roll, 26.0, (40.0, 30.0), (ms / 100) as u8), tick);
        }
        cc.tick_1ms(ms as u16, &mut cm);
        if ms % 100 == 2 {
            let p = cm.calculated.sound_params;
            sound.push((p.frequency, p.continuous, p.gain));
        }
        while let Some(frame) = c_tx.dequeue() {
            frames.push(frame);
        }
        while c_idle.dequeue().is_some() {
            events += 1;
        }
    }
    (sound, frames, events, cm)
}

/// Der Varioton hängt nicht an der gewählten Mitte: Ton, CAN-Ausgang und Ereignisse sind mit
/// und ohne Best Climb gleich. Die Empfehlung wird nur gerechnet, wenn sie gezeigt wird.
#[test]
fn ton_und_can_unabhaengig_von_der_mitte() {
    let (snd_a, frames_a, ev_a, cm_a) = run(CenterView::SingleArrowCircling, BaseDisplay::Vario);
    let (snd_b, frames_b, ev_b, cm_b) = run(CenterView::BestClimb, BaseDisplay::Vario);
    assert_eq!(snd_a.len(), 200);
    assert!(
        snd_a.iter().any(|s| s.0 != snd_a[0].0),
        "Ton ändert sich nicht, Probe taugt nicht"
    );
    assert_eq!(snd_a, snd_b);
    assert!(frames_a == frames_b);
    assert!(!frames_a.is_empty());
    assert_eq!(ev_a, ev_b);
    assert!(cm_a.calculated.best_climb.status == Status::NoData);
    assert!(
        cm_b.calculated.best_climb.status == Status::Ok,
        "{:?}",
        cm_b.calculated.best_climb.status
    );
    assert!(cm_a.sensor.climb_rate == cm_b.sensor.climb_rate);
    let (_, _, _, cm_c) = run(CenterView::SingleArrowCircling, BaseDisplay::BestClimb);
    assert!(cm_c.calculated.best_climb.status == Status::Ok);
}

/// Draufsicht der Mitte: Flugzeug auf der Kreisseite, Kernpfeil in Richtung des Versatzes
#[test]
fn mitte_draufsicht_seitenrichtig() {
    let all = scenes();
    let lit = |fb: &Fb, x0: i32, y0: i32| {
        (0..W * W)
            .filter(|&i| {
                let (x, y) = ((i % W) as i32, (i / W) as i32);
                (x - x0).abs() <= 11 && (y - y0).abs() <= 11 && fb.px[i] != Colors::Black
            })
            .count() as i32
    };
    // Rechtskreis: Flugzeug links der Kreismitte, Linkskreis: rechts
    for (k, plane_x) in [(4usize, 207), (3, 273)] {
        let fb = page(CenterView::BestClimb, &all[k].1);
        let (here, there) = (lit(&fb, plane_x, 233), lit(&fb, 480 - plane_x, 233));
        assert!(here > there + 40, "{}: {here} gegen {there}", all[k].0);
    }
    // Pfeil (blau) zeigt dorthin, wohin der Kreis soll
    let blues = [
        Colors::LightSkyBlue,
        Colors::DodgerBlue,
        Colors::DeepSkyBlue,
        Colors::SteelBlue,
    ];
    for k in [0usize, 2, 3, 11] {
        let adv = &all[k].1;
        assert!(adv.shift_m >= SHIFT_MIN_M && !adv.shift_now, "{}", all[k].0);
        let fb = page(CenterView::BestClimb, adv);
        let (mut sx, mut sy, mut n) = (0.0, 0.0, 0.0);
        for (i, px) in fb.px.iter().enumerate() {
            if blues.contains(px) && dist(i) < 60.0 {
                sx += (i % W) as f32 - 240.0;
                sy += 233.0 - (i / W) as f32;
                n += 1.0;
            }
        }
        assert!(n > 25.0, "{}: Pfeil fehlt ({n})", all[k].0);
        let mut diff = (sx.atan2(sy) - adv.shift_bearing) / DEG;
        while diff > 180.0 {
            diff -= 360.0;
        }
        while diff < -180.0 {
            diff += 360.0;
        }
        assert!(
            diff.abs() < 20.0,
            "{}: Pfeil {diff}° neben dem Versatz",
            all[k].0
        );
    }
}

/// Unbekannter Bartradius: keine Zone, kein Strich, keine Zahl – das Bild hängt nicht an den
/// Werten, die dann nicht belegt sind. Überziehwarnung: der Zeiger wird rot.
#[test]
fn mitte_ohne_radius_und_ueberziehwarnung() {
    let all = scenes();
    let mut a = all[1].1;
    assert!(a.r_known && a.level == Level::Red);
    a.r_known = false;
    let mut b = a;
    b.bank_opt = 31.0 * DEG;
    b.band_lo = 20.0 * DEG;
    b.band_hi = 35.0 * DEG;
    b.loss = 0.1;
    b.level = Level::Green;
    let (fa, fb) = (
        page(CenterView::BestClimb, &a),
        page(CenterView::BestClimb, &b),
    );
    assert!(fa.px == fb.px, "Bild hängt an unbelegten Werten");
    let known = page(CenterView::BestClimb, &all[1].1);
    assert!(fa.px != known.px);

    let slow = all[5].1;
    assert!(slow.stall_warning, "Szene 6 warnt nicht, Probe taugt nicht");
    let mut calm = slow;
    calm.stall_warning = false;
    let (fs, fc) = (
        page(CenterView::BestClimb, &slow),
        page(CenterView::BestClimb, &calm),
    );
    let mut n = 0;
    for i in 0..W * W {
        if fs.px[i] != fc.px[i] {
            assert!(
                dist(i) > 60.0 && dist(i) < 83.0,
                "Unterschied außerhalb des Zeigers"
            );
            if fc.px[i] == Colors::White && fs.px[i] == Colors::OrangeRed {
                n += 1;
            }
        }
    }
    assert!(n > 80, "Zeiger nicht rot ({n})");
}

/// Die Ampel ist auch ohne Farbensehen lesbar: zwischen den beiden Zahlen steht je Stufe eine
/// andere Form (Scheibe, Ring, Dreieck). Verglichen wird nur hell/dunkel, nicht die Farbe.
#[test]
fn mitte_ampel_als_form() {
    let base = scenes()[0].1;
    let mask = |level: Level| -> Vec<bool> {
        let fb = page(CenterView::BestClimb, &Advice { level, ..base });
        // nur der Streifen der Zahlen unter der Beschriftung
        (290 * W..330 * W)
            .map(|i| fb.px[i] != Colors::Black)
            .collect()
    };
    let none = mask(Level::Unknown);
    let marks: Vec<Vec<bool>> = [Level::Green, Level::Yellow, Level::Red]
        .iter()
        .map(|l| {
            let m = mask(*l);
            m.iter().zip(&none).map(|(a, b)| a != b).collect()
        })
        .collect();
    for (k, m) in marks.iter().enumerate() {
        let n = m.iter().filter(|b| **b).count();
        assert!(
            (20..150).contains(&n),
            "Stufe {k}: Marke mit {n} Bildpunkten"
        );
        // die Marke steht frei: mindestens 6 Bildpunkte Abstand zu den Ziffern
        for (i, _) in m.iter().enumerate().filter(|(_, b)| **b) {
            let (x, y) = (i % W, i / W);
            for d in 1..=6 {
                for j in [y * W + x - d, y * W + x + d] {
                    assert!(m[j] || !none[j], "Stufe {k}: Marke berührt eine Zahl");
                }
            }
        }
    }
    for (a, b) in [(0, 1), (0, 2), (1, 2)] {
        let diff = marks[a]
            .iter()
            .zip(&marks[b])
            .filter(|(x, y)| x != y)
            .count();
        assert!(
            diff >= 20,
            "Formen {a}/{b} unterscheiden sich nur in {diff}"
        );
    }
}

/// Der Zielkreis der Draufsicht endet über der Beschriftung: die Zeile „SOLL / VERLUST“ ist
/// dieselbe, ob der Kern hinten liegt (Kreis reicht nach unten) oder der Kreis sitzt.
#[test]
fn mitte_beschriftung_bleibt_frei() {
    let all = scenes();
    let (low, centred) = (
        page(CenterView::BestClimb, &all[2].1),
        page(CenterView::BestClimb, &all[4].1),
    );
    assert!(
        all[2].1.shift_bearing.cos() < -0.3,
        "Kern liegt nicht hinten, Probe taugt nicht"
    );
    // oberste Zeile der Beschriftung im Bild ohne Zielkreis
    let top = (269..288)
        .find(|y| (170..320).any(|x| centred.px[y * W + x] != Colors::Black))
        .unwrap();
    assert!(top > 269, "Beschriftung beginnt bei {top}");
    let mut text = 0;
    for y in top..288 {
        for x in 170..320 {
            let i = y * W + x;
            assert!(
                low.px[i] == centred.px[i],
                "Beschriftung übermalt bei ({x}, {y})"
            );
            if low.px[i] != Colors::Black {
                text += 1;
            }
        }
    }
    assert!(text > 100, "Beschriftung fehlt ({text})");
}

/// Bilder für die Entscheidungsvorlage (nur mit BC_BILDER): eigene Seite, Seite ohne Mitte,
/// Streifen für die Montage der Variante C
#[test]
fn bilder_der_varianten() {
    let all = scenes();
    for k in [0usize, 4] {
        let mut cm = circling_model();
        cm.config.base_display = BaseDisplay::BestClimb;
        cm.calculated.best_climb = all[k].1;
        cm.sensor.euler_roll = all[k].1.bank.rad();
        let fb = draw(&mut cm);
        fb.save(&format!("seite_bestclimb_{}", all[k].0));
        assert!(fb.px.iter().filter(|c| **c != Colors::Black).count() > 5_000);
    }
    page(CenterView::None, &all[0].1).save("seite_ohne_mitte");
    let cm = circling_model();
    use u8g2_fonts::{fonts, FontRenderer};
    let value = FontRenderer::new::<fonts::u8g2_font_fub20_tr>();
    let label = FontRenderer::new::<fonts::u8g2_font_fub11_tr>();
    let look = Look {
        main: &cm.device_const.big_font,
        value: &value,
        label: &label,
        shading: true,
    };
    let mut strip = Screen::<480, 150>::new();
    draw_compact(
        &mut strip,
        &all[0].1,
        &look,
        embedded_graphics::prelude::Point::new(240, 84),
        0.8,
    )
    .unwrap();
    strip.save("streifen_c");
}

/// Sensor mit alter Firmware (sendet nie 0x12c) oder Sensor, der verstummt: das Display rechnet
/// und zeichnet weiter, zeigt aber keine Empfehlung. `feed_ms` = so lange kommen Thermikdaten.
fn old_sensor(case: usize, feed_ms: u32) -> (Status, bool, Fb) {
    let mut cm = circling_model();
    let (mut cc, _c_idle, _p_pers, _c_tx) = match case {
        0 => {
            cm.config.center_circling = CenterView::BestClimb;
            controller!(&mut cm)
        }
        1 => {
            cm.config.base_display = BaseDisplay::BestClimb;
            controller!(&mut cm)
        }
        3 => {
            cm.config.center_circling = CenterView::None;
            controller!(&mut cm)
        }
        _ => {
            cm.config.center_circling = CenterView::BestClimb;
            controller!(&mut cm)
        }
    };
    let roll = 40.0 * DEG;
    let mut was_ok = false;
    for ms in 1..=20_000u32 {
        if ms % 100 == 0 {
            cm.sensor.euler_roll = roll.rad();
            cm.sensor.euler_yaw = ((ms as f32 * 0.018) % 360.0).deg();
            let now = cm.control.alive_ticks;
            cm.sensor.attitude_seen.received(now);
            cm.sensor.heading_seen.received(now);
            cm.sensor.airspeed_seen.received(now);
            // ohne Drehrate schaltet der Controller nach wenigen Sekunden auf Geradeausflug
            cm.sensor.turn_rate = 0.3.rad_s();
            if ms <= feed_ms {
                let tick = cm.control.alive_ticks;
                cm.sensor
                    .thermal
                    .receive(msg(roll, 26.0, (40.0, 30.0), (ms / 100) as u8), tick);
            }
        }
        cc.tick_1ms(ms as u16, &mut cm);
        was_ok |= cm.calculated.best_climb.status == Status::Ok;
        if ms % 500 == 0 {
            draw(&mut cm);
        }
    }
    assert!(
        cm.control.fly_mode == FlyMode::Circling,
        "Kreisflug ging verloren, Probe taugt nicht"
    );
    (cm.calculated.best_climb.status, was_ok, draw(&mut cm))
}

/// Der Controller beruhigt die Empfehlung: zittert die Querneigung um 0,3°, während sie langsam
/// durch die Schaltgrenzen läuft, wechseln Ampel und Zahlen viel seltener als die rohen Werte.
#[test]
fn controller_schaltet_mit_abstand() {
    let mut cm = circling_model();
    cm.config.center_circling = CenterView::BestClimb;
    let (mut cc, _c_idle, _p_pers, _c_tx) = controller!(&mut cm);
    let (mut raw_changes, mut changes, mut samples) = (0, 0, 0);
    let mut last: Option<((i32, i32), (i32, i32))> = None;
    for ms in 1..=60_000u32 {
        if ms % 100 == 0 {
            let t = ms as f32 * 0.001;
            let jitter = if (ms / 100) % 2 == 0 { 0.15 } else { -0.15 };
            let roll = 40.0 - 8.0 * (t * 0.05).sin() + jitter;
            cm.sensor.euler_roll = roll.deg();
            // Nase nach Norden wie in `msg`: der Kern liegt in der Kreismitte
            cm.sensor.euler_yaw = 0.0_f32.deg();
            cm.sensor.turn_rate = 0.3.rad_s();
            let tick = cm.control.alive_ticks;
            cm.sensor
                .thermal
                .receive(msg(40.0 * DEG, 26.0, (0.0, 0.0), (ms / 100) as u8), tick);
        }
        cc.tick_1ms(ms as u16, &mut cm);
        if ms % 100 == 50 {
            let a = cm.calculated.best_climb;
            if a.status != Status::Ok {
                last = None;
                continue;
            }
            samples += 1;
            let raw_level = if a.loss < LOSS_GREEN {
                0
            } else if a.loss < LOSS_YELLOW {
                1
            } else {
                2
            };
            let now = (
                (raw_level, (a.loss * 10.0 + 0.5) as i32),
                (a.level as i32 - Level::Green as i32, a.loss_dm as i32),
            );
            if let Some(l) = last {
                raw_changes += (now.0 != l.0) as u32;
                changes += (now.1 != l.1) as u32;
            }
            last = Some(now);
        }
    }
    println!("{samples} Takte, Wechsel roh {raw_changes}, gezeigt {changes}");
    assert!(samples > 500, "nur {samples} Takte mit Empfehlung");
    assert!(
        raw_changes >= 30,
        "nur {raw_changes} Wechsel, Probe taugt nicht"
    );
    assert!(changes >= 4, "Anzeige folgt nicht ({changes} Wechsel)");
    assert!(
        3 * changes <= raw_changes,
        "gezeigt {changes} Wechsel bei {raw_changes} rohen"
    );
}

#[test]
fn alter_sensor_zeigt_keine_daten() {
    // derselbe Ausfall ohne Mitte: die Infofelder zeigen dort ebenfalls "--"
    let (_, _, none) = old_sensor(3, 0);
    for case in [0usize, 1] {
        let (status, was_ok, fb) = old_sensor(case, 0);
        assert!(status == Status::NoData && !was_ok, "Fall {case}");
        assert!(fb.px.iter().filter(|c| **c != Colors::Black).count() > 3_000);
        if case == 0 {
            fb.save("alter_sensor_mitte");
            // in der Mitte steht nichts Weißes: kein Zeiger, keine Ziffer
            let white = (0..W * W)
                .filter(|&i| {
                    dist(i) < 101.0 && fb.px[i] == Colors::White && none.px[i] != Colors::White
                })
                .count();
            assert_eq!(white, 0);
        } else {
            fb.save("alter_sensor_seite");
        }
    }
    // Sensor verstummt nach 8 s: die Empfehlung war da und ist am Ende wieder weg
    let (status, was_ok, _) = old_sensor(2, 8_000);
    assert!(was_ok, "Empfehlung kam nie, Probe taugt nicht");
    assert!(status == Status::NoData, "Empfehlung bleibt stehen");
}

/// Die Tendenz des Kernabstands über den ganzen Rechenweg: der Kern rückt 20 s lang näher,
/// bleibt 14 s stehen und entfernt sich dann. Die Kernlage zittert dabei um ±1,5 m, so dass die
/// rohe Richtung der Änderung fast jeden Takt wechselt (ein Zittern der Querneigung nimmt seit
/// Runde 8 schon die Mittelung des Kreisradius weg); die gezeigte Tendenz wechselt nur an den
/// drei echten Übergängen.
#[test]
fn controller_zeigt_tendenz() {
    let mut cm = circling_model();
    cm.config.center_circling = CenterView::BestClimb;
    let (mut cc, _c_idle, _p_pers, _c_tx) = controller!(&mut cm);
    let (mut raw_changes, mut changes) = (0, 0);
    let mut last: Option<(f32, bool, Trend)> = None;
    let mut seen = Vec::new();
    for ms in 1..=52_000u32 {
        if ms % 100 == 0 {
            let t = ms as f32 * 0.001;
            let jitter: f32 = if (ms / 100) % 2 == 0 { 1.0 } else { -1.0 };
            cm.sensor.euler_roll = 40.0_f32.deg();
            cm.sensor.euler_yaw = 0.0_f32.deg();
            cm.sensor.turn_rate = 0.3.rad_s();
            let ahead = if t < 20.0 {
                90.0 - 3.0 * t
            } else if t < 34.0 {
                30.0
            } else {
                30.0 + 3.0 * (t - 34.0)
            };
            let ahead = ahead + 1.5 * jitter;
            let tick = cm.control.alive_ticks;
            cm.sensor
                .thermal
                .receive(msg(40.0 * DEG, 26.0, (0.0, ahead), (ms / 100) as u8), tick);
        }
        cc.tick_1ms(ms as u16, &mut cm);
        if ms % 100 == 50 {
            let a = cm.calculated.best_climb;
            if a.status != Status::Ok {
                last = None;
                continue;
            }
            if let Some((m, down, trend)) = last {
                let now_down = a.shift_m < m;
                raw_changes += (now_down != down) as u32;
                changes += (a.trend != trend) as u32;
                last = Some((a.shift_m, now_down, a.trend));
            } else {
                last = Some((a.shift_m, false, a.trend));
            }
            seen.push((ms, a.trend));
        }
    }
    println!("Tendenz: Wechsel roh {raw_changes}, gezeigt {changes}");
    assert!(
        raw_changes >= 100,
        "nur {raw_changes} rohe Wechsel, Probe taugt nicht"
    );
    let at = |t_ms: u32| seen.iter().find(|s| s.0 >= t_ms).unwrap().1;
    assert_eq!(at(12_000), Trend::Closer);
    assert_eq!(at(19_000), Trend::Closer);
    assert_eq!(at(33_000), Trend::Steady);
    assert_eq!(at(45_000), Trend::Farther);
    assert_eq!(at(51_000), Trend::Farther);
    assert!((3..=4).contains(&changes), "gezeigt {changes} Wechsel");
}

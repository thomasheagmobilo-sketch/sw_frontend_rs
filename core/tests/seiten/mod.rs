//! Gemeinsames der Seitentests: Bildspeicher, Modell im Kreisflug, Szenen.

#![allow(dead_code)]

use corelib::best_climb::*;
use corelib::*;
use embedded_graphics::{pixelcolor::Rgb888, prelude::*, primitives::Rectangle};

/// Bildspeicher mit `WD × HT` Bildpunkten
pub struct Screen<const WD: usize, const HT: usize> {
    pub px: Vec<Colors>,
}

impl<const WD: usize, const HT: usize> Screen<WD, HT> {
    pub fn new() -> Self {
        Screen {
            px: vec![Colors::Black; WD * HT],
        }
    }
    /// Rohbild; der Dateiname trägt die Breite, wenn sie nicht 480 ist
    pub fn save(&self, name: &str) {
        if let Ok(dir) = std::env::var("BC_BILDER") {
            let mut raw = Vec::with_capacity(WD * HT * 3);
            for c in &self.px {
                let rgb = Rgb888::from(*c);
                raw.extend_from_slice(&[rgb.r(), rgb.g(), rgb.b()]);
            }
            std::fs::write(format!("{dir}/{name}.rgb"), raw).unwrap();
        }
    }
}

impl<const WD: usize, const HT: usize> OriginDimensions for Screen<WD, HT> {
    fn size(&self) -> Size {
        Size::new(WD as u32, HT as u32)
    }
}

impl<const WD: usize, const HT: usize> DrawTarget for Screen<WD, HT> {
    type Color = Colors;
    type Error = CoreError;
    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), CoreError>
    where
        I: IntoIterator<Item = Pixel<Colors>>,
    {
        for Pixel(p, c) in pixels {
            if p.x >= 0 && p.y >= 0 && (p.x as usize) < WD && (p.y as usize) < HT {
                self.px[p.y as usize * WD + p.x as usize] = c;
            }
        }
        Ok(())
    }
    fn fill_solid(&mut self, area: &Rectangle, color: Colors) -> Result<(), CoreError> {
        let area = area.intersection(&self.bounding_box());
        for p in area.points() {
            self.px[p.y as usize * WD + p.x as usize] = color;
        }
        Ok(())
    }
}

impl<const WD: usize, const HT: usize> DrawImage for Screen<WD, HT> {
    const DISPLAY_HEIGHT: u32 = HT as u32;
    const DISPLAY_WIDTH: u32 = WD as u32;
    fn set_rotation(&mut self, _rotation: Rotation) {}
    unsafe fn draw_line_unchecked(&mut self, idx: usize, len: usize, color: Colors) {
        for p in &mut self.px[idx..(idx + len).min(WD * HT)] {
            *p = color;
        }
    }
}

/// Takte (100 ms) seit dem Einschalten im Flug. In den ersten 70 Takten zeigt die Vario-Seite
/// oben die Programmversion, danach das eingestellte Feld Info 1.
pub const FLIGHT_TICKS: u32 = 100;

/// Alle Felder, die sich für Info 1 einstellen lassen
pub const INFO1: [LineView; 19] = [
    LineView::None,
    LineView::AverageClimbRate,
    LineView::BankAngle,
    LineView::BatteryVoltage,
    LineView::CircleDiameter,
    LineView::CircleMaxMin,
    LineView::DriftAngle,
    LineView::EquivalentAirspeed,
    LineView::FlightLevel,
    LineView::GLoad,
    LineView::Heading,
    LineView::IndicatedAirSpeed,
    LineView::PitchAngle,
    LineView::SlipAngle,
    LineView::SpeedToFly,
    LineView::ThermalGain,
    LineView::TrueAirSpeed,
    LineView::TrueCourse,
    LineView::UtcTime,
];

/// Modell im Flug (nach der Startanzeige), Kreisflug rechts
pub fn circling_model_of(device: &'static DeviceConst) -> CoreModel {
    let mut cm = CoreModel::new(device, 0x1234_5678);
    cm.control.alive_ticks = FLIGHT_TICKS;
    cm.control.fly_mode = FlyMode::Circling;
    // Die Seitentests setzen die Messwerte direkt; der Vario gilt als vom Sensor geliefert.
    cm.control.vario_valid = true;
    cm.control.vario_last_tick = FLIGHT_TICKS;
    cm.sensor.gps_state = GpsState::PosAvail;
    for seen in [
        &mut cm.sensor.airspeed_seen,
        &mut cm.sensor.attitude_seen,
        &mut cm.sensor.heading_seen,
        &mut cm.sensor.wind_seen,
        &mut cm.sensor.average_wind_seen,
        &mut cm.sensor.pressure_seen,
        &mut cm.sensor.g_force_seen,
        &mut cm.sensor.slip_seen,
        &mut cm.sensor.gps_seen,
    ] {
        seen.received(FLIGHT_TICKS);
    }
    cm.sensor.climb_rate = 2.2.m_s();
    cm.sensor.average_climb_rate = 1.8.m_s();
    cm.sensor.euler_roll = 40.0_f32.deg();
    cm.sensor.euler_yaw = 281.0_f32.deg();
    cm.sensor.wind_vector = WindVector::new(25.0.km_h(), 250.0_f32.deg());
    cm.sensor.average_wind = WindVector::new(25.0.km_h(), 250.0_f32.deg());
    cm.sensor.airspeed = AirSpeed::from_speeds(95.0.km_h(), 100.0.km_h());
    cm
}

pub fn draw_on<const WD: usize, const HT: usize>(cm: &mut CoreModel) -> Screen<WD, HT> {
    let mut view = CoreView::new(Screen::<WD, HT>::new(), cm);
    view.prepare(cm);
    view.draw().unwrap();
    view.display
}

pub const POLAR: CirclePolar = CirclePolar {
    v_ms: 22.5,
    s_min: 0.65,
    a: 0.0011,
    v_stall: 19.0,
};

pub fn msg(roll: f32, tas: f32, off: (f32, f32), counter: u8) -> ThermalMsg {
    msg_in(110.0, roll, tas, off, counter)
}

/// wie [`msg`] für einen Bart mit Halbmesser `r`
pub fn msg_in(r: f32, roll: f32, tas: f32, off: (f32, f32), counter: u8) -> ThermalMsg {
    let radius = circle_radius(roll, tas);
    let centre = if roll > 0.0 { radius } else { -radius };
    ThermalMsg {
        w0: 3.0,
        r,
        confidence: 0.9,
        valid: true,
        circling: true,
        r_known: true,
        polar_from_display: true,
        counter,
        core_east: centre + off.0,
        core_north: off.1,
    }
}

/// Empfehlung für einen Kreis mit Querneigung `bank_deg` (rechts positiv), Nase nach Norden;
/// `off` ist die Lage des Kerns relativ zur Kreismitte: rechts, voraus in m
pub fn scene(bank_deg: f32, tas: f32, off: (f32, f32)) -> Advice {
    scene_in(110.0, bank_deg, tas, off)
}

pub fn scene_in(r: f32, bank_deg: f32, tas: f32, off: (f32, f32)) -> Advice {
    let roll = bank_deg * DEG;
    let mut rx = ThermalRx::default();
    rx.receive(msg_in(r, roll, tas, off, 1), 100);
    let fs = FlightState {
        roll,
        heading: 0.0,
        tas,
    };
    advise(&rx, 101, Some(&POLAR), &fs)
}

pub fn scenes() -> Vec<(&'static str, Advice)> {
    let b = optimum(&POLAR, 2.55, 126.5).bank / DEG;
    let no_polar = Advice {
        status: Status::NoPolar,
        ..Advice::default()
    };
    let searching = Advice {
        status: Status::Searching,
        confidence: 0.2,
        ..Advice::default()
    };
    vec![
        ("1_kern_vorne_links", scene(b, 26.0, (-70.0, 70.0))),
        ("2_zu_flach", scene(24.0, 26.0, (0.0, 0.0))),
        ("3_zu_steil", scene(56.0, 29.0, (40.0, -30.0))),
        ("4_linkskreis", scene(-b, 26.0, (30.0, -50.0))),
        ("5_zentriert", scene(b, 26.0, (0.0, 0.0))),
        ("6_zu_langsam", scene(50.0, 23.5, (0.0, 30.0))),
        ("7_keine_daten", Advice::default()),
        ("8_suche", searching),
        ("9_polare_fehlt", no_polar),
        ("a_enger_bart", scene_in(60.0, 50.0, 27.0, (20.0, 20.0))),
        ("b_weiter_bart", scene_in(280.0, 38.0, 26.0, (-80.0, 20.0))),
        (
            "c_enger_bart_links",
            scene_in(60.0, -50.0, 27.0, (20.0, 20.0)),
        ),
        (
            "d_kern_kommt_naeher",
            Advice {
                trend: Trend::Closer,
                ..scene(b, 26.0, (-70.0, 70.0))
            },
        ),
        (
            "e_kern_entfernt_sich",
            Advice {
                trend: Trend::Farther,
                ..scene(-b, 26.0, (30.0, -50.0))
            },
        ),
    ]
}

/// Hell/Dunkel-Bild der Vario-Seite mit der Mitte „Best Climb“ im Flug
fn lit_page<const WD: usize, const HT: usize>(
    device: &'static DeviceConst,
    adv: &Advice,
) -> Vec<bool> {
    let mut cm = circling_model_of(device);
    cm.config.center_circling = CenterView::BestClimb;
    cm.calculated.best_climb = *adv;
    if adv.status == Status::Ok {
        cm.sensor.euler_roll = adv.bank.rad();
        if !adv.turn_right {
            cm.control.circling_direction = CirclingDirection::Left;
        }
    }
    draw_on::<WD, HT>(&mut cm)
        .px
        .iter()
        .map(|c| *c != Colors::Black)
        .collect()
}

/// Die Tendenz des Kernabstands steht als Form da (zwei Winkel, aufeinander zu oder auseinander),
/// frei zwischen den Beschriftungen, und nur bei einer Empfehlung mit belastbarem Abstand und
/// Kernpfeil. Verglichen wird nur hell/dunkel. Liefert den kleinsten Abstand zur Umgebung.
pub fn check_trend<const WD: usize, const HT: usize>(device: &'static DeviceConst, tag: &str) {
    let all = scenes();
    let mut probes = 0;
    for (name, base) in all.iter().filter(|s| s.1.has_shift && s.1.r_known) {
        probes += 1;
        let none = lit_page::<WD, HT>(
            device,
            &Advice {
                trend: Trend::Steady,
                ..*base
            },
        );
        let mut marks = Vec::new();
        for trend in [Trend::Closer, Trend::Farther] {
            let with = lit_page::<WD, HT>(device, &Advice { trend, ..*base });
            let mark: Vec<bool> = with.iter().zip(&none).map(|(a, b)| a != b).collect();
            let n = mark.iter().filter(|b| **b).count();
            assert!(
                (16..160).contains(&n),
                "{tag} {name} {trend:?}: Marke mit {n} Bildpunkten"
            );
            let (mut x0, mut x1, mut y0, mut y1) = (WD, 0, HT, 0);
            for (i, _) in mark.iter().enumerate().filter(|(_, b)| **b) {
                let (x, y) = (i % WD, i / WD);
                (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y1.max(y));
                // die Marke überdeckt nichts und hält 2 Bildpunkte Abstand zu allem anderen
                assert!(!none[i], "{tag} {name} {trend:?}: überdeckt bei ({x}, {y})");
                for d in 1..=2 {
                    for j in [i - d, i + d, i - d * WD, i + d * WD] {
                        assert!(
                            mark[j] || !none[j],
                            "{tag} {name} {trend:?}: berührt die Umgebung bei ({x}, {y})"
                        );
                    }
                }
            }
            // lesbare Größe: mindestens 7 Bildpunkte hoch und 8 breit
            assert!(
                y1 - y0 >= 6 && x1 - x0 >= 7,
                "{tag} {name} {trend:?}: nur {} × {}",
                x1 - x0 + 1,
                y1 - y0 + 1
            );
            marks.push((mark, (x0, x1, y0, y1)));
        }
        // beide Formen am selben Platz, aber verschieden
        assert_eq!(marks[0].1, marks[1].1, "{tag} {name}: Platz verschieden");
        let diff = marks[0]
            .0
            .iter()
            .zip(&marks[1].0)
            .filter(|(a, b)| a != b)
            .count();
        assert!(
            diff >= 12,
            "{tag} {name}: Formen unterscheiden sich nur in {diff}"
        );
    }
    assert!(probes >= 6, "{tag}: nur {probes} Szenen mit Kernpfeil");

    // Aus: ohne Kernpfeil, ohne belastbaren Abstand und in jedem Zustand ohne Empfehlung
    let mut off = 0;
    for (name, base) in &all {
        let variants = [
            *base,
            Advice {
                r_known: false,
                ..*base
            },
        ];
        for (k, adv) in variants.iter().enumerate() {
            if adv.status == Status::Ok && adv.has_shift && adv.r_known {
                continue;
            }
            off += 1;
            let none = lit_page::<WD, HT>(
                device,
                &Advice {
                    trend: Trend::Steady,
                    ..*adv
                },
            );
            for trend in [Trend::Closer, Trend::Farther] {
                let with = lit_page::<WD, HT>(device, &Advice { trend, ..*adv });
                assert!(
                    with == none,
                    "{tag} {name} ({k}) {trend:?}: Marke ohne Grund"
                );
            }
        }
    }
    assert!(off >= 14, "{tag}: nur {off} Fälle ohne Marke");
}

fn plain(device: &'static DeviceConst, adv: &Advice) -> CoreModel {
    let mut cm = circling_model_of(device);
    cm.config.center_circling = CenterView::None;
    if adv.status == Status::Ok {
        cm.sensor.euler_roll = adv.bank.rad();
        if !adv.turn_right {
            cm.control.circling_direction = CirclingDirection::Left;
        }
    }
    cm
}

/// Die Mitte „Best Climb“ auf einem Gerät: im Maßstab seiner Vario-Skala, ohne etwas zu
/// überdecken, was die Vario-Seite ohne Mitte zeigt. Geprüft im Flug mit jedem Feld, das sich
/// für Info 1 einstellen lässt, und in der Startanzeige (Programmversion statt Info 1).
pub fn check_small<const WD: usize, const HT: usize>(device: &'static DeviceConst, tag: &str) {
    let center = device.sizes.display.center;
    let reach = 101.0 * center.y as f32 / 240.0 + 1.0;
    // Flug ohne Info 1 zuerst: diese Seiten sind der Vergleich für alles, was oben steht
    let mut cases: Vec<(u32, LineView, &str)> =
        INFO1.iter().map(|v| (FLIGHT_TICKS, *v, "")).collect();
    cases.push((0, LineView::None, "_start"));
    let mut info1_pixels = 0;
    let mut empty: Vec<Vec<Colors>> = Vec::new();
    for (ticks, info1, suffix) in cases {
        let field = INFO1.iter().position(|v| *v == info1).unwrap();
        for (k, (name, adv)) in scenes().into_iter().enumerate() {
            let mut pages = Vec::new();
            for view in [CenterView::None, CenterView::BestClimb] {
                let mut cm = circling_model_of(device);
                cm.control.alive_ticks = ticks;
                cm.config.info1_vario = info1;
                cm.config.center_circling = view;
                cm.calculated.best_climb = adv;
                if adv.status == Status::Ok {
                    cm.sensor.euler_roll = adv.bank.rad();
                    if !adv.turn_right {
                        cm.control.circling_direction = CirclingDirection::Left;
                    }
                }
                pages.push(draw_on::<WD, HT>(&mut cm));
            }
            if info1 == LineView::None {
                pages[1].save(&format!("{tag}_{name}{suffix}"));
            } else if info1 == LineView::FlightLevel {
                pages[1].save(&format!("{tag}_{name}_info1"));
            }
            // Was oben steht (Version oder Info 1): Unterschied zur Seite im Flug ohne Info 1
            if info1 == LineView::None && ticks != 0 {
                empty.push(draw_on::<WD, HT>(&mut plain(device, &adv)).px);
            }
            let top = (0..WD * HT)
                .filter(|i| pages[0].px[*i] != empty[k][*i])
                .count();
            if ticks == 0 {
                assert!(top > 100, "{tag} {name}: Startanzeige ohne Version ({top})");
            } else if info1 != LineView::None {
                info1_pixels += top;
            }
            let mut changed = 0;
            for i in 0..WD * HT {
                if pages[0].px[i] != pages[1].px[i] {
                    changed += 1;
                    let (dx, dy) = (
                        (i % WD) as f32 - center.x as f32,
                        (i / WD) as f32 - center.y as f32,
                    );
                    assert!(
                        (dx * dx + dy * dy).sqrt() < reach,
                        "{tag} {name} Info 1 Nr. {field}: {i} außerhalb"
                    );
                    assert!(
                        pages[0].px[i] == Colors::Black,
                        "{tag} {name} Info 1 Nr. {field} Takt {ticks}: {i} überdeckt"
                    );
                }
            }
            assert!(changed > 400, "{tag} {name}: Mitte fehlt ({changed})");
        }
    }
    // Die Probe wäre blind, wenn die Felder nichts zeichneten
    assert!(info1_pixels > 10_000, "{tag}: Info 1 leer ({info1_pixels})");
}

/// Die Kreise der Draufsicht sind hell genug für Sonne: der eigene Kreis mindestens hellgrau
/// (DarkGray, 169), der Zielkreis fast weiß (Gainsboro, 220). Gemessen auf den Kreislinien selbst.
/// Der Kernpfeil liegt weiter über beiden Kreisen.
pub fn check_circles<const WD: usize, const HT: usize>(device: &'static DeviceConst, tag: &str) {
    let center = device.sizes.display.center;
    let u = center.y as f32 / 240.0;
    let (cx, py, pr) = (center.x as f32, center.y as f32 - 7.0 * u, 33.0 * u);
    let all = scenes();
    for k in [0usize, 3, 10] {
        let (name, adv) = &all[k];
        assert!(adv.has_shift && adv.r_known);
        let mut cm = circling_model_of(device);
        cm.config.center_circling = CenterView::BestClimb;
        cm.calculated.best_climb = *adv;
        cm.sensor.euler_roll = adv.bank.rad();
        if !adv.turn_right {
            cm.control.circling_direction = CirclingDirection::Left;
        }
        let fb = draw_on::<WD, HT>(&mut cm);
        // hellster Bildpunkt im 3×3-Feld um einen Punkt der Kreislinie
        let peak = |x: f32, y: f32| -> u8 {
            let mut best = 0;
            for dy in -1i32..=1 {
                for dx in -1i32..=1 {
                    let (px, py) = ((x + 0.5) as i32 + dx, (y + 0.5) as i32 + dy);
                    let rgb = Rgb888::from(fb.px[py as usize * WD + px as usize]);
                    if rgb.r() == rgb.g() && rgb.g() == rgb.b() {
                        best = best.max(rgb.r());
                    }
                }
            }
            best
        };
        let shift = (adv.shift_m * pr / adv.radius).clamp(15.0 * u, 0.72 * pr);
        let (kx, ky) = (
            cx + shift * adv.shift_bearing.sin(),
            py - shift * adv.shift_bearing.cos(),
        );
        // nur der obere Halbkreis: unten endet die Draufsicht an der Beschriftung
        let ring = |mx: f32, my: f32, min: u8| -> usize {
            (0..36)
                .filter(|a| {
                    let a = (*a as f32 * 5.0 + 2.5).to_radians();
                    peak(mx + pr * a.cos(), my - pr * a.sin()) >= min
                })
                .count()
        };
        let (own, target) = (ring(cx, py, 165), ring(kx, ky, 215));
        assert!(
            own >= 30,
            "{tag} {name}: eigener Kreis zu dunkel ({own}/36)"
        );
        assert!(
            target >= 30,
            "{tag} {name}: Zielkreis zu dunkel ({target}/36)"
        );
        // der Zielkreis bleibt heller als der eigene
        let own_bright = ring(cx, py, 215);
        assert!(own_bright <= 18, "{tag} {name}: Kreise gleich hell");
        // Der Pfeil steht über den Kreisen: seine blaue Füllung ist da
        let blue = fb
            .px
            .iter()
            .filter(|c| **c == Colors::DodgerBlue || **c == Colors::LimeGreen)
            .count();
        assert!(
            blue as f32 > 40.0 * u * u,
            "{tag} {name}: Pfeil fehlt ({blue})"
        );
    }
}

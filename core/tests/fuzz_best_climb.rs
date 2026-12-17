//! Zufallsprobe des Empfangswegs von Best Climb: kaputte, zu kurze und extreme CAN-Frames gegen
//! `read_can_frame`, die Empfehlung und die Anzeige. Fester Startwert, damit jeder Lauf derselbe
//! ist und ein Fund sich wiederholen lässt.
//!
//! Verlangt wird: keine Panik, kein Hänger, keine nicht endliche Zahl in der Empfehlung, die
//! Anzeige zeichnet immer, und ohne Frames fällt der Zustand auf „KEINE DATEN“ ohne Empfehlung.

use corelib::best_climb::*;
use corelib::*;
use heapless::spsc::Queue;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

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
#[path = "../../device/sim/src/device/v2/src/dev_const.rs"]
mod dev_const;
use dev_const::DEVICE_CONST;

/// Zahl der Zufallsframes durch den Controller
const FRAMES: u64 = 1_200_000;
/// Zahl der Zufallsaufrufe der Empfehlung
const CALLS: u64 = 1_000_000;

/// xorshift64*: klein, schnell, ohne Fremdpaket
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    fn below(&mut self, n: u64) -> u64 {
        (self.next() >> 11) % n
    }
    /// Gleitkommazahl aus der Giftliste oder mit zufälligen Bits
    fn float(&mut self) -> f32 {
        const BAD: [f32; 20] = [
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::MAX,
            f32::MIN,
            f32::MIN_POSITIVE,
            -0.0,
            0.0,
            1.0e30,
            -1.0e30,
            1.0e9,
            -1.0e9,
            1.0e-30,
            core::f32::consts::PI,
            -core::f32::consts::PI,
            core::f32::consts::FRAC_PI_2,
            -core::f32::consts::FRAC_PI_2,
            6.283_185_5,
            1.0e5,
            -1.0e5,
        ];
        match self.below(4) {
            0 => BAD[self.below(BAD.len() as u64) as usize],
            1 => f32::from_bits(self.next() as u32),
            2 => (self.below(2_000_001) as f32 - 1.0e6) * 1.0e-3,
            _ => (self.below(20_001) as f32 - 1.0e4) * 1.0e-2,
        }
    }
}

/// Einordnung der Kennung wie device/sim/src/hardware/can.rs
fn classify(id: u16, data: &[u8]) -> Frame {
    let can_frame = CanFrame::from_slice(id, data);
    if (0x120..=0x12f).contains(&id) {
        Frame::Specific(SpecificFrame {
            can_frame,
            specific_id: id & 0x0f,
            object_id: 2,
        })
    } else if (0x140..=0x14f).contains(&id) {
        Frame::Specific(SpecificFrame {
            can_frame,
            specific_id: id & 0x0f,
            object_id: 3,
        })
    } else if id >= 0x410 {
        Frame::Generic(GenericFrame {
            can_frame,
            generic_id: id & 0x0f,
        })
    } else {
        Frame::Legacy(can_frame)
    }
}

/// Ein Zufallsframe: Kennung, Länge 0…8, Inhalt
fn random_frame(rng: &mut Rng) -> (u16, Vec<u8>) {
    // Jeder fünfte Frame ist heil (Kreisflug mit 40° und 27 m/s, Kern in der Nähe): Sonst käme
    // die Probe nie bis zu einer Empfehlung, und die kaputten Frames träfen nur leere Zustände.
    if rng.below(5) == 0 {
        let two = |a: f32, b: f32| {
            let mut d = a.to_le_bytes().to_vec();
            d.extend_from_slice(&b.to_le_bytes());
            d
        };
        return match rng.below(4) {
            0 => (0x120, two(0.7, 0.05)),
            1 => (0x122, two(27.0, 26.0)),
            2 => (0x126, two(90_000.0, 1.1)),
            _ => {
                let east = (rng.below(300) as i16 - 150).to_le_bytes();
                let north = (rng.below(300) as i16 - 150).to_le_bytes();
                let flags = ((rng.below(16) as u8) << 4) | 0x0f;
                (
                    0x12c,
                    vec![60, 55, 230, flags, east[0], east[1], north[0], north[1]],
                )
            }
        };
    }
    let id = match rng.below(100) {
        0..=34 => 0x12c,                            // Thermik-Frame des Sensors
        35..=54 => 0x120 + rng.below(16) as u16,    // übrige Sensorwerte (Querneigung, Fahrt …)
        55..=64 => 0x410 + rng.below(0x3f0) as u16, // allgemeine Frames, auch Einstellungen
        65..=74 => 0x100 + rng.below(0x20) as u16,  // alte Sensorframes
        75..=82 => 0x140 + rng.below(16) as u16,    // GPS
        83..=89 => 0x200 + rng.below(0x10) as u16,  // alte Audio-/Bedienframes
        _ => rng.below(0x800) as u16,
    };
    let mut data = [0u8; 8];
    match rng.below(8) {
        0 => (),
        1 => data = [0xff; 8],
        2 | 3 => {
            data[0..4].copy_from_slice(&rng.float().to_le_bytes());
            data[4..8].copy_from_slice(&rng.float().to_le_bytes());
        }
        4 => {
            // Einstellungs-Frame mit der Kennung der Kreisflugpolare (0x10) und Zufallswerten
            data = rng.next().to_le_bytes();
            data[0] = 0x10;
            data[1] = 0;
        }
        5 => {
            // gültig aussehender Thermik-Frame mit beliebigem Zähler und Kernlage
            data = rng.next().to_le_bytes();
            data[3] = (data[3] & 0xf0) | 0x0f;
        }
        _ => data = rng.next().to_le_bytes(),
    }
    // überwiegend volle Länge, sonst jede von 0 bis 8
    let dlc = if rng.below(3) == 0 {
        rng.below(9) as usize
    } else {
        8
    };
    (id, data[..dlc].to_vec())
}

fn all_finite(a: &Advice) -> bool {
    [
        a.shift_right,
        a.shift_ahead,
        a.shift_m,
        a.shift_bearing,
        a.bank,
        a.bank_opt,
        a.band_lo,
        a.band_hi,
        a.radius,
        a.r_thermal,
        a.w0,
        a.confidence,
        a.climb_opt,
        a.loss,
        a.loss_bank,
        a.loss_shift,
        a.trend_ref_m,
    ]
    .iter()
    .all(|x| x.is_finite())
}

/// Was für jede Empfehlung gilt, gleich woher sie kommt
fn check(a: &Advice, what: &str) {
    assert!(all_finite(a), "{what}: nicht endlich: {a:?}");
    if a.status != Status::Ok {
        // ohne Empfehlung keine Zahl, kein Pfeil, keine Ampel
        assert!(
            !a.r_known && !a.has_shift && !a.shift_now && a.level == Level::Unknown,
            "{what}: Empfehlung ohne Zustand Ok: {a:?}"
        );
        assert_eq!((a.bank_opt_deg, a.loss_dm), (0, 0), "{what}: {a:?}");
    } else {
        assert!(
            (0..=90).contains(&a.bank_opt_deg) && (0..=999).contains(&a.loss_dm),
            "{what}: {a:?}"
        );
        assert!(a.loss >= 0.0 && a.radius > 0.0, "{what}: {a:?}");
    }
    if !matches!(a.status, Status::Ok | Status::Searching) {
        assert!(!a.stall_warning, "{what}: Warnung ohne Prüfung: {a:?}");
    }
}

fn draw_both(a: &Advice) {
    const MAIN: u8g2_fonts::FontRenderer =
        u8g2_fonts::FontRenderer::new::<u8g2_fonts::fonts::u8g2_font_fub30_tf>();
    const VALUE: u8g2_fonts::FontRenderer =
        u8g2_fonts::FontRenderer::new::<u8g2_fonts::fonts::u8g2_font_fub20_tr>();
    const LABEL: u8g2_fonts::FontRenderer =
        u8g2_fonts::FontRenderer::new::<u8g2_fonts::fonts::u8g2_font_fub11_tr>();
    let look = Look {
        main: &MAIN,
        value: &VALUE,
        label: &LABEL,
        shading: true,
    };
    let mut fb = Screen::<480, 480>::new();
    draw_advice(&mut fb, a, &look, 480).unwrap();
    draw_compact(
        &mut fb,
        a,
        &look,
        embedded_graphics::prelude::Point::new(240, 240),
        2.0,
    )
    .unwrap();
}

/// Läuft `job` in einem eigenen Faden und bricht mit dem letzten Stand ab, wenn er hängt
fn with_watchdog(name: &str, limit_s: u64, job: impl FnOnce(Arc<Mutex<String>>) + Send + 'static) {
    let last = Arc::new(Mutex::new(String::new()));
    let seen = last.clone();
    let (tx, rx) = std::sync::mpsc::channel();
    let handle = std::thread::spawn(move || {
        job(seen);
        let _ = tx.send(());
    });
    // `BC_FUZZ_GRENZE_S` verkürzt die Frist, um einen Hänger schnell einzugrenzen
    let limit_s = std::env::var("BC_FUZZ_GRENZE_S")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(limit_s);
    match rx.recv_timeout(std::time::Duration::from_secs(limit_s)) {
        Ok(()) => handle.join().unwrap(),
        Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
            let at = last.lock().map(|s| s.clone()).unwrap_or_default();
            if let Err(e) = handle.join() {
                let msg = e
                    .downcast_ref::<String>()
                    .cloned()
                    .or_else(|| e.downcast_ref::<&str>().map(|s| s.to_string()))
                    .unwrap_or_default();
                panic!("{name}: Panik bei {at}: {msg}");
            }
        }
        Err(_) => panic!(
            "{name}: hängt seit über {limit_s} s bei {}",
            last.lock().map(|s| s.clone()).unwrap_or_default()
        ),
    }
}

static STATUS_SEEN: [AtomicU64; 5] = [
    AtomicU64::new(0),
    AtomicU64::new(0),
    AtomicU64::new(0),
    AtomicU64::new(0),
    AtomicU64::new(0),
];

fn status_index(s: Status) -> usize {
    match s {
        Status::NoData => 0,
        Status::NotCircling => 1,
        Status::NoPolar => 2,
        Status::Searching => 3,
        Status::Ok => 4,
    }
}

/// Zufallsframes durch den ganzen Empfangsweg des Geräts
#[test]
fn zufallsframes_durch_den_controller() {
    with_watchdog("Zufallsframes", 900, |last| {
        let mut rng = Rng(0x0411_2026_1217_0001);
        let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
        let (p_idle, mut c_idle) = spsc_queue!(QIdleEvents);
        let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
        let (p_tx, mut c_tx) = spsc_queue!(QTxFrames<10>);
        let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
        let mut view = CoreView::new(Screen::<480, 480>::new(), &cm);
        let mut ms = 0u32;
        let mut short = 0u64;
        for n in 0..FRAMES {
            let (id, data) = random_frame(&mut rng);
            short += (data.len() < 8) as u64;
            if let Ok(mut s) = last.lock() {
                use std::fmt::Write;
                s.clear();
                let _ = write!(s, "Frame {n}: {id:#05x} {data:02x?}");
            }
            cc.read_can_frame(&mut cm, &classify(id, &data));
            // meist 1 ms weiter, manchmal eine Lücke bis über die Zeitgrenze des Empfangs
            ms += match rng.below(2000) {
                0 => 2500 + rng.below(3000) as u32,
                1..=20 => 100,
                _ => 1,
            };
            cc.tick_1ms(ms as u16, &mut cm);
            while c_tx.dequeue().is_some() {}
            while c_idle.dequeue().is_some() {}
            if n % 50 == 0 {
                // Zufallsframes verstellen auch Seiten, Flugzeugdaten und Flugzustand: Best Climb
                // bleibt gewählt, und alle 5000 Frames gelten wieder die Flugzeugdaten des Anfangs
                if n % 5000 == 0 {
                    cm.glider_data = CoreModel::new(&DEVICE_CONST, 0x1234_5678).glider_data;
                }
                cm.config.base_display = BaseDisplay::BestClimb;
                cm.config.center_circling = CenterView::from(7);
                check(&cm.calculated.best_climb, "Modell");
                // und unmittelbar aus dem Empfangszustand, auch wenn die Seite nicht läuft
                let fs = FlightState {
                    roll: cm.sensor.euler_roll.to_radians(),
                    heading: cm.sensor.euler_yaw.to_radians(),
                    tas: cm.sensor.airspeed.tas().to_m_s(),
                };
                let a = advise(
                    &cm.sensor.thermal,
                    cm.control.alive_ticks,
                    cc.polar.circle_polar().as_ref(),
                    &fs,
                );
                check(&a, "advise");
                STATUS_SEEN[status_index(a.status)].fetch_add(1, Ordering::Relaxed);
                if n % 1000 == 0 {
                    draw_both(&a);
                    draw_both(&cm.calculated.best_climb);
                }
            }
            if n % 20_000 == 0 {
                view.prepare(&mut cm);
                view.draw().unwrap();
            }
        }
        let seen: Vec<u64> = STATUS_SEEN
            .iter()
            .map(|c| c.load(Ordering::Relaxed))
            .collect();
        println!(
            "{FRAMES} Frames, davon {short} kürzer als 8 Byte; {ms} ms simuliert; Zustände \
             (keine Daten, kein Kreisflug, Polare fehlt, Suche, Ok): {seen:?}"
        );
        // Die Probe taugt nur, wenn sie jeden Zustand erreicht hat
        assert!(seen.iter().all(|c| *c > 0), "{seen:?}");
        assert!(short > FRAMES / 5);

        // Danach schweigt der Bus: nach spätestens 3 s steht „KEINE DATEN“ ohne Empfehlung
        cm.config.base_display = BaseDisplay::BestClimb;
        for _ in 0..3500 {
            ms += 1;
            cc.tick_1ms(ms as u16, &mut cm);
            while c_tx.dequeue().is_some() {}
        }
        let a = cm.calculated.best_climb;
        check(&a, "nach Stille");
        assert_eq!(a.status, Status::NoData, "{a:?}");
        assert!(!a.stall_warning);
        view.prepare(&mut cm);
        view.draw().unwrap();
    });
}

/// Der Fund des ersten Laufs als fester Fall: Ein endlicher Riesenwinkel im Frame „Querneigung /
/// Längsneigung“ (0x120, Bytes e5 44 be fd = −3,2e37 rad) hielt die Winkelnormierung in einer
/// Endlosschleife (`x + 2π == x`), das Gerät blieb stehen. Jetzt gilt der Wert als kein Winkel.
#[test]
fn riesenwinkel_haelt_das_geraet_nicht_an() {
    with_watchdog("Riesenwinkel", 20, |_| {
        let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
        let (p_idle, _c_idle) = spsc_queue!(QIdleEvents);
        let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
        let (p_tx, _c_tx) = spsc_queue!(QTxFrames<10>);
        let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
        for bad in [
            -3.2e37f32,
            3.2e37,
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
        ] {
            let mut d = bad.to_le_bytes().to_vec();
            d.extend_from_slice(&bad.to_le_bytes());
            cc.read_can_frame(&mut cm, &classify(0x120, &d));
            cc.read_can_frame(&mut cm, &classify(0x121, &d));
            assert!(cm.sensor.euler_roll.to_radians().is_nan(), "{bad}");
            assert!(cm.sensor.euler_pitch.to_radians().is_nan(), "{bad}");
            assert!(cm.sensor.euler_yaw.to_radians().is_nan(), "{bad}");
            // Mit einer solchen Querneigung gibt es weder Empfehlung noch Warnung
            let mut rx = ThermalRx::default();
            rx.receive(
                ThermalMsg {
                    w0: 3.0,
                    r: 110.0,
                    confidence: 0.9,
                    valid: true,
                    circling: true,
                    r_known: true,
                    polar_from_display: true,
                    counter: 1,
                    core_east: 30.0,
                    core_north: 0.0,
                },
                100,
            );
            let a = advise(
                &rx,
                100,
                Some(&POLAR),
                &FlightState {
                    roll: cm.sensor.euler_roll.to_radians(),
                    heading: cm.sensor.euler_yaw.to_radians(),
                    tas: 27.0,
                },
            );
            check(&a, "Riesenwinkel");
            assert_eq!(a.status, Status::Searching, "{a:?}");
            assert!(!a.stall_warning);
        }
        // gewöhnliche Winkel bleiben, was sie waren (auch mehrere Umdrehungen daneben)
        let mut d = 0.7f32.to_le_bytes().to_vec();
        d.extend_from_slice(&(-0.1f32 - 4.0 * core::f32::consts::PI).to_le_bytes());
        cc.read_can_frame(&mut cm, &classify(0x120, &d));
        assert_eq!(cm.sensor.euler_roll.to_radians(), 0.7);
        assert!((cm.sensor.euler_pitch.to_radians() + 0.1).abs() < 1e-4);
    });
}

/// Empfehlungen außerhalb des abgebildeten Flugbereichs gibt es nicht (Fund des ersten Laufs:
/// Verlust 385,9 m/s bei 68 rad „Querneigung“ und 477 m/s Aufwind)
#[test]
fn keine_empfehlung_ausserhalb_des_flugbereichs() {
    let msg = ThermalMsg {
        w0: 477.0,
        r: 126.7,
        confidence: 0.9,
        valid: true,
        circling: true,
        r_known: true,
        polar_from_display: true,
        counter: 1,
        core_east: 200.0,
        core_north: 1100.0,
    };
    let mut rx = ThermalRx::default();
    rx.receive(msg, 100);
    let fs = |roll: f32, tas: f32| FlightState {
        roll,
        heading: 0.3,
        tas,
    };
    for (roll, tas) in [
        (68.41, 27.0),
        (1.5, 27.0),
        (-1.5, 27.0),
        (0.7, 151.0),
        (0.7, 1.0e9),
    ] {
        let a = advise(&rx, 100, Some(&POLAR), &fs(roll, tas));
        check(&a, "außerhalb");
        assert_eq!(a.status, Status::Searching, "{roll} {tas}: {a:?}");
    }
    // im Flugbereich bleibt die Empfehlung, der angezeigte Verlust endet bei 99,9 m/s
    let a = advise(&rx, 100, Some(&POLAR), &fs(0.7, 27.0));
    check(&a, "innerhalb");
    assert_eq!((a.status, a.loss_dm), (Status::Ok, 999), "{a:?}");
    let mut b = a;
    settle(&a, &mut b);
    assert_eq!(b.loss_dm, 999);
}

/// Die Empfehlung selbst mit Zufallswerten in jedem Eingang, auch NaN und Unendlich
#[test]
fn zufallswerte_in_die_empfehlung() {
    with_watchdog("Zufallswerte", 600, |last| {
        let mut rng = Rng(0x0411_2026_1217_0002);
        let mut prev = Advice::default();
        let mut seen = [0u64; 5];
        let mut warned = 0u64;
        for n in 0..CALLS {
            let mut rx = ThermalRx::default();
            let now = rng.below(1 << 20) as u32;
            let msg = ThermalMsg {
                w0: rng.float(),
                r: rng.float(),
                confidence: if rng.below(3) == 0 { rng.float() } else { 0.9 },
                valid: rng.below(8) != 0,
                circling: rng.below(8) != 0,
                r_known: rng.below(4) != 0,
                polar_from_display: rng.below(2) == 0,
                counter: rng.below(16) as u8,
                core_east: rng.float(),
                core_north: rng.float(),
            };
            rx.receive(msg, now.wrapping_sub(rng.below(40) as u32));
            let polar = match rng.below(4) {
                0 => None,
                1 => Some(CirclePolar {
                    v_ms: rng.float(),
                    s_min: rng.float(),
                    a: rng.float(),
                    v_stall: rng.float(),
                }),
                _ => Some(POLAR),
            };
            let fs = FlightState {
                roll: if rng.below(3) == 0 { rng.float() } else { 0.7 },
                heading: rng.float(),
                tas: if rng.below(3) == 0 { rng.float() } else { 27.0 },
            };
            if n % 4096 == 0 {
                if let Ok(mut s) = last.lock() {
                    *s = format!("Aufruf {n}: {msg:?} {polar:?} {fs:?}");
                }
            }
            let mut a = advise(&rx, now, polar.as_ref(), &fs);
            check(&a, "advise");
            if a.stall_warning {
                warned += 1;
                // Die Warnung steht nur, wenn sie aus endlichen Zahlen gerechnet ist
                let p = polar.expect("Warnung ohne Polare");
                assert!(fs.roll.is_finite() && fs.tas.is_finite(), "{fs:?}");
                assert!(fs.tas < p.stall_speed(fs.roll) * STALL_MARGIN_WARN);
            }
            settle(&prev, &mut a);
            check(&a, "settle");
            seen[status_index(a.status)] += 1;
            if n % 500 == 0 {
                draw_both(&a);
            }
            prev = a;
        }
        println!("{CALLS} Aufrufe; Zustände {seen:?}; FAHRT {warned}");
        assert!(seen.iter().all(|c| *c > 1000), "{seen:?}");
        assert!(warned > 1000);
    });
}

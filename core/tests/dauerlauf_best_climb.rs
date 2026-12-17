//! Dauerlauf von Best Climb: sechs Stunden simulierte Zeit durch den ganzen Empfangsweg, mit
//! Geradeausflug, Kreisen, Sensorausfall und -neustart im Kreis, Wechsel Vario/Sollfahrt im
//! Kreis und Ballastwechsel (neue Polare).
//!
//! Verlangt wird: in jedem 10-Minuten-Umlauf dieselbe Zustandsfolge, kein Speicherzuwachs (der
//! Kern arbeitet ohne Freispeicher; gezählt wird jede Anforderung des Testprogramms), nach jedem
//! Ballastwechsel innerhalb von 6 s ein neuer Polaren-Frame an den Sensor.
//!
//! Dauer über `BC_DAUERLAUF_H` (Stunden simulierte Zeit, Vorgabe 6).

use corelib::best_climb::*;
use corelib::*;
use heapless::spsc::Queue;
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, AtomicUsize, Ordering};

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

/// Zählt belegte Bytes und Anforderungen des ganzen Testprogramms
struct Counting;
static LIVE: AtomicIsize = AtomicIsize::new(0);
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        LIVE.fetch_add(l.size() as isize, Ordering::Relaxed);
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size() as isize, Ordering::Relaxed);
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, new: usize) -> *mut u8 {
        LIVE.fetch_add(new as isize - l.size() as isize, Ordering::Relaxed);
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        System.realloc(p, l, new)
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

/// Einordnung der Kennung wie device/sim/src/hardware/can.rs
fn classify(id: u16, data: &[u8]) -> Frame {
    let can_frame = CanFrame::from_slice(id, data);
    if (0x120..=0x12f).contains(&id) {
        Frame::Specific(SpecificFrame {
            can_frame,
            specific_id: id & 0x0f,
            object_id: 2,
        })
    } else {
        Frame::Generic(GenericFrame {
            can_frame,
            generic_id: id & 0x0f,
        })
    }
}

fn two_f32(a: f32, b: f32) -> [u8; 8] {
    let mut d = [0u8; 8];
    d[0..4].copy_from_slice(&a.to_le_bytes());
    d[4..8].copy_from_slice(&b.to_le_bytes());
    d
}

/// Was der nachgestellte Sensor in einem Abschnitt des Umlaufs tut
#[derive(Clone, Copy, PartialEq, Debug)]
enum Phase {
    /// Geradeausflug, Sensor meldet „kein Kreisflug“
    Straight,
    /// Kreisflug, Schätzer hat noch keine Lösung
    Entering,
    /// Kreisflug mit gültiger Schätzung
    Circling,
    /// Sensor sendet gar nichts (Ausfall im Kreis)
    Silent,
}

/// Ein Umlauf dauert 600 s
const CYCLE_S: u32 = 600;

fn phase(s: u32) -> Phase {
    match s {
        0..=59 => Phase::Straight,
        60..=74 => Phase::Entering,
        75..=239 => Phase::Circling,
        240..=259 => Phase::Silent,
        260..=274 => Phase::Entering, // Sensor neu gestartet, Schätzer beginnt von vorn
        275..=479 => Phase::Circling,
        _ => Phase::Straight,
    }
}

/// Zustandsfolge eines Umlaufs, wie sie die Anzeige zeigen muss
const EXPECTED: [Status; 7] = [
    Status::NotCircling,
    Status::Searching,
    Status::Ok,
    Status::NoData,
    Status::Searching,
    Status::Ok,
    Status::NotCircling,
];

#[test]
fn sechs_stunden_mit_wechselnden_zustaenden() {
    let hours: f32 = std::env::var("BC_DAUERLAUF_H")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(6.0);
    let cycles = ((hours * 3600.0) as u32 / CYCLE_S).max(2);

    let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
    cm.config.base_display = BaseDisplay::BestClimb;
    cm.config.center_circling = CenterView::from(7);
    let (p_idle, mut c_idle) = spsc_queue!(QIdleEvents);
    let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
    let (p_tx, mut c_tx) = spsc_queue!(QTxFrames<10>);
    let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
    let mut view = CoreView::new(Screen::<480, 480>::new(), &cm);

    // Nachgestellter Sensor: Zähler des Thermik-Frames und die Polare, die er vom Display hat
    let mut counter = 0u8;
    let mut sensor_polar: Option<[u8; 6]> = None;
    let mut last_polar_tx: Option<[u8; 6]> = None;
    // Ballastwechsel: Zeitpunkt, bis ein Frame mit anderer Polare gesendet ist
    let mut ballast_change_ms: Option<u64> = None;
    let mut polar_delay_max_ms = 0u64;
    let mut polar_changes = 0u32;
    let mut polar_frames = 0u32;
    let mut mismatch_ms = 0u64;
    let mut v_stall_seen = [0.0f32; 2];
    let mut sink_seen = [0.0f32; 2];

    let mut seq = [Status::NoData; 16];
    let mut seq_len;
    let mut last_status;
    // Umschaltung Vario/Sollfahrt kommt in diesem Lauf vom Bus (Einstellung „CAN“)
    cm.control.vario_mode_control = 3u8.into(); // VarioModeControl::Can
    let mut ballast = false;
    let mut ballast_set_ms = 0u64;
    let mut warn_without_ballast = 0u64;
    let mut stf_in_circle_ticks = 0u32;
    let mut vario_in_circle_ticks = 0u32;
    let mut ok_ticks = 0u64;
    let mut warn_ticks = 0u64;
    let mut live_after_cycle = [0isize; 2];
    let mut allocs_after_first = 0usize;
    let mut ms = 0u64;

    for cycle in 0..cycles {
        seq_len = 0;
        last_status = None;
        for s in 0..CYCLE_S {
            let ph = phase(s);
            // Ballast: in jedem Umlauf einmal im Kreis umgestellt, abwechselnd 0 und 100 kg
            if s == 400 {
                let kg = if cycle % 2 == 0 { 100.0f32 } else { 0.0 };
                let mut d = [0u8; 8];
                d[0] = 2; // CanConfigId::WaterBallast
                d[4..8].copy_from_slice(&kg.to_le_bytes());
                cc.read_can_frame(&mut cm, &classify(0x412, &d));
                ballast_change_ms = Some(ms);
                ballast = kg > 0.0;
                ballast_set_ms = ms;
            }
            // Vario/Sollfahrt über CAN im Kreis: 300 s Sollfahrt, 330 s zurück
            if s == 300 || s == 330 {
                let d = [9u8, 0, (s == 300) as u8, 0, 0, 0, 0, 0];
                cc.read_can_frame(&mut cm, &classify(0x412, &d));
            }
            if s == 260 {
                // Neustart: Zähler von vorn, die Polare vom Display ist weg
                counter = 0;
                sensor_polar = None;
            }
            for tenth in 0..10u32 {
                if ph != Phase::Silent {
                    let t = (s * 10 + tenth) as f32 * 0.1;
                    let circling = ph != Phase::Straight;
                    let (roll, turn, tas) = if circling {
                        (0.72f32, 0.33f32, 28.0f32)
                    } else if s >= 520 {
                        (0.0, 0.0, 45.0) // Vorflug: schnell genug für Sollfahrt
                    } else {
                        (0.0, 0.0, 30.0)
                    };
                    let yaw = (turn * t) % core::f32::consts::TAU;
                    cc.read_can_frame(&mut cm, &classify(0x120, &two_f32(roll, 0.02)));
                    cc.read_can_frame(&mut cm, &classify(0x121, &two_f32(yaw, turn)));
                    cc.read_can_frame(&mut cm, &classify(0x122, &two_f32(tas, tas * 0.95)));
                    cc.read_can_frame(&mut cm, &classify(0x126, &two_f32(90_000.0, 1.1)));
                    // Thermik-Frame: Kern 40 m neben der Kreismitte, läuft mit dem Kurs um
                    let valid = ph == Phase::Circling;
                    let (e, n) = ((60.0 * yaw.sin()) as i16, (60.0 * yaw.cos()) as i16);
                    counter = (counter + 1) & 0x0f;
                    let flags = (valid as u8)
                        | (circling as u8) << 1
                        | (valid as u8) << 2
                        | (sensor_polar.is_some() as u8) << 3
                        | counter << 4;
                    let mut d = [60u8, 55, 230, flags, 0, 0, 0, 0];
                    d[4..6].copy_from_slice(&e.to_le_bytes());
                    d[6..8].copy_from_slice(&n.to_le_bytes());
                    cc.read_can_frame(&mut cm, &classify(0x12c, &d));
                }
                for _ in 0..100 {
                    ms += 1;
                    cc.tick_1ms(ms as u16, &mut cm);
                    while let Some(frame) = c_tx.dequeue() {
                        if let Frame::Generic(g) = frame {
                            let d = g.can_frame.data();
                            if g.generic_id == 2 && d.len() == 8 && d[0] == 0x10 && d[1] == 0 {
                                let mut p = [0u8; 6];
                                p.copy_from_slice(&d[2..8]);
                                polar_frames += 1;
                                if last_polar_tx.is_some() && last_polar_tx != Some(p) {
                                    polar_changes += 1;
                                    if let Some(t0) = ballast_change_ms.take() {
                                        polar_delay_max_ms = polar_delay_max_ms.max(ms - t0);
                                    }
                                }
                                last_polar_tx = Some(p);
                                if ph != Phase::Silent {
                                    sensor_polar = Some(p);
                                }
                            }
                        }
                    }
                    while c_idle.dequeue().is_some() {}
                }
                // Sensor und Display rechnen mit verschiedenen Polaren, solange der neue Frame
                // nicht angekommen ist
                let shown = cc.polar.circle_polar().and_then(|p| p.encode());
                if ph != Phase::Silent && sensor_polar.is_some() && shown != sensor_polar {
                    mismatch_ms += 100;
                }

                let a = cm.calculated.best_climb;
                for v in [a.bank, a.bank_opt, a.loss, a.radius, a.shift_m, a.climb_opt] {
                    assert!(v.is_finite(), "Umlauf {cycle}, {s} s: {a:?}");
                }
                if last_status != Some(a.status) {
                    assert!(seq_len < seq.len(), "Zustand flattert: {seq:?}");
                    seq[seq_len] = a.status;
                    seq_len += 1;
                    last_status = Some(a.status);
                }
                if a.status == Status::Ok {
                    ok_ticks += 1;
                    assert!(a.r_known && a.bank_opt_deg > 20 && a.bank_opt_deg < 70);
                }
                warn_ticks += a.stall_warning as u64;
                // ohne Wasser liegt 28 m/s bei 41° über der Warnschwelle (26,0 m/s), mit 100 kg
                // darunter (29,2 m/s); 2 s Frist, bis die Polare nach dem Ablassen neu steht
                let settled = ms - ballast_set_ms > 2000;
                if a.stall_warning && !ballast && settled {
                    warn_without_ballast += 1;
                }
                if ph == Phase::Circling && (305..330).contains(&s) {
                    stf_in_circle_ticks += (cm.control.vario_mode == VarioMode::SpeedToFly) as u32;
                    assert_eq!(a.status, Status::Ok, "Sollfahrt im Kreis, {s} s: {a:?}");
                }
                if ph == Phase::Circling && (335..400).contains(&s) {
                    vario_in_circle_ticks += (cm.control.vario_mode == VarioMode::Vario) as u32;
                }
            }
            if s == 390 || s == 470 {
                if let Some(p) = cc.polar.circle_polar() {
                    v_stall_seen[(s == 470) as usize ^ (cycle % 2) as usize] = p.v_stall;
                    sink_seen[(s == 470) as usize ^ (cycle % 2) as usize] = p.sink(0.72, 28.0);
                }
            }
            // einmal je Minute die ganze Ansicht
            if s % 60 == 30 {
                view.prepare(&mut cm);
                view.draw().unwrap();
            }
        }
        assert_eq!(&seq[..seq_len], &EXPECTED, "Umlauf {cycle}");
        if cycle == 0 {
            live_after_cycle[0] = LIVE.load(Ordering::Relaxed);
            allocs_after_first = ALLOCS.load(Ordering::Relaxed);
        }
    }
    live_after_cycle[1] = LIVE.load(Ordering::Relaxed);
    let allocs = ALLOCS.load(Ordering::Relaxed) - allocs_after_first;
    println!(
        "{cycles} Umläufe = {:.2} h simuliert, {ms} ms; Zustand Ok {:.0} s, FAHRT {:.0} s; \
         Polaren-Frames {polar_frames}, Polarenwechsel {polar_changes}, längste Zeit vom \
         Ballastwechsel bis zum neuen Frame {polar_delay_max_ms} ms, Sensor und Display mit \
         verschiedener Polare {:.1} s; Überziehgeschwindigkeit ohne/mit 100 kg Wasser \
         {:.2}/{:.2} m/s; Sollfahrt im Kreis {} Takte, Vario im Kreis {} Takte; Speicher belegt \
         nach dem 1. Umlauf {} Byte, am Ende {} Byte, Anforderungen dazwischen {allocs}",
        cycles as f32 * CYCLE_S as f32 / 3600.0,
        ok_ticks as f32 * 0.1,
        warn_ticks as f32 * 0.1,
        mismatch_ms as f32 * 0.001,
        v_stall_seen[0],
        v_stall_seen[1],
        stf_in_circle_ticks,
        vario_in_circle_ticks,
        live_after_cycle[0],
        live_after_cycle[1],
    );
    println!(
        "Eigensinken im Kreis (41°, 28 m/s) ohne/mit Wasser {:.3}/{:.3} m/s: Um die Differenz \
         liegt das Steigen der Luftmasse im Sensor daneben, solange er noch die alte Polare hat",
        sink_seen[0], sink_seen[1]
    );
    // kein Zuwachs: belegter Speicher nach dem ersten Umlauf gleich dem am Ende
    assert_eq!(live_after_cycle[0], live_after_cycle[1], "Speicherzuwachs");
    // jeder Umlauf nach dem ersten wechselt die Polare genau einmal
    assert_eq!(polar_changes, cycles, "Polarenwechsel");
    assert!(
        polar_delay_max_ms <= 6000,
        "neue Polare zu spät: {polar_delay_max_ms} ms"
    );
    assert!(polar_frames >= cycles * (CYCLE_S / 5 - 1));
    // Ballast hebt die Überziehgeschwindigkeit
    assert!(v_stall_seen[1] > v_stall_seen[0] * 1.02, "{v_stall_seen:?}");
    // Umschalten über CAN wirkt im Kreis, die Empfehlung bleibt dabei stehen (oben geprüft)
    assert!(stf_in_circle_ticks >= cycles * 200, "{stf_in_circle_ticks}");
    assert!(
        vario_in_circle_ticks >= cycles * 500,
        "{vario_in_circle_ticks}"
    );
    // Die Warnung folgt dem Ballast: nie ohne Wasser, mit Wasser bei derselben Fahrt schon
    assert_eq!(warn_without_ballast, 0, "FAHRT ohne Anlass");
    assert!(warn_ticks >= cycles as u64 * 300, "{warn_ticks}");
}

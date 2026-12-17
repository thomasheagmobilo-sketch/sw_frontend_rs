//! Vergleichsbild zum Simulator (device/sim): spielt ein Frame-Protokoll des Players
//! (`t_ms;kennung_hex;daten_hex`) mit simulierter Uhr durch Controller und Ansicht und
//! schreibt das Rohbild. So lässt sich ein Bild des laufenden Simulators Bildpunkt für
//! Bildpunkt mit dem Host-Renderer vergleichen.
//!
//! Auftrag über Umgebungsvariablen; ohne `SIM_FRAMES` gibt es nichts zu vergleichen:
//!   SIM_FRAMES  Protokolldatei des Players
//!   SIM_OUT     Ausgabedatei (480 × 480 RGB)
//!   SIM_CENTER  Zahl der Mitte im Kreisflug (7 = Best Climb), Vorgabe 7
//!   SIM_BASE    "bestclimb" zeigt die eigene Seite statt der Vario-Seite

use corelib::best_climb::*;
use corelib::*;
use heapless::spsc::Queue;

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

fn hex(s: &str) -> Vec<u8> {
    (0..s.len() / 2)
        .map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap())
        .collect()
}

#[test]
fn sim_vergleich() {
    let Ok(path) = std::env::var("SIM_FRAMES") else {
        println!("kein Auftrag (SIM_FRAMES fehlt)");
        return;
    };
    let center: u8 = std::env::var("SIM_CENTER")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(7);
    let frames: Vec<(u32, Frame)> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|l| {
            let f: Vec<&str> = l.split(';').collect();
            (
                f[0].parse().unwrap(),
                classify(u16::from_str_radix(f[1], 16).unwrap(), &hex(f[2])),
            )
        })
        .collect();
    assert!(!frames.is_empty());

    let mut cm = CoreModel::new(&DEVICE_CONST, 0x1234_5678);
    cm.config.center_circling = CenterView::from(center);
    if std::env::var("SIM_BASE").as_deref() == Ok("bestclimb") {
        cm.config.base_display = BaseDisplay::BestClimb;
    }
    let (p_idle, _c_idle) = spsc_queue!(QIdleEvents);
    let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
    let (p_tx, mut c_tx) = spsc_queue!(QTxFrames<10>);
    let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);

    // Der Simulator läuft schon einige Sekunden, bevor der Player beginnt
    const LEAD_MS: u32 = 3000;
    let end = frames.last().unwrap().0 + LEAD_MS;
    let mut next = 0;
    let mut polar_frames = 0;
    let mut last_shown: Option<[(i32, i32); 6]> = None;
    let mut switches = [(0u32, 0u32); 6];
    let mut last_shift_m = 0.0f32;
    let mut ok_samples = 0u32;
    // Der Simulator zeichnet etwa alle 30 ms; die Vario-Nadel läuft über diese Aufrufe nach
    let mut view = CoreView::new(Screen::<480, 480>::new(), &cm);
    for ms in 1..=end {
        while next < frames.len() && frames[next].0 + LEAD_MS <= ms {
            cc.read_can_frame(&mut cm, &frames[next].1);
            next += 1;
        }
        cc.tick_1ms(ms as u16, &mut cm);
        if ms % 100 == 0 {
            // Was die Anzeige schaltet: ohne Schaltabstand (aus den Messwerten) und wie gezeigt
            let a = cm.calculated.best_climb;
            let raw_level = if !a.r_known {
                Level::Unknown
            } else if a.loss < LOSS_GREEN {
                Level::Green
            } else if a.loss < LOSS_YELLOW {
                Level::Yellow
            } else {
                Level::Red
            };
            let raw_shift = a.shift_m >= SHIFT_MIN_M;
            let now = [
                (raw_level as i32, a.level as i32),
                (raw_shift as i32, a.has_shift as i32),
                (
                    (raw_shift && a.shift_bearing.abs() < SHIFT_NOW_HALF_WIDTH) as i32,
                    a.shift_now as i32,
                ),
                ((a.bank_opt / DEG + 0.5) as i32, a.bank_opt_deg as i32),
                ((a.loss * 10.0 + 0.5) as i32, a.loss_dm as i32),
                // Tendenz des Kernabstands: roh die Richtung der Änderung seit dem letzten Takt
                ((a.shift_m < last_shift_m) as i32, a.trend as i32),
            ];
            last_shift_m = a.shift_m;
            if a.status == Status::Ok {
                ok_samples += 1;
                if let Some(last) = last_shown {
                    for k in 0..6 {
                        switches[k].0 += (now[k].0 != last[k].0) as u32;
                        switches[k].1 += (now[k].1 != last[k].1) as u32;
                    }
                }
                last_shown = Some(now);
            } else {
                last_shown = None;
            }
        }
        if ms % 30 == 0 {
            view.prepare(&mut cm);
            view.draw().unwrap();
        }
        while let Some(frame) = c_tx.dequeue() {
            if let Frame::Generic(g) = frame {
                if g.can_frame.data().first() == Some(&0x10) {
                    polar_frames += 1;
                    println!(
                        "polarenframe {ms} {:02x?} dichte {:.4}",
                        g.can_frame.data(),
                        cm.sensor.density.to_kg_m3()
                    );
                }
            }
        }
    }
    let adv = cm.calculated.best_climb;
    println!(
        "wechsel in {:.0} s Empfehlung (roh/gezeigt): ampel {:?} pfeil {:?} jetzt {:?} soll {:?} verlust {:?} tendenz {:?}",
        ok_samples as f32 / 10.0,
        switches[0],
        switches[1],
        switches[2],
        switches[3],
        switches[4],
        switches[5]
    );
    let polar = cc.polar.circle_polar();
    println!("polare {polar:?} gesendet {polar_frames}");
    println!(
        "zustand pilot={:.1} ballast={:.1} leer={:.1} muster={} dichte={:.4} bugs={:.4}",
        cm.glider_data.pilot_weight.to_kg(),
        cm.glider_data.water_ballast.to_kg(),
        cm.glider_data.basic_glider_data.empty_mass,
        cm.config.glider_idx,
        cm.sensor.density.to_kg_m3(),
        cm.glider_data.bugs()
    );
    if let Some(p) = polar {
        println!("optimum {:.3}", optimum(&p, 3.0, 110.0).bank / DEG);
    }
    println!(
        "kreisflug {} status {:?} bank {:.4} opt {:.4} band {:.4}..{:.4} verlust {:.4} shift {:.1}/{:.1} now {} level {:?}",
        cm.control.fly_mode == FlyMode::Circling,
        adv.status,
        adv.bank / DEG,
        adv.bank_opt / DEG,
        adv.band_lo / DEG,
        adv.band_hi / DEG,
        adv.loss,
        adv.shift_right,
        adv.shift_ahead,
        adv.shift_now,
        adv.level
    );
    view.prepare(&mut cm);
    view.draw().unwrap();
    let fb = view.display;
    if let Ok(out) = std::env::var("SIM_OUT") {
        let mut raw = Vec::with_capacity(480 * 480 * 3);
        for c in &fb.px {
            let rgb = embedded_graphics::pixelcolor::Rgb888::from(*c);
            use embedded_graphics::prelude::RgbColor;
            raw.extend_from_slice(&[rgb.r(), rgb.g(), rgb.b()]);
        }
        std::fs::write(out, raw).unwrap();
    }
}

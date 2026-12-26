//! Fund 29: Fahrwerkswarnung liegt in der Bildschirmmitte (nicht in der Kreismitte).
//! Gemeinsame Prüfung für die drei Bildschirmgrößen; jede Testdatei bindet ihre dev_const.rs ein.
use corelib::*;
use embedded_graphics::prelude::*;
use heapless::spsc::Queue;

use crate::seiten::{circling_model_of, draw_on};

/// Echter Weg: Schalterstellungen über GearAlarmControl; ticks bestimmt das Blinken des Bildes
fn alarm<const W: usize, const H: usize>(device: &'static DeviceConst, ticks: u32) -> Vec<Colors> {
    let mut cm = circling_model_of(device);
    cm.control.alive_ticks = ticks;
    let (p_idle, _c_idle) = spsc_queue!(QIdleEvents);
    let (_p_pers, c_pers) = spsc_queue!(QPersistenceItems);
    let (p_tx, _c_tx) = spsc_queue!(QTxFrames<10>);
    let mut cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
    cc.gear_alarm_control.set_gear_pin_function(1.into());
    cc.gear_alarm_control.set_airbrakes_pin_function(1.into());
    cc.gear_alarm_control
        .set_gear_pin_state(&mut cm, PinState::Low);
    assert!(cc
        .gear_alarm_control
        .set_airbrakes_pin_state(&mut cm, PinState::Low));
    draw_on::<W, H>(&mut cm).px
}

pub fn check<const W: usize, const H: usize>(device: &'static DeviceConst, tag: &str) {
    let (text, both) = (alarm::<W, H>(device, 100), alarm::<W, H>(device, 110));
    let col = circling_model_of(device).palette().signal.alarm;
    let bb = |f: &dyn Fn(usize) -> bool| {
        let xs: Vec<usize> = (0..W * H).filter(|i| f(*i)).map(|i| i % W).collect();
        (*xs.iter().min().unwrap(), *xs.iter().max().unwrap())
    };
    let t = bb(&|i| text[i] == col);
    let g = bb(&|i| both[i] != text[i]);
    let w = device
        .big_font
        .get_rendered_dimensions(
            "Landing Gear",
            Point::zero(),
            u8g2_fonts::types::VerticalPosition::Center,
        )
        .unwrap()
        .bounding_box
        .unwrap()
        .size
        .width;
    let (mt, mg) = ((t.0 + t.1) as i32 / 2, (g.0 + g.1) as i32 / 2);
    assert!(
        (t.1 - t.0 + 1) as u32 + 3 >= w,
        "{tag}: Text abgeschnitten: {t:?} statt Breite {w}"
    );
    let m = W as i32 / 2;
    assert!(
        (mt - m).abs() < 6 && (mg - m).abs() < 6,
        "{tag}: nicht mittig: Text {mt}, Bild {mg}, Mitte {m}"
    );
}

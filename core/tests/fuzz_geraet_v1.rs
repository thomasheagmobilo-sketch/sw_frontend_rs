//! Zufallsprobe des ganzen Geräts, siehe geraet/mod.rs
#![allow(dead_code)]
use corelib::{HwVersion, SwVersion};

mod geraet;
mod seiten;

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [1, 0, 0, 0],
};

#[allow(unused_imports)]
#[rustfmt::skip]
#[path = "../../device/larus_frontend_v1/src/dev_const.rs"]
mod dev_const;
pub const BREITE: usize = 240;
pub const HOEHE: usize = 320;

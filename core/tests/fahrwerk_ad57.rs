//! Fund 29: Lage der Fahrwerkswarnung auf ad57 (227 x 285)
use corelib::*;

mod fahrwerk_mitte;
mod seiten;

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [1, 0, 0, 0],
};

#[allow(dead_code, unused_imports)]
#[rustfmt::skip]
#[path = "../../device/air_avionics_ad57/src/dev_const.rs"]
mod dev_const;

#[test]
fn fahrwerkswarnung_in_der_bildschirmmitte() {
    fahrwerk_mitte::check::<227, 285>(&dev_const::DEVICE_CONST, "ad57");
}

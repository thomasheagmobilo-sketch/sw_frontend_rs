//! Fund 29: Lage der Fahrwerkswarnung auf v1 (240 x 320)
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
#[path = "../../device/larus_frontend_v1/src/dev_const.rs"]
mod dev_const;

#[test]
fn fahrwerkswarnung_in_der_bildschirmmitte() {
    fahrwerk_mitte::check::<240, 320>(&dev_const::DEVICE_CONST, "v1");
}

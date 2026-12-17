//! Vario-Seite mit der Mitte „Best Climb“ auf dem Gerät v1 (240 × 320)

use corelib::*;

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
fn mitte_ueberdeckt_nichts() {
    seiten::check_small::<240, 320>(&dev_const::DEVICE_CONST, "v1");
}

#[test]
fn mitte_tendenz_als_form() {
    seiten::check_trend::<240, 320>(&dev_const::DEVICE_CONST, "v1");
}

#[test]
fn mitte_kreise_hell() {
    seiten::check_circles::<240, 320>(&dev_const::DEVICE_CONST, "v1");
}

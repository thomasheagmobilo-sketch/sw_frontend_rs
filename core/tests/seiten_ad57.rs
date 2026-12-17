//! Vario-Seite mit der Mitte „Best Climb“ auf dem Gerät ad57 (227 × 285)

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
#[path = "../../device/air_avionics_ad57/src/dev_const.rs"]
mod dev_const;

#[test]
fn mitte_ueberdeckt_nichts() {
    seiten::check_small::<227, 285>(&dev_const::DEVICE_CONST, "ad57");
}

#[test]
fn mitte_tendenz_als_form() {
    seiten::check_trend::<227, 285>(&dev_const::DEVICE_CONST, "ad57");
}

#[test]
fn mitte_kreise_hell() {
    seiten::check_circles::<227, 285>(&dev_const::DEVICE_CONST, "ad57");
}

//! Version 0.4.1.1: Anzeige und Reihenfolge gegenüber anderen Ständen.
//! Die Versionsdatei des Geräts v2 wird direkt eingebunden, damit der Test die echte Zahl prüft.

use corelib::*;

#[allow(dead_code)]
#[path = "../../device/larus_frontend_v2/src/utils/version.rs"]
mod version;
#[allow(dead_code)]
#[path = "../../device/air_avionics_ad57/src/utils/version.rs"]
mod version_ad57;
#[allow(dead_code)]
#[path = "../../device/larus_frontend_v1/src/utils/version.rs"]
mod version_v1;

const fn sw(a: u8, b: u8, c: u8, d: u8) -> SwVersion {
    SwVersion {
        version: [a, b, c, d],
    }
}

#[test]
fn anzeige_und_reihenfolge() {
    let this = version::SW_VERSION;
    assert!(this == version_v1::SW_VERSION && this == version_ad57::SW_VERSION);
    assert_eq!(this.as_string().as_str(), "v0.4.1.1");
    assert_eq!(version::GIT_TAG_INFO, "v0.4.1.1");
    // Ein Update wird nur angenommen, wenn das Bild neuer ist als die laufende Firmware
    assert!(
        this > sw(0, 4, 1, 0),
        "nicht neuer als das offizielle v0.4.1"
    );
    assert!(
        this < sw(0, 4, 2, 0),
        "ein späteres 0.4.2 muss sich einspielen lassen"
    );
    // Zwischenstände des Hauptzweigs tragen den Commit-Zähler an vierter Stelle und gelten als neuer
    assert!(this < sw(0, 4, 1, 33));
    // Freischaltzahl für den Vereinsmodus (Menü): hängt an der Version
    assert_eq!(this.lower_as_u16(), 4101);
}

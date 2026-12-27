//! Bildplanung: Dauert das Zeichnen länger als ein Bildtakt, darf die Hauptschleife nicht
//! verhungern. Sie füttert den Wachhund; ohne sie startet das Gerät nach einer Sekunde neu.

use corelib::FramePacer;

/// Zeichnet `n` Bilder mit der Zeichendauer `draw_us(bild)`. Ein Termin in der Vergangenheit
/// beginnt sofort, wie bei RTIC. Liefert (Dauer insgesamt, Zeit der Hauptschleife, längste Zeit
/// ohne Hauptschleife).
fn lauf(n: u32, draw_us: impl Fn(u32) -> u64) -> (u64, u64, u64) {
    let start = 7_000_000;
    let mut pacer = FramePacer::new(start, 20);
    let (mut now, mut idle, mut busy, mut longest) = (start, 0, 0, 0);
    for i in 0..n {
        now += draw_us(i);
        busy += draw_us(i);
        longest = longest.max(busy);
        let next = pacer.next(now);
        if next > now {
            idle += next - now;
            busy = 0;
            now = next;
        }
    }
    (now - start, idle, longest)
}

#[test]
fn schnelles_zeichnen_haelt_den_bildtakt() {
    let (total, _, _) = lauf(200, |_| 20_000);
    assert_eq!(total, 200 * 50_000);
    // ein einzelnes langes Bild innerhalb des Takts verschiebt nichts
    let (total, _, _) = lauf(200, |i| if i == 50 { 44_000 } else { 10_000 });
    assert_eq!(total, 200 * 50_000);
}

#[test]
fn langsames_zeichnen_laesst_der_hauptschleife_zeit() {
    let (_, idle, longest) = lauf(200, |_| 80_000);
    assert!(idle >= 200 * FramePacer::MIN_PAUSE_US, "nur {idle} µs");
    assert_eq!(longest, 80_000);
}

#[test]
fn nach_einer_stockung_wird_nichts_nachgeholt() {
    let (_, _, longest) = lauf(200, |i| if i == 10 { 700_000 } else { 48_000 });
    assert_eq!(longest, 700_000, "Rückstand wurde ohne Pause aufgeholt");
}

//! Gruppe B, Gerät ad57: führt die echte Leerlaufschleife auf dem Rechner aus (Funde 10/33, 39).
//! Nachgestellt sind nur Peripherie und `wfi` (bricht die Endlosschleife ab).
#![allow(dead_code)]

use corelib::*;
use heapless::spsc::Queue;
use std::cell::Cell;
use std::panic::{catch_unwind, AssertUnwindSafe};

pub const SW_VERSION: SwVersion = SwVersion {
    version: [0, 4, 1, 1],
};
pub const HW_VERSION: HwVersion = HwVersion {
    version: [1, 0, 0, 0],
};

#[allow(unused_imports)]
#[rustfmt::skip]
#[path = "../../device/air_avionics_ad57/src/dev_const.rs"]
mod dev_const;

const WFI: &str = "wfi";
thread_local! {
    static WRITE_FAILS: Cell<u32> = const { Cell::new(0) };
    static FED: Cell<u32> = const { Cell::new(0) };
}

pub mod driver {
    use corelib::{CoreError, EepromTrait, Event};
    pub type QEvents = heapless::mpmc::MpMcQueue<Event, 8>;
    pub fn delay_ms(_: u32) {}
    pub struct Storage(pub Vec<u8>);
    impl EepromTrait for Storage {
        fn write_byte(&mut self, a: u32, d: u8) -> Result<(), CoreError> {
            self.write_page(a, &[d])
        }
        fn write_page(&mut self, a: u32, d: &[u8]) -> Result<(), CoreError> {
            if super::WRITE_FAILS.with(|f| f.get()) > 0 {
                super::WRITE_FAILS.with(|f| f.set(f.get() - 1));
                return Err(CoreError::EepromOrI2c1); // wie driver/eeprom.rs bei NACK
            }
            self.0[a as usize..a as usize + d.len()].copy_from_slice(d);
            Ok(())
        }
        fn read_byte(&mut self, a: u32) -> Result<u8, CoreError> {
            Ok(self.0[a as usize])
        }
        fn read_data(&mut self, a: u32, d: &mut [u8]) -> Result<(), CoreError> {
            d.copy_from_slice(&self.0[a as usize..a as usize + d.len()]);
            Ok(())
        }
    }
}
pub fn install_and_restart() {}
pub fn update_available() -> Option<SwVersion> {
    None
}
pub struct ResetWatch;
impl ResetWatch {
    pub fn init() -> Option<&'static mut ResetWatch> {
        None
    }
    pub fn date_time(&mut self) -> &mut DateTime {
        unreachable!()
    }
}

#[allow(clippy::empty_loop)] // Gerätecode: wartet auf den Watchdog
mod idle {
    pub mod stm32f4xx_hal {
        pub mod timer {
            pub mod monotonic {
                pub mod fugit {
                    pub trait ExtU32 {
                        fn millis(self) -> u32;
                    }
                    impl ExtU32 for u32 {
                        fn millis(self) -> u32 {
                            self
                        }
                    }
                }
            }
        }
        pub mod watchdog {
            pub struct IndependentWatchdog;
            impl IndependentWatchdog {
                pub fn start(&mut self, _ms: u32) {}
                pub fn feed(&mut self) {
                    crate::FED.with(|f| f.set(f.get() + 1));
                }
            }
        }
    }
    mod rtic {
        pub mod export {
            pub fn wfi() {
                std::panic::panic_any(crate::WFI)
            }
        }
    }
    include!("../../device/air_avionics_ad57/src/idle_loop.rs");
}
use idle::{stm32f4xx_hal::watchdog::IndependentWatchdog, IdleLoop};

/// Leerlauf bis zum nächsten `wfi`; Err = Text einer echten Panik
fn run_idle(idle: &mut IdleLoop) -> Result<(), String> {
    let e = match catch_unwind(AssertUnwindSafe(|| {
        idle.idle_loop();
    })) {
        Ok(_) => unreachable!(),
        Err(e) => e,
    };
    match e.downcast_ref::<&str>() {
        Some(s) if *s == WFI => Ok(()),
        Some(s) => Err(s.to_string()),
        None => Err(e.downcast_ref::<String>().cloned().unwrap_or_default()),
    }
}

struct Rig {
    cm: CoreModel,
    cc: CoreController,
    idle: IdleLoop,
    q: &'static driver::QEvents,
    tx: Box<dyn FnMut() -> Option<Frame>>,
    ms: u32,
}

const UUID: u32 = 0x1234_5678;

fn rig() -> Rig {
    rig_with(Some(
        Eeprom::new(driver::Storage(vec![0; 8192]), |_| false)
            .ok()
            .unwrap(),
    ))
}
fn rig_with(eeprom: Option<Eeprom<driver::Storage>>) -> Rig {
    let mut cm = CoreModel::new(&dev_const::DEVICE_CONST, UUID);
    let (p_idle, c_idle) = Box::leak(Box::new(QIdleEvents::new())).split();
    let (p_pers, c_pers) = Box::leak(Box::new(QPersistenceItems::new())).split();
    let q_tx: &'static mut QTxFrames<10> = Box::leak(Box::new(Queue::new()));
    let (p_tx, mut c_tx) = q_tx.split();
    let q: &'static driver::QEvents = Box::leak(Box::new(driver::QEvents::new()));
    let cc = CoreController::new(&mut cm, p_idle, c_pers, p_tx);
    let idle = IdleLoop::new(eeprom, c_idle, p_pers, q, IndependentWatchdog);
    Rig {
        cm,
        cc,
        idle,
        q,
        tx: Box::new(move || c_tx.dequeue()),
        ms: 0,
    }
}

impl Rig {
    /// wie DevController::tick_1ms samt Leerlauf
    fn run_ms(&mut self, n: u32) {
        for _ in 0..n {
            self.ms += 1;
            while let Some(e) = self.q.dequeue() {
                self.cc.event_handler(e, &mut self.cm);
            }
            self.cc.tick_1ms(self.ms as u16, &mut self.cm);
            while (self.tx)().is_some() {}
            if self.ms % 10 == 0 {
                self.cc.send_idle_event(IdleEvent::FeedTheDog);
                run_idle(&mut self.idle).unwrap();
            }
        }
    }
    fn update_init(&mut self) {
        let u = UUID.to_le_bytes();
        let d = [1, 0x00, 0x00, 0x04, u[0], u[1], u[2], u[3]]; // 256 KiB
        let f = Frame::generic(
            CanFrame::from_slice(0, &d),
            GenericId::BinaryTransferTD as u16,
        );
        self.cc.read_can_frame(&mut self.cm, &f);
    }
    fn blocked(&self) -> bool {
        // Overlay1Display ist nicht öffentlich: Vergleich mit einem frischen Modell (None)
        let fresh = CoreModel::new(&dev_const::DEVICE_CONST, UUID);
        std::mem::discriminant(&self.cm.config.overlay1_display)
            != std::mem::discriminant(&fresh.config.overlay1_display)
    }
}

/// Quiet-Hook: der Stub-Abbruch soll das Protokoll nicht füllen
fn quiet() {
    std::panic::set_hook(Box::new(|i| {
        if i.payload().downcast_ref::<&str>() != Some(&WFI) {
            eprintln!("PANIK {i}");
        }
    }));
}

/// Fund 39: nach UpdateInit meldet das Gerät den Fehlschlag, das Vollbild lässt sich quittieren.
#[test]
fn n39_ad57_update_init_blockiert_nicht_dauerhaft() {
    quiet();
    let mut r = rig();
    r.run_ms(10_000);
    assert!(!r.blocked());
    r.update_init();
    assert!(r.blocked());
    r.run_ms(3000);
    assert!(
        r.cm.fw_update.state == DeviceEvent::UploadFailed,
        "Fehlschlag nicht gemeldet"
    );
    r.cc.event_handler(Event::KeyItem(KeyEvent::BtnEnc), &mut r.cm);
    r.run_ms(1000);
    assert!(!r.blocked(), "Update-Vollbild bleibt, Tasten wirkungslos");
}

/// Fund 39: alle drei Flash-Vorgänge werden sofort als fehlgeschlagen gemeldet.
#[test]
fn n39_ad57_flash_vorgaenge_melden_fehlschlag() {
    quiet();
    let mut r = rig();
    r.cc.send_idle_event(IdleEvent::FlashErase(1024));
    r.cc.send_idle_event(IdleEvent::FlashWrite(0, &[]));
    r.cc.send_idle_event(IdleEvent::FlashCheckCrc(1024, 0));
    assert_eq!(run_idle(&mut r.idle), Ok(()));
    let mut e = vec![];
    while let Some(x) = r.q.dequeue() {
        e.push(x);
    }
    let has = |d: DeviceEvent| {
        e.iter()
            .any(|x| matches!(x, Event::DeviceItem(y) if *y == d))
    };
    assert!(
        has(DeviceEvent::FlashEraseFinish(false)),
        "Löschen nicht als fehlgeschlagen gemeldet"
    );
    assert!(
        has(DeviceEvent::FlashWriteFinish(false)),
        "Schreiben nicht als fehlgeschlagen gemeldet"
    );
    assert!(
        has(DeviceEvent::FlashCrcOk(false)),
        "CRC nicht als fehlgeschlagen gemeldet"
    );
}

/// Fund 10/33: ein einzelner Schreibfehler darf keine Panik auslösen und wird wiederholt.
#[test]
fn n10_schreibfehler_ohne_panik_und_mit_wiederholung() {
    quiet();
    let mut r = rig();
    let item = PersistenceItem::from_u8(PersistenceId::Volume, 7);
    r.cc.send_idle_event(IdleEvent::SetEepromItem(item));
    assert_eq!(run_idle(&mut r.idle), Ok(()));
    WRITE_FAILS.with(|f| f.set(2)); // zwei Fehlversuche, der dritte gelingt
    r.cc.send_idle_event(IdleEvent::SetEepromItem(item));
    assert_eq!(run_idle(&mut r.idle), Ok(()));
    assert_eq!(
        WRITE_FAILS.with(|f| f.get()),
        0,
        "Fehlversuche nicht verbraucht"
    );
}

/// Fund 10/33: dauerhafter Fehler beim Schreiben und Löschen: keine Panik, Hund wird gefüttert.
#[test]
fn n10_dauerhafter_fehler_ohne_panik_hund_gefuettert() {
    quiet();
    let mut r = rig();
    let item = PersistenceItem::from_u8(PersistenceId::Volume, 7);
    let fed = FED.with(|f| f.get());
    WRITE_FAILS.with(|f| f.set(1000));
    r.cc.send_idle_event(IdleEvent::SetEepromItem(item));
    assert_eq!(run_idle(&mut r.idle), Ok(()), "Schreiben");
    assert!(
        FED.with(|f| f.get()) >= fed + 3,
        "Hund nicht je Versuch gefüttert"
    );
    r.cc.send_idle_event(IdleEvent::ClearEepromItems(&[
        PersistenceId::Volume,
        PersistenceId::McCready,
    ]));
    assert_eq!(run_idle(&mut r.idle), Ok(()), "Löschen");
}

/// Fund 10/33: fehlt der EEPROM beim Start, läuft das Gerät mit Standardwerten weiter.
#[test]
fn n10_ohne_eeprom_laeuft_das_geraet_weiter() {
    quiet();
    let mut r = rig_with(None);
    let item = PersistenceItem::from_u8(PersistenceId::Volume, 7);
    r.cc.send_idle_event(IdleEvent::SetEepromItem(item));
    r.cc.send_idle_event(IdleEvent::ClearEepromItems(&[PersistenceId::Volume]));
    r.cc.send_idle_event(IdleEvent::RestoreEepromItems);
    r.cc.send_idle_event(IdleEvent::RestoreToSandardProfile);
    assert_eq!(run_idle(&mut r.idle), Ok(()));
    r.run_ms(2000);
}

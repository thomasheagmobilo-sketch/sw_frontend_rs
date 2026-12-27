//! Gruppe B, Gerät ad57: führt die echte Leerlaufschleife auf dem Rechner aus (Funde 10/33, 39).
//! Nachgestellt sind nur Peripherie und `wfi` (bricht die Endlosschleife ab).
#![allow(dead_code)]

use corelib::*;
use heapless::spsc::Queue;
use std::cell::{Cell, RefCell};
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
    static ABLAUF: RefCell<Vec<&'static str>> = const { RefCell::new(vec![]) };
    static REGLER: RefCell<Option<Box<dyn FnMut() -> bool>>> = const { RefCell::new(None) };
    static HUND_BEISST: Cell<bool> = const { Cell::new(false) };
    static UPDATE: Cell<bool> = const { Cell::new(false) };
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
    ABLAUF.with(|a| a.borrow_mut().push("suche"));
    UPDATE.with(|u| u.get()).then_some(SW_VERSION)
}
pub struct ResetWatch;
impl ResetWatch {
    // Gleiche Signatur wie log::new() im Gerätecode
    #[allow(clippy::new_ret_no_self)]
    pub fn new() {
        ABLAUF.with(|a| a.borrow_mut().push("log"));
    }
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
                pub fn start(&mut self, _ms: u32) {
                    if crate::HUND_BEISST.with(|h| h.get()) {
                        std::panic::panic_any(crate::WFI)
                    }
                    crate::ABLAUF.with(|a| a.borrow_mut().push("hund"));
                }
                pub fn feed(&mut self) {
                    crate::FED.with(|f| f.set(f.get() + 1));
                }
            }
        }
    }
    mod rtic {
        pub mod export {
            pub fn wfi() {
                // Mit Regler: Die Hauptschleife läuft weiter, solange er `true` liefert
                let weiter = crate::REGLER.with(|r| r.borrow_mut().as_mut().is_some_and(|f| f()));
                if !weiter {
                    std::panic::panic_any(crate::WFI)
                }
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
                ALL_TASKS_ALIVE.set();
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
    r.cc.send_idle_event(IdleEvent::RestoreEepromItems(0));
    r.cc.send_idle_event(IdleEvent::RestoreToSandardProfile);
    assert_eq!(run_idle(&mut r.idle), Ok(()));
    r.run_ms(2000);
}

/// Ein gescheiterter Eintrag in PANIC.LOG hält die Karte belegt: Erst nach dem Update suchen, dann
/// schreiben, und erst danach den Wachhund starten (eine gestörte Karte braucht über eine Sekunde).
/// Mit wartendem Update läuft kein Wachhund.
#[test]
fn start_sucht_zuerst_das_update() {
    quiet();
    let ablauf = || ABLAUF.with(|a| a.take());
    let _r = rig();
    assert_eq!(ablauf(), ["suche", "log", "hund"]);
    UPDATE.with(|u| u.set(true));
    let _r = rig();
    assert_eq!(ablauf(), ["suche", "log"]);
}

/// Auch ohne EEPROM meldet die Hauptschleife das Ende des Ladens, und zwar mit der Nummer des
/// letzten Auftrags. Sonst hielte der Regler das Speichern auf.
#[test]
fn ende_des_ladens_wird_gemeldet() {
    quiet();
    for leer in [false, true] {
        let r = if leer { rig_with(None) } else { rig() };
        let Rig {
            mut cm,
            mut cc,
            mut idle,
            ..
        } = r;
        let mut ms = 0u16;
        REGLER.with(|f| {
            *f.borrow_mut() = Some(Box::new(move || {
                ms += 1;
                cc.tick_1ms(ms, &mut cm);
                if ms == 500 {
                    persist::user_profile(&mut cm, &mut cc);
                    let wert = Variant::F32(1.3);
                    persist::persist_set(&mut cc, &mut cm, wert, PersistenceId::Bugs, Echo::Nmea);
                }
                if ms == 1500 {
                    assert!(cc.pers_vals.is_empty(), "leer: {leer}");
                    assert_eq!(cm.glider_data.bugs(), 1.3);
                }
                ms < 1500
            }))
        });
        let ende = run_idle(&mut idle);
        REGLER.with(|f| f.take());
        assert_eq!(ende, Ok(()));
    }
}

/// Mit wartendem Update läuft kein Wachhund: Ein verlangter Neustart muss ihn erst starten, sonst
/// steht das Gerät für immer.
#[test]
fn neustart_auch_mit_wartendem_update() {
    quiet();
    let (fertig, warte) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        UPDATE.with(|u| u.set(true));
        let mut r = rig();
        HUND_BEISST.with(|h| h.set(true));
        r.cc.send_idle_event(IdleEvent::ResetDevice(ResetReason::DoUpdate));
        let _ = fertig.send(run_idle(&mut r.idle));
    });
    let ende = warte.recv_timeout(std::time::Duration::from_secs(20));
    assert_eq!(ende, Ok(Ok(())), "kein Neustart");
}

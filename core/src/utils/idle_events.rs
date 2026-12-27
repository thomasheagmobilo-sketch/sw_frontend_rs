use crate::{DateTime, PersistenceId, PersistenceItem};
use core::sync::atomic::{AtomicBool, Ordering};
use heapless::spsc::{Consumer, Producer, Queue};

/// Alle Tasks leben: Die Hauptschleife darf den Wachhund füttern.
///
/// Gemeldet wird, sobald sich jeder Task seit der letzten Meldung einmal gerührt hat. Bewusst kein
/// `IdleEvent`: Die Meldungen füllten die Warteschlange, sobald die Hauptschleife auf das EEPROM
/// wartete (10 ms je Seite); Aufträge wie der Profilwechsel gingen dann verloren.
pub struct AliveFlag(AtomicBool);

pub static ALL_TASKS_ALIVE: AliveFlag = AliveFlag(AtomicBool::new(false));

impl AliveFlag {
    pub fn set(&self) {
        self.0.store(true, Ordering::Relaxed);
    }
    /// Liefert die Meldung einmal; bis zur nächsten gilt wieder "unbekannt"
    pub fn take(&self) -> bool {
        self.0.swap(false, Ordering::Relaxed)
    }
}

#[derive(Debug, Copy, Clone)]
pub enum IdleEvent {
    SetEepromItem(PersistenceItem),
    ClearEepromItems(&'static [PersistenceId]),
    /// Alle Einstellungen laden. Danach schickt die Hauptschleife `PersistenceItem::loaded` mit
    /// derselben Nummer. Die Nummer 0 gehört dem Laden beim Einschalten.
    RestoreEepromItems(u8),
    RestoreToSandardProfile,
    SetGain(u8),
    DateTime(DateTime),
    ResetDevice(ResetReason),
    Output1(PinState),
    Output2(PinState),
    FlashErase(u32),                // size
    FlashWrite(u32, &'static [u8]), // offset, data
    FlashCheckCrc(u32, u32),        // size, expected_crc
    FwUpdateAccepted,
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub enum PinState {
    Low,
    High,
}

impl core::ops::Not for PinState {
    type Output = Self;

    fn not(self) -> Self::Output {
        match self {
            PinState::High => PinState::Low,
            PinState::Low => PinState::High,
        }
    }
}

impl core::convert::From<bool> for PinState {
    fn from(is_high: bool) -> Self {
        if is_high {
            PinState::High
        } else {
            PinState::Low
        }
    }
}

impl PinState {
    pub fn as_str(&self) -> &'static str {
        match self {
            PinState::Low => "Low",
            PinState::High => "High",
        }
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub enum ResetReason {
    NoReason,
    DoUpdate,
}

// This queue transports the configuration PersItems from controller to the idle loop.
// Größter Stau: zweimal ein voller Zwischenspeicher (je 16 Werte und das Löschen der
// eigenen Polare), Profilwechsel und die Meldungen des Sekundentakts.
const MAX_IDLE_EVENTS: usize = 64;
pub type QIdleEvents = Queue<IdleEvent, MAX_IDLE_EVENTS>;
pub type PIdleEvents = Producer<'static, IdleEvent, MAX_IDLE_EVENTS>;
pub type CIdleEvents = Consumer<'static, IdleEvent, MAX_IDLE_EVENTS>;

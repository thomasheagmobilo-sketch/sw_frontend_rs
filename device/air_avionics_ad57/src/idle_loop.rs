use defmt::trace;

use stm32f4xx_hal::{timer::monotonic::fugit::ExtU32, watchdog::IndependentWatchdog};

use crate::{
    driver::{delay_ms, QEvents, Storage},
    install_and_restart, update_available, ResetWatch,
};
use corelib::{CIdleEvents, DeviceEvent, Eeprom, Event, IdleEvent, PPersistenceItems, ALL_TASKS_ALIVE};

pub struct IdleLoop {
    eeprom: Option<Eeprom<Storage>>,
    queue_to_idle_task: CIdleEvents,
    queue_from_idle_task: PPersistenceItems,
    q_events: &'static QEvents,
    watchdog: IndependentWatchdog,
}

impl IdleLoop {
    pub fn new(
        eeprom: Option<Eeprom<Storage>>,
        queue_to_idle_task: CIdleEvents,
        queue_from_idle_task: PPersistenceItems,
        q_events: &'static QEvents,
        mut watchdog: IndependentWatchdog,
    ) -> Self {
        if let Some(version) = update_available() {
            // When software update is on the way, no watchdog is used
            let event = Event::DeviceItem(DeviceEvent::FwAvailable(version));
            let _ = q_events.enqueue(event);
            trace!("Update available: {}", version);
        } else {
            // Normal mode without update, activate watchdog
            watchdog.start(1000.millis());
            trace!("Start watchdog");
        }

        IdleLoop {
            eeprom,
            queue_to_idle_task,
            queue_from_idle_task,
            q_events,
            watchdog,
        }
    }

    /// Füttert nur, wenn alle Tasks seit dem letzten Mal ihr Leben gemeldet haben
    fn feed_the_dog(&mut self) {
        if ALL_TASKS_ALIVE.take() {
            self.watchdog.feed();
        }
    }

    pub fn idle_loop(&mut self) -> ! {

        let mut restore_eeprom_items = true;
        loop {

            if restore_eeprom_items {
                // load all PersistencItems from eeprom and push the to application
                if let Some(eeprom) = self.eeprom.as_mut() {
                    for item in eeprom.iter_over(corelib::EepromTopic::ConfigValues) {
                        while !self.queue_from_idle_task.ready() {
                            // wait for space in Queue
                            rtic::export::wfi()
                        }
                        let _ = self.queue_from_idle_task.enqueue(item);
                    }
                }
                restore_eeprom_items = false;
            }

            self.feed_the_dog();
            while self.queue_to_idle_task.len() > 0 {
                self.feed_the_dog();
                let idle_event = self.queue_to_idle_task.dequeue().unwrap();
                match idle_event {
                    IdleEvent::SetEepromItem(item) => {
                        trace!("Stored id {:?}", item.id as u32);
                        // bis zu dreimal versuchen, danach den Fehler verwerfen (kein Absturz)
                        if let Some(eeprom) = self.eeprom.as_mut() {
                            let watchdog = &mut self.watchdog;
                            let _ = eeprom.write_item_retry(item, &mut || watchdog.feed());
                        }
                    }
                    IdleEvent::ClearEepromItems(items_list) => {
                        if let Some(eeprom) = self.eeprom.as_mut() {
                            let watchdog = &mut self.watchdog;
                            let _ = eeprom.delete_items_list_retry(items_list, &mut || watchdog.feed());
                        }
                    }
                    IdleEvent::RestoreEepromItems => restore_eeprom_items = true,
                    IdleEvent::RestoreToSandardProfile => {
                        if let Some(eeprom) = self.eeprom.as_mut() {
                            let watchdog = &mut self.watchdog;
                            let _ = eeprom.restore_standard(&mut || watchdog.feed());
                        }
                    }
                    IdleEvent::SetGain(_) => (), // vario sound on this device not suported
                    IdleEvent::FwUpdateAccepted => {
                        let event = Event::DeviceItem(DeviceEvent::Installing);
                        if self.q_events.enqueue(event).is_ok() {
                            delay_ms(200); // Give the display a chance to update
                            trace!("Sw update is accepted");
                            install_and_restart();
                        }
                    }
                    IdleEvent::DateTime(date_time) => {
                        // Set date and time for PANIC.LOG
                        if let Some(reset_watch) = ResetWatch::init() {
                            reset_watch.date_time().clone_from(&date_time);
                        }
                    }
                    IdleEvent::ResetDevice(_reason) => {
                        trace!("Reset Device");
                        loop {} // Wait until watchdog reset the device
                    }
                    IdleEvent::Output1(_) | IdleEvent::Output2(_) => (),
                    // Dieses Gerät kann kein Flash-Update: Vorgänge sofort als fehlgeschlagen melden,
                    // damit das Vollbild quittierbar bleibt
                    IdleEvent::FlashCheckCrc(_, _) => {
                        let _ = self.q_events.enqueue(Event::DeviceItem(DeviceEvent::FlashCrcOk(false)));
                    }
                    IdleEvent::FlashWrite(_, _) => {
                        let _ = self.q_events.enqueue(Event::DeviceItem(DeviceEvent::FlashWriteFinish(false)));
                    }
                    IdleEvent::FlashErase(_) => {
                        let _ = self.q_events.enqueue(Event::DeviceItem(DeviceEvent::FlashEraseFinish(false)));
                    }
                }
            }

            // Sleep and save power at the end
            rtic::export::wfi()
        }
    }
}

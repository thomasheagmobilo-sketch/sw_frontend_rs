/// Millisecond clock for the controller, fed from a free running 32-bit microsecond counter.
///
/// The counter wraps every 71.6 minutes. `(us / 1000) as u16` jumps by about 30 seconds at this
/// moment, and the controller would catch up this time in one go: all sensor values are regarded
/// as lost and all averages restart, in the middle of the flight. This clock only adds up time
/// differences and is not affected by the wrap.
pub struct MsClock {
    last_us: u32,
    rest_us: u32,
    ms: u16,
}

impl MsClock {
    /// Start the clock with the current counter value
    pub fn new(now_us: u32) -> Self {
        MsClock {
            last_us: now_us,
            rest_us: 0,
            ms: (now_us / 1000) as u16,
        }
    }

    /// Last calculated time in ms
    pub fn ms(&self) -> u16 {
        self.ms
    }

    /// Advance to the current counter value and return the time in ms
    pub fn update(&mut self, now_us: u32) -> u16 {
        let diff = now_us.wrapping_sub(self.last_us);
        self.last_us = now_us;
        // Split, so that the sum can not overflow
        let rest = self.rest_us + diff % 1000;
        self.ms = self.ms.wrapping_add((diff / 1000 + rest / 1000) as u16);
        self.rest_us = rest % 1000;
        self.ms
    }
}

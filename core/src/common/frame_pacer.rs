/// Plans the start of the next frame, all times in µs.
///
/// Frames start in a fixed grid. If drawing takes longer than one grid step, the missed frames
/// are skipped: making up for them would start one frame directly after the other, and the main
/// loop – the task with the lowest priority, it also feeds the watchdog – would never run again.
pub struct FramePacer {
    next_us: u64,
    period_us: u64,
}

impl FramePacer {
    /// The main loop gets at least this time after each frame
    pub const MIN_PAUSE_US: u64 = 5_000;

    /// `now_us`: start of the first frame
    pub fn new(now_us: u64, frame_rate: u32) -> Self {
        FramePacer {
            next_us: now_us,
            period_us: 1_000_000 / frame_rate as u64,
        }
    }

    /// Start of the next frame, called at `now_us` after a frame has been drawn
    pub fn next(&mut self, now_us: u64) -> u64 {
        self.next_us = (self.next_us + self.period_us).max(now_us + Self::MIN_PAUSE_US);
        self.next_us
    }
}

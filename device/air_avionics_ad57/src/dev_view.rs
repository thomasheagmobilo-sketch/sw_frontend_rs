use crate::{
    driver::DevInstant,
    DevDisplay,
};
use corelib::*;

pub struct DevView {
    core_view: CoreView<DevDisplay>,
    frame_pacer: FramePacer,
}

impl DevView {
    pub fn new(display: DevDisplay, core_model: &CoreModel) -> Self {
        let core_view = CoreView::new(display, core_model);
        DevView {
            core_view,
            frame_pacer: FramePacer::new(0, FRAME_RATE),
        }
    }

    /// Start of the next frame, `now` is the time after drawing (1 tick = 1 µs)
    pub fn wake_up_at(&mut self, now: DevInstant) -> DevInstant {
        DevInstant::from_ticks(self.frame_pacer.next(now.ticks()))
    }

    pub fn setup_timer(&mut self, now: DevInstant) {
        self.frame_pacer = FramePacer::new(now.ticks(), FRAME_RATE);
    }

    pub fn core(&mut self) -> &mut CoreView<DevDisplay> {
        &mut self.core_view
    }
}

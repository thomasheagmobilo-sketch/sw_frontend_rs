use core::{default::Default, f32::consts::PI};

use crate::{CirclingDirection, Colors, CoreModel, FlyMode, VarioMode};

#[allow(unused_imports)]
use micromath::F32Ext;

pub const THERMAL_DATA_CNT: usize = 24;
pub const DELTA_ALPHA: f32 = 2.0 * PI / THERMAL_DATA_CNT as f32;

/// Wurde so lange (100-ms-Ticks) nicht aktualisiert, beginnt ein neues Bild.
const STALE_TICKS: u32 = 100;

#[derive(PartialEq)]
pub struct ThermalData {
    climb_data: [f32; THERMAL_DATA_CNT],
    /// Sektor wurde im aktuellen Bart gemessen
    measured: [bool; THERMAL_DATA_CNT],
    last_vario_mode: VarioMode,
    last_fly_mode: FlyMode,
    last_direction: CirclingDirection,
    last_tick: u32,

    best_pos: Option<usize>,
    worst_pos: Option<usize>,
}

impl ThermalData {
    pub fn update(&mut self, cm: &CoreModel) {
        if cm.control.alive_ticks == self.last_tick {
            return;
        }
        let pause = cm.control.alive_ticks.wrapping_sub(self.last_tick);
        self.last_tick = cm.control.alive_ticks;

        // Neuer Bart: Werte des letzten Barts nicht übernehmen
        let new_circle = cm.control.fly_mode == FlyMode::Circling
            && (self.last_fly_mode != FlyMode::Circling
                || cm.control.circling_direction != self.last_direction);
        self.last_fly_mode = cm.control.fly_mode;
        self.last_direction = cm.control.circling_direction;
        if new_circle || pause > STALE_TICKS {
            self.clear();
        }

        if cm.control.vario_mode != self.last_vario_mode {
            if cm.control.vario_mode == VarioMode::Vario {
                self.clear();
            }
            self.last_vario_mode = cm.control.vario_mode;
        }
        if cm.control.vario_mode == VarioMode::SpeedToFly || !cm.control.vario_valid {
            return;
        }

        let idx = Self::get_idx(cm.sensor.euler_yaw.to_radians());
        let delta = (cm.sensor.climb_rate - cm.calculated.av2_climb_rate).to_m_s();
        if delta.is_finite() {
            self.climb_data[idx] = delta;
            self.measured[idx] = true;
        }
    }

    fn clear(&mut self) {
        self.climb_data.fill(0.0);
        self.measured.fill(false);
    }

    fn get_idx(alpha: f32) -> usize {
        ((alpha.rem_euclid(2.0 * PI) / DELTA_ALPHA) as usize).clamp(0, 23)
    }

    /// Bester und schlechtester Sektor, nur unter den gemessenen.
    pub fn prepare(&mut self) {
        self.best_pos = None;
        self.worst_pos = None;
        let mut best_value = f32::MIN;
        let mut worst_value = f32::MAX;
        for idx in 0..THERMAL_DATA_CNT {
            if !self.measured[idx] {
                continue;
            }
            if self.climb_data[idx] > best_value {
                best_value = self.climb_data[idx];
                self.best_pos = Some(idx);
            }
            if self.climb_data[idx] < worst_value {
                worst_value = self.climb_data[idx];
                self.worst_pos = Some(idx);
            }
        }
    }

    pub fn get_dotted_item(&mut self, idx: usize, cm: &CoreModel) -> (Colors, f32) {
        let color = if self.best_pos == Some(idx) {
            cm.palette().vario.therm_ass_best
        } else if self.worst_pos == Some(idx) {
            cm.palette().vario.therm_ass_worst
        } else if self.climb_data[idx] > 0.0 {
            cm.palette().vario.therm_ass_good
        } else {
            cm.palette().vario.therm_ass_bad
        };
        let value = self.climb_data[idx];
        (color, value)
    }

    pub fn get_spider_item(&mut self, idx: usize, cm: &CoreModel) -> (Colors, f32) {
        let color = if self.best_pos == Some(idx) {
            cm.palette().vario.therm2_ass_best
        } else if self.worst_pos == Some(idx) {
            cm.palette().vario.therm2_ass_worst
        } else if self.climb_data[idx] > 0.0 {
            cm.palette().vario.therm2_ass_good
        } else {
            cm.palette().vario.therm2_ass_bad
        };
        let value = self.climb_data[idx];
        (color, value)
    }
}

impl Default for ThermalData {
    fn default() -> Self {
        ThermalData {
            climb_data: [0.0; THERMAL_DATA_CNT],
            measured: [false; THERMAL_DATA_CNT],
            last_vario_mode: VarioMode::SpeedToFly,
            last_fly_mode: FlyMode::StraightFlight,
            last_direction: CirclingDirection::Right,
            last_tick: 0,
            best_pos: None,
            worst_pos: None,
        }
    }
}

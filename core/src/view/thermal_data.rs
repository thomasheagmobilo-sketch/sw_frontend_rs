use core::{default::Default, f32::consts::PI};

use crate::{CirclingDirection, Colors, CoreModel, FlyMode, VarioMode};

#[allow(unused_imports)]
use micromath::F32Ext;

pub const THERMAL_DATA_CNT: usize = 24;
pub const DELTA_ALPHA: f32 = 2.0 * PI / THERMAL_DATA_CNT as f32;

/// Wurde so lange (100-ms-Ticks) nicht aktualisiert, beginnt ein neues Bild.
const STALE_TICKS: u32 = 100;
/// So lange (100-ms-Ticks) muss Geradeausflug oder die andere Drehrichtung anhalten, damit ein
/// neuer Kreis beginnt. Einzelne Ausreißer der Drehrate zählen nicht.
const TURN_CHANGE_TICKS: u32 = 20;

#[derive(PartialEq)]
pub struct ThermalData {
    climb_data: [f32; THERMAL_DATA_CNT],
    /// Sektor wurde im aktuellen Bart gemessen
    measured: [bool; THERMAL_DATA_CNT],
    last_vario_mode: VarioMode,
    last_fly_mode: FlyMode,
    /// Drehrichtung des laufenden Kreises
    direction: CirclingDirection,
    /// Beginn der laufenden Kurve
    turn_start: u32,
    /// Zuletzt in `direction` gedreht
    last_turning: u32,
    /// Beginn einer noch unbestätigten Drehung in Gegenrichtung
    opposite_since: Option<u32>,
    last_tick: u32,
    /// Tick der letzten Messung je Sektor
    measured_tick: [u32; THERMAL_DATA_CNT],

    best_pos: Option<usize>,
    worst_pos: Option<usize>,
}

impl ThermalData {
    pub fn update(&mut self, cm: &CoreModel) {
        if cm.control.alive_ticks == self.last_tick {
            return;
        }
        let now = cm.control.alive_ticks;
        let pause = now.wrapping_sub(self.last_tick);
        self.last_tick = now;
        if pause > STALE_TICKS {
            self.clear();
            self.turn_start = now;
        }

        // Neuer Bart: Werte von vor dem Einkreisen nicht übernehmen, die seit Kurvenbeginn schon.
        // Der Flugmodus schaltet erst einige Sekunden nach Kurvenbeginn um.
        let direction_changed = self.track_turn(cm, now);
        let circling = cm.control.fly_mode == FlyMode::Circling;
        if circling && (self.last_fly_mode != FlyMode::Circling || direction_changed) {
            self.drop_before_turn(now);
        }
        self.last_fly_mode = cm.control.fly_mode;

        if cm.control.vario_mode != self.last_vario_mode {
            if cm.control.vario_mode == VarioMode::Vario {
                self.clear();
            }
            self.last_vario_mode = cm.control.vario_mode;
        }
        if cm.control.vario_mode == VarioMode::SpeedToFly
            || !cm.control.vario_valid
            || !cm.sensor.heading_available()
        {
            return;
        }

        let idx = Self::get_idx(cm.sensor.euler_yaw.to_radians());
        let delta = (cm.sensor.climb_rate - cm.calculated.av2_climb_rate).to_m_s();
        if delta.is_finite() {
            self.climb_data[idx] = delta;
            self.measured[idx] = true;
            self.measured_tick[idx] = now;
        }
    }

    /// Verfolgt Beginn und Richtung der laufenden Kurve. Wahr, wenn die Richtung gewechselt hat.
    fn track_turn(&mut self, cm: &CoreModel, now: u32) -> bool {
        if !CirclingDirection::is_turning(cm.sensor.turn_rate.to_rad_s()) {
            self.opposite_since = None;
            return false;
        }
        if cm.control.circling_direction == self.direction {
            self.opposite_since = None;
            if now.wrapping_sub(self.last_turning) > TURN_CHANGE_TICKS {
                self.turn_start = now;
            }
            self.last_turning = now;
            return false;
        }
        let since = *self.opposite_since.get_or_insert(now);
        if now.wrapping_sub(since) < TURN_CHANGE_TICKS {
            return false;
        }
        self.direction = cm.control.circling_direction;
        self.turn_start = since;
        self.last_turning = now;
        self.opposite_since = None;
        true
    }

    /// Verwirft alle Sektoren, die vor Beginn der laufenden Kurve gemessen wurden.
    fn drop_before_turn(&mut self, now: u32) {
        let turn_age = now.wrapping_sub(self.turn_start);
        for idx in 0..THERMAL_DATA_CNT {
            if now.wrapping_sub(self.measured_tick[idx]) > turn_age {
                self.climb_data[idx] = 0.0;
                self.measured[idx] = false;
            }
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
            direction: CirclingDirection::Right,
            turn_start: 0,
            last_turning: 0,
            opposite_since: None,
            last_tick: 0,
            measured_tick: [0; THERMAL_DATA_CNT],
            best_pos: None,
            worst_pos: None,
        }
    }
}

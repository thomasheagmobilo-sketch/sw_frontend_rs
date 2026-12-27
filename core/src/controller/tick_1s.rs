use crate::{
    controller::persist::{is_loading, limit_restored_ballast, persist_set, set_vario_mode},
    flight_physics::{
        best_climb::{advise, settle, CirclePolar, FlightState},
        Polar,
    },
    model::{GpsState, SystemState, TcrMode, VarioModeControl},
    utils::Variant,
    CanConfigId, CanFrame, CoreController, CoreModel, Echo, FloatToLength, FloatToSpeed, FlyMode,
    Frame, GenericId, IdleEvent, PersistenceId, VarioMode,
};
use num::clamp;

const BEST_CLIMB_POLAR_PERIOD_S: u32 = 5;

/// Nach dieser Zeit (3 s, in 100 ms) sind alle gespeicherten Einstellungen geladen
const SETTINGS_LOADED_TICKS: u32 = 30;

/// Frame "set system wide config item" mit der Kreisflugpolare für den Sensor
pub fn best_climb_polar_frame(polar: Option<CirclePolar>) -> Option<Frame> {
    let data = polar?.encode()?;
    Some(Frame::generic(
        CanFrame::empty_from_id(0)
            .push_u16(CanConfigId::CirclingPolar as u16)
            .push_slice(&data),
        GenericId::SetSysSetting as u16,
    ))
}

/// Rechnet die Empfehlung für das Kreisen neu (10 Hz, nur wenn die Seite gezeigt wird)
pub fn best_climb_advice(cm: &mut CoreModel, polar: &Polar) {
    let fs = FlightState {
        roll: cm.sensor.euler_roll.to_radians(),
        heading: cm.sensor.euler_yaw.to_radians(),
        tas: cm.sensor.airspeed.tas().to_m_s(),
    };
    let mut adv = advise(
        &cm.sensor.thermal,
        cm.control.alive_ticks,
        polar.circle_polar().as_ref(),
        &fs,
    );
    settle(&cm.calculated.best_climb, &mut adv);
    cm.calculated.best_climb = adv;
}

pub fn recalc_polar(cm: &mut CoreModel, cc: &mut CoreController) {
    cc.polar.recalc(&cm.glider_data, cm.sensor.density);

    // Der Sensor braucht die Polare, um aus dem Vario das Steigen der Luftmasse zu rechnen.
    // Alle 5 s, damit ein neu gestarteter Sensor sie bald wieder hat.
    // Nicht während des Ladens: Muster und Gewicht passen dann nicht zusammen.
    if (cm.control.alive_ticks / 10).is_multiple_of(BEST_CLIMB_POLAR_PERIOD_S) && !is_loading(cc) {
        if let Some(frame) = best_climb_polar_frame(cc.polar.circle_polar()) {
            let _ = cc.p_tx_frames.enqueue(frame); // ignore when queue is full
        }
    }

    let _ = cc.scheduler.chain(speed_to_fly);
}

fn speed_to_fly(cm: &mut CoreModel, cc: &mut CoreController) {
    let stf = cc.polar.speed_to_fly(0.0.m_s(), 0.0.m_s());
    cm.control.speed_to_fly_limit = stf.ias() * cm.control.vario_mode_switch_ratio;

    // In auto mode switch between Vario and SpeedToFly
    if is_loading(cc) {
        // Wer den Modus bestimmt, ist noch nicht bekannt
    } else if cm.sensor.airspeed.ias() > cm.control.speed_to_fly_limit
        && cm.control.fly_mode == FlyMode::StraightFlight
    {
        set_vario_mode(cm, cc, VarioMode::SpeedToFly, VarioModeControl::Auto);
    } else {
        set_vario_mode(cm, cc, VarioMode::Vario, VarioModeControl::Auto);
    }

    // in pin mode set according to pin state
    if !is_loading(cc) {
        let vario_mode = cc.speed_to_fly_control.vario_mode();
        set_vario_mode(cm, cc, vario_mode, VarioModeControl::InputPin);
    }

    // Set 1-second-speed-to-fly value
    cm.calculated.speed_to_fly_1s = cm.calculated.av_speed_to_fly;

    if cc.last_vario_mode != cm.control.vario_mode {
        cc.last_vario_mode = cm.control.vario_mode;
        if cm.control.vario_mode == VarioMode::Vario {
            // Set average climbrate to current climbrate
            cc.av2_climb_rate.set_value(cm.sensor.climb_rate);
        }
    }
    // End of slave mode: counts down in every flight mode (not only when circling)
    let slave = cm.control.avg_climb_slave_ticks > 0;
    cm.control.avg_climb_slave_ticks = cm.control.avg_climb_slave_ticks.saturating_sub(1);
    match cm.control.fly_mode {
        FlyMode::Circling => {
            // Start measuring thermal climb rate
            match cm.control.tcr_mode {
                TcrMode::StraightFlight => {
                    cm.control.tcr_start = cm.sensor.gps_altitude;
                    cm.control.tcr_1s_climb_ticks = 1;
                }
                TcrMode::Transition => {
                    cm.control.tcr_1s_transient_ticks = 0;
                    cm.control.tcr_1s_climb_ticks += 1;
                }
                TcrMode::Climbing => {
                    cm.control.tcr_1s_climb_ticks += 1;
                }
            }
            cm.control.tcr_mode = TcrMode::Climbing;
            // Calculate thermal climb rate if not in slave mode
            if !slave {
                let tcr = {
                    let diff_h = cm.sensor.gps_altitude - cm.control.tcr_start;
                    cm.calculated.thermal_gain = diff_h;
                    (diff_h.to_m() / cm.control.tcr_1s_climb_ticks as f32).m_s()
                };
                cm.calculated.thermal_climb_rate = tcr;
            }
        }
        FlyMode::StraightFlight => match cm.control.tcr_mode {
            TcrMode::Climbing => {
                cm.control.tcr_mode = TcrMode::Transition;
                cm.control.tcr_1s_transient_ticks = 0;
            }
            TcrMode::Transition => {
                cm.control.tcr_1s_transient_ticks += 1;
                if cm.control.tcr_1s_transient_ticks > 30 {
                    cm.control.tcr_mode = TcrMode::StraightFlight;
                    cm.calculated.thermal_climb_rate = 0.0.m_s();
                }
            }
            TcrMode::StraightFlight => cm.control.tcr_start = cm.sensor.gps_altitude,
        },
    }

    // decide circling or straight flight, 5°/sec --> circling
    let mut hyst = if cm.sensor.turn_rate.to_rad_s().abs() > 0.1 {
        cm.calculated.circle_hysteresis + 1
    } else {
        cm.calculated.circle_hysteresis - 1
    };
    hyst = clamp(hyst, 0, cm.config.circle_hysteresis_tc);

    if hyst == cm.config.circle_hysteresis_tc {
        cm.control.fly_mode = FlyMode::Circling;
    }
    if hyst == 0 {
        cm.control.fly_mode = FlyMode::StraightFlight;
    }
    cm.calculated.circle_hysteresis = hyst;

    let is_circling = cm.control.fly_mode == FlyMode::Circling;

    // Circle diameter: D = 2 * v / omega (only meaningful in circling)
    let omega = cm.sensor.turn_rate.to_rad_s().abs();
    let tas_mps = cm.sensor.airspeed.tas().to_m_s();
    let raw_circle_diameter = if is_circling && omega > 0.02 && tas_mps > 5.0 {
        Some((2.0 * tas_mps / omega).clamp(5.0, 2000.0))
    } else {
        None
    };

    if let Some(avg_d) = cc
        .circle_stats
        .update_diameter(raw_circle_diameter, is_circling)
    {
        cm.calculated.circle_diameter = avg_d.m();
        cm.calculated.circle_diameter_valid = true;
    } else {
        cm.calculated.circle_diameter_valid = false;
    }

    // Circle max-min over rolling, averaged 24 heading bins.
    let climb_delta = (cm.sensor.climb_rate - cm.calculated.av2_climb_rate).to_m_s();
    let yaw = cm.sensor.euler_yaw.to_radians();
    if let Some(delta) = cc
        .circle_stats
        .update_max_min(yaw, climb_delta, is_circling)
    {
        cm.calculated.circle_max_min_last = delta.m_s();
        cm.calculated.circle_max_min_valid = true;
    } else {
        cm.calculated.circle_max_min_valid = false;
    }

    let _ = cc.scheduler.chain(can_heartbeat);
}

fn can_heartbeat(cm: &mut CoreModel, cc: &mut CoreController) {
    // create CAN heartbeat frame and add to queue
    let can_frame = cm.can_frame_heartbeat();
    let _ = cc.p_tx_frames.enqueue(can_frame);
    let can_frame = cm.can_frame_hw_fw_version();
    let _ = cc.p_tx_frames.enqueue(can_frame);

    // check, if other can devices are visible
    cm.control.system_state = if cm.control.can_devices != 0 {
        match cm.sensor.gps_state {
            GpsState::PosAvail | GpsState::HeadingAvail => SystemState::CanAndGpsOk,
            _ => SystemState::CanOk,
        }
    } else {
        SystemState::NoCom
    };
    cm.control.can_devices = 0;

    let _ = cc.scheduler.chain(set_date_time);
}

fn set_date_time(cm: &mut CoreModel, cc: &mut CoreController) {
    // Sets time and date for the log of a crash
    let event = IdleEvent::DateTime(cm.sensor.gps_date_time);
    cc.send_idle_event(event);

    let _ = cc.scheduler.chain(send_can_nmea);
}

fn send_can_nmea(cm: &mut CoreModel, cc: &mut CoreController) {
    // send some datagrams every second
    let can_frame = cm.can_frame_volt_temp();
    let _ = cc.p_tx_frames.enqueue(can_frame);

    cc.nmea_cyclic_1s();
    let _ = cc.scheduler.chain(process_hardware_pins);
}

fn process_hardware_pins(cm: &mut CoreModel, cc: &mut CoreController) {
    if cm.control.alive_ticks >= SETTINGS_LOADED_TICKS {
        limit_restored_ballast(cc, cm);
    }
    // check water ballast system
    cc.drain_control.tick_1s(cm);
    // Während des Ladens steht hier nicht der Ballast des Piloten
    if cc.drain_control.is_flowing() && !is_loading(cc) {
        persist_set(
            cc,
            cm,
            Variant::Mass(cm.glider_data.water_ballast),
            PersistenceId::WaterBallast,
            Echo::NmeaAndCan,
        )
    }
    // also catches an alarm state that arises from loaded settings
    let loading = is_loading(cc);
    let gear_alarm = cc.gear_alarm_control.tick_1s(cm, loading);
    cc.sound_control.set_scenario(
        crate::controller::sound::SoundScenario::GearAlarm,
        gear_alarm,
    );

    if let Some(state) = cc.flash_control.tick_1s(cm) {
        let _ = cc.queue_to_idle_task.enqueue(IdleEvent::Output1(state));
    }
    let _ = cc.scheduler.chain(sync_config_items);
}

fn sync_config_items(cm: &mut CoreModel, cc: &mut CoreController) {
    // Only if frontend is can bus master
    // and not while the values are being reloaded
    if cm.control.is_can_master && !is_loading(cc) {
        // every 3 seconds please
        if (cm.control.alive_ticks / 10).is_multiple_of(3) {
            let bugs = Variant::F32(cm.glider_data.bugs());
            persist_set(cc, cm, bugs, PersistenceId::Bugs, Echo::NmeaAndCanNoEeprom);
            let mc = Variant::F32(cm.config.mc_cready.to_m_s());
            persist_set(
                cc,
                cm,
                mc,
                PersistenceId::McCready,
                Echo::NmeaAndCanNoEeprom,
            );
            let ballast = Variant::F32(cm.glider_data.water_ballast.to_kg());
            persist_set(
                cc,
                cm,
                ballast,
                PersistenceId::WaterBallast,
                Echo::NmeaAndCanNoEeprom,
            );
            let vario_mode = Variant::U8(cm.control.vario_mode as u8);
            persist_set(
                cc,
                cm,
                vario_mode,
                PersistenceId::VarioMode,
                Echo::NmeaAndCanNoEeprom,
            );
        }
    }
    let _ = cc.scheduler.chain(check_can_sw_update);
}

fn check_can_sw_update(cm: &mut CoreModel, cc: &mut CoreController) {
    cc.bintrans_tick(cm);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Der Sensor liest: Kennung 0x10 als u16 LE, dann sechs Byte Polare
    /// (CAN_listener.cpp, thermal_polar_can_decode). Bytes wie in testvektor_polare.txt.
    #[test]
    fn polaren_frame_fuer_den_sensor() {
        let polar = CirclePolar {
            v_ms: 22.52,
            s_min: 0.65,
            a: 0.0011,
            v_stall: 19.0,
        };
        match best_climb_polar_frame(Some(polar)) {
            Some(Frame::Generic(frame)) => {
                assert_eq!(frame.generic_id, GenericId::SetSysSetting as u16);
                assert_eq!(
                    frame.can_frame.data(),
                    &[0x10, 0x00, 0xcc, 0x08, 0x8a, 0x02, 0x4c, 0x04]
                );
            }
            other => panic!("{other:?}"),
        }
        // ohne Polare und mit unplausibler Polare wird nichts gesendet
        assert!(best_climb_polar_frame(None).is_none());
        assert!(best_climb_polar_frame(Some(CirclePolar { a: 0.0, ..polar })).is_none());
    }
}

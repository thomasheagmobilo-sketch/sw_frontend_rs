use crate::{
    model::{CoreModel, SystemState},
    no_minus_zero, tformat,
    utils::Colors,
    CoreError, DrawImage,
};

use embedded_graphics::{draw_target::DrawTarget, prelude::Point};
use u8g2_fonts::types::{FontColor, HorizontalAlignment, VerticalPosition};

#[allow(unused)]
use micromath::F32Ext;

struct LineInfo {
    name: &'static str,
    value: heapless::String<30>,
}

#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
pub enum DeviceLineView {
    // headings
    Empty = 0,
    SensorBox,
    SensorBoxValues,
    Gnss,
    Dgnss,
    VarioDisplay,

    // Vario Display
    DisplayVersion = 20,
    SupplyVoltage,
    IluminationVoltage,
    TempPcb,
    InPinBreaks,
    InPinDrain,
    InPinGear,
    InPinSpeedToFly,
    OutPinFlash,

    // Sensor Box
    SensorboxVersion = 50,
    HorizonAvailable,
    GnssAccuracityOk,
    MagneticDisturbanceOk,
    SystemError,

    // Sensor Box Values
    Ias,
    Tas,
    Density,
    Pressure,
    Gforce,
    AhrsPitch,
    AhrsRoll,
    AhrsYaw,
    NickAngle,
    SlipAngle,
    TurnRate,

    // GNSS
    GnssAltitude,
    GnssGroundSpeed,
    GnssTrack,
    GnssSats,
    GnssState,

    // DGNSS
    GnssHeading,
    DgnssAccLen,
    DgnssAccHeading,
    DgnssBaseLen,
    DgnssDown,
    DgnssRelPosE,
    DgnssRelPosN,
}

impl DeviceLineView {
    pub fn draw<D>(&self, display: &mut D, cm: &CoreModel, point: Point) -> Result<(), CoreError>
    where
        D: DrawTarget<Color = Colors, Error = CoreError> + DrawImage,
    {
        if let Some(header_text) = self.header_text() {
            cm.device_const.small_font.render_aligned(
                header_text,
                point,
                VerticalPosition::Top,
                HorizontalAlignment::Center,
                FontColor::Transparent(cm.palette().list_edit.header),
                display,
            )?;
        } else {
            let line_info = self.line_info(cm);
            let p1 = Point::new(point.x - 3, point.y);
            cm.device_const.small_font.render_aligned(
                line_info.name,
                p1,
                VerticalPosition::Top,
                HorizontalAlignment::Right,
                FontColor::Transparent(cm.palette().list_edit.item),
                display,
            )?;
            let p2 = Point::new(point.x + 10, point.y);
            cm.device_const.small_font.render_aligned(
                line_info.value.as_str(),
                p2,
                VerticalPosition::Top,
                HorizontalAlignment::Left,
                FontColor::Transparent(cm.palette().list_edit.item),
                display,
            )?;
        }
        Ok(())
    }

    fn header_text(&self) -> Option<&'static str> {
        match self {
            DeviceLineView::Empty => Some(""),
            DeviceLineView::SensorBox => Some("Sensor Box"),
            DeviceLineView::VarioDisplay => Some("Vario Display"),
            DeviceLineView::SensorBoxValues => Some("Sensor Box Values"),
            DeviceLineView::Gnss => Some("GNSS"),
            DeviceLineView::Dgnss => Some("DGNSS"),
            _ => None,
        }
    }

    fn ok(ok: bool) -> &'static str {
        if ok {
            "Ok"
        } else {
            "Not ok"
        }
    }

    fn line_info(&self, cm: &CoreModel) -> LineInfo {
        let mut lv = match self {
            // Vario Display values
            DeviceLineView::DisplayVersion => LineInfo {
                name: "FW Version: ",
                value: tformat!(
                    30,
                    "{}",
                    cm.device_const.misc.sw_version.as_string().as_str()
                )
                .unwrap_or_default(),
            },
            DeviceLineView::SupplyVoltage => LineInfo {
                name: "Sup Volt: ",
                value: tformat!(30, "{:.1} V", cm.device.supply_voltage).unwrap_or_default(),
            },
            DeviceLineView::IluminationVoltage => LineInfo {
                name: "Ilumn Volt: ",
                value: tformat!(30, "{:.1} V", cm.device.illumination_voltage).unwrap_or_default(),
            },
            DeviceLineView::TempPcb => LineInfo {
                name: "Temp Pcb: ",
                value: tformat!(30, "{:.1} °C", no_minus_zero(cm.device.temperature_pcb, 1))
                    .unwrap_or_default(),
            },
            DeviceLineView::InPinBreaks => LineInfo {
                name: "Pin Breaks: ",
                value: tformat!(30, "in {}", cm.control.hw_pins.in_breakes.as_str())
                    .unwrap_or_default(),
            },
            DeviceLineView::InPinDrain => LineInfo {
                name: "Pin Drain: ",
                value: tformat!(30, "in {}", cm.control.hw_pins.in_drain.as_str())
                    .unwrap_or_default(),
            },
            DeviceLineView::InPinGear => LineInfo {
                name: "Pin Gear: ",
                value: tformat!(30, "in {}", cm.control.hw_pins.in_gear.as_str())
                    .unwrap_or_default(),
            },
            DeviceLineView::InPinSpeedToFly => LineInfo {
                name: "Pin Stf: ",
                value: tformat!(30, "in {}", cm.control.hw_pins.in_speed_to_fly.as_str())
                    .unwrap_or_default(),
            },
            DeviceLineView::OutPinFlash => LineInfo {
                name: "Pin Flash: ",
                value: tformat!(30, "out {}", cm.control.hw_pins.out_flash.as_str())
                    .unwrap_or_default(),
            },

            // Sensorbox values
            DeviceLineView::SensorboxVersion => LineInfo {
                name: "FW Version: ",
                value: tformat!(30, "{}", cm.sensor.sw_version.as_string().as_str())
                    .unwrap_or_default(),
            },
            DeviceLineView::AhrsPitch => LineInfo {
                name: "AHRS Pitch: ",
                value: if cm.sensor.roll_pitch_available() {
                    tformat!(
                        30,
                        "{:.0}°",
                        no_minus_zero(cm.sensor.euler_pitch.to_degrees(), 0)
                    )
                    .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::AhrsRoll => LineInfo {
                name: "AHRS Roll: ",
                value: if cm.sensor.roll_pitch_available() {
                    tformat!(
                        30,
                        "{:.0}°",
                        no_minus_zero(cm.sensor.euler_roll.to_degrees(), 0)
                    )
                    .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::AhrsYaw => LineInfo {
                name: "AHRS Yaw: ",
                value: if cm.sensor.heading_available() {
                    tformat!(30, "{:.0}°", cm.sensor.euler_yaw.to_degrees()).unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::GnssAccuracityOk => LineInfo {
                name: "GNSS Data: ",
                value: tformat!(30, "{}", Self::ok(!cm.sensor.gnss_velocity_accuracy_bad()))
                    .unwrap_or_default(),
            },
            DeviceLineView::MagneticDisturbanceOk => LineInfo {
                name: "Magn Data: ",
                value: tformat!(30, "{}", Self::ok(!cm.sensor.magnetic_disturbance_bad()))
                    .unwrap_or_default(),
            },
            DeviceLineView::SystemError => LineInfo {
                name: "Sys Error: ",
                value: tformat!(30, "{}", cm.sensor.system_error()).unwrap_or_default(),
            },
            DeviceLineView::Ias => LineInfo {
                name: "IAS: ",
                value: if cm.sensor.airspeed_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(30, "{:.0} km/h", cm.sensor.airspeed.ias().to_km_h())
                        .unwrap_or_default()
                },
            },
            DeviceLineView::Tas => LineInfo {
                name: "TAS: ",
                value: if cm.sensor.airspeed_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(30, "{:.0} km/h", cm.sensor.airspeed.tas().to_km_h())
                        .unwrap_or_default()
                },
            },
            DeviceLineView::Density => LineInfo {
                name: "Density: ",
                value: if cm.sensor.pressure_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(30, "{:.3} kg/m³", cm.sensor.density.to_kg_m3()).unwrap_or_default()
                },
            },
            DeviceLineView::Gforce => LineInfo {
                name: "G-Force: ",
                value: if cm.sensor.g_force_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(
                        30,
                        "{:.1} m/s²",
                        no_minus_zero(cm.sensor.g_force.to_m_s2(), 1)
                    )
                    .unwrap_or_default()
                },
            },
            DeviceLineView::GnssAltitude => LineInfo {
                name: "Altitude: ",
                value: if !cm.sensor.gps_available() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(
                        30,
                        "{:.0} m",
                        no_minus_zero(cm.sensor.gps_altitude.to_m(), 0)
                    )
                    .unwrap_or_default()
                },
            },
            DeviceLineView::GnssGroundSpeed => LineInfo {
                name: "Groundspeed: ",
                value: if !cm.sensor.gps_available() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(30, "{:.0} km/h", cm.sensor.gps_ground_speed.to_km_h())
                        .unwrap_or_default()
                },
            },
            DeviceLineView::GnssTrack => LineInfo {
                name: "Track: ",
                value: if !cm.sensor.gps_available() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(30, "{:.0}°", cm.sensor.gps_track.to_degrees()).unwrap_or_default()
                },
            },
            DeviceLineView::GnssHeading => LineInfo {
                name: "Heading: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(30, "{:.0}°", cm.sensor.gps_heading.to_degrees()).unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::GnssSats => LineInfo {
                name: "Sat Count: ",
                value: tformat!(30, "{}", cm.sensor.gps_sats).unwrap_or_default(),
            },
            DeviceLineView::GnssState => LineInfo {
                name: "State: ",
                value: tformat!(30, "{}", cm.sensor.gps_state.as_str()).unwrap_or_default(),
            },
            DeviceLineView::DgnssAccLen => LineInfo {
                name: "Len Acc: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(30, "{:.0} cm", cm.sensor.dgps_acc_len.to_cm()).unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::DgnssAccHeading => LineInfo {
                name: "Hdg Acc: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(30, "{:.1} °", cm.sensor.dgps_acc_heading.to_degrees())
                        .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::DgnssBaseLen => LineInfo {
                name: "Base Len: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(30, "{:.0} cm", cm.sensor.dgps_rel_pos_length.to_cm())
                        .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::DgnssDown => LineInfo {
                name: "Down: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(
                        30,
                        "{:.0} cm",
                        no_minus_zero(cm.sensor.dgps_rel_pos_d.to_cm(), 0)
                    )
                    .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::DgnssRelPosE => LineInfo {
                name: "RelPosE: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(
                        30,
                        "{:.0} cm",
                        no_minus_zero(cm.sensor.dgps_rel_pos_e.to_cm(), 0)
                    )
                    .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::DgnssRelPosN => LineInfo {
                name: "RelPosN: ",
                value: if cm.sensor.dgnss_available() {
                    tformat!(
                        30,
                        "{:.0} cm",
                        no_minus_zero(cm.sensor.dgps_rel_pos_n.to_cm(), 0)
                    )
                    .unwrap_or_default()
                } else {
                    tformat!(30, "-").unwrap_or_default()
                },
            },
            DeviceLineView::NickAngle => LineInfo {
                name: "Nick Angle: ",
                value: if cm.sensor.slip_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(
                        30,
                        "{:.0}°",
                        no_minus_zero(cm.sensor.nick_angle.to_degrees(), 0)
                    )
                    .unwrap_or_default()
                },
            },
            DeviceLineView::Pressure => LineInfo {
                name: "Pressure: ",
                value: if cm.sensor.pressure_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(30, "{:.1} hPa", cm.sensor.pressure.to_hpa()).unwrap_or_default()
                },
            },
            DeviceLineView::SlipAngle => LineInfo {
                name: "Slip Angle: ",
                value: if cm.sensor.slip_seen.is_lost() {
                    tformat!(30, "-").unwrap_or_default()
                } else {
                    tformat!(
                        30,
                        "{:.1} °",
                        no_minus_zero(cm.sensor.slip_angle.to_degrees(), 1)
                    )
                    .unwrap_or_default()
                },
            },
            DeviceLineView::TurnRate => LineInfo {
                name: "Turn Rate: ",
                value: tformat!(
                    30,
                    "{:.0} °/s",
                    no_minus_zero(cm.sensor.turn_rate.to_deg_s(), 0)
                )
                .unwrap_or_default(),
            },
            DeviceLineView::HorizonAvailable => LineInfo {
                name: "Hor Avail: ",
                value: tformat!(30, "{}", !cm.sensor.horizon_blocked()).unwrap_or_default(),
            },

            // These are empty or header lines, so this never can be addressed
            DeviceLineView::Empty
            | DeviceLineView::SensorBox
            | DeviceLineView::VarioDisplay
            | DeviceLineView::Dgnss
            | DeviceLineView::SensorBoxValues
            | DeviceLineView::Gnss => LineInfo {
                name: "Error",
                value: tformat!(30, "Error").unwrap_or_default(),
            },
        };
        if cm.control.system_state == SystemState::NoCom && (*self as u8) >= 50 {
            lv.value = tformat!(30, "-").unwrap_or_default();
        }
        lv
    }
}

/// The Persistence Layer stores Data in EEPROM an distributes it to NMEA and Can Bus interfaces
///
/// Data points that can be processed must be recorded by the PersistenceId. The
/// restore_item() method writes the data read from the EEPROM to the CoreModel.
///
/// The persist_set() method receives data from the NMEA and CAN bus interfaces and from the editor,
/// saves it in the EEPROM if necessary and distributes the data to interfaces if required. The
/// distribution of the data to the interfaces is controlled via the enum Echo:
///   - Echo::None -> no distribution
///   - Echo::Nmea -> forwarding to the NMEA interface
///   - Echo::Can -> forwarding to the Can bus interface
///   - Echo::NmeaAndCan -> forwarding to NMEA and Can Bus
///
/// The module also ensures that the Nmea interface and the EEPROM are not overloaded by too much
/// data. This is achieved by initially storing the data in an index set and only forwarding it
/// after a pause of incoming data of at least 500 ms.
use heapless::Vec;
use num_enum::FromPrimitive;

use super::{
    helpers::{GearPins, InPinFunction, InTogglePinFunction, OutPinFunction},
    DataSource, VarioModeControl, MAX_PERS_IDS,
};
use crate::{
    basic_config::PERSISTENCE_TIMEOUT,
    controller::{
        helpers::{CanConfigId, IntToDuration},
        RemoteConfig,
    },
    flight_physics::polar_store,
    model::{GpsState, UnitHeight, UnitHorizontalSpeed, UnitVerticalSpeed, VarioNettoMode},
    set_snd_spreading_factor,
    system_of_units::Speed,
    utils::Variant,
    view::viewable::{
        centerview::CenterView,
        vario_infoview::{Info3View, LineView},
    },
    CanFrame, CoreController, CoreError, CoreModel, DateTime, FloatToSpeed, Frame, GenericId,
    IdleEvent, Mass, PersistenceItem, Pressure, Rotation, StfSoundMode, VarioMode, Waveform,
};

/// It is not permitted to change the sequence or assignment, as the number references the memory
/// location in the EEPROM. New memory data may only ever be inserted before the LastItem.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash, FromPrimitive, defmt::Format)]
#[repr(u16)]
pub enum PersistenceId {
    Volume = 0,
    McCready = 1,
    WaterBallast = 2,
    PilotWeight = 3,
    Glider = 4,
    VarioModeControl = 5,
    DisplayTheme = 6, // Dark = 0, Bright = 1
    Qnh = 7,
    Bugs = 8,
    Display = 9,
    TcClimbRate = 10,
    TcSpeedToFly = 11,
    Info1Vario = 12,
    Info2Vario = 13,
    Rotation = 14,
    CenterFrequency = 15,
    CenterViewCircling = 16,
    CenterViewStraight = 17,
    EmptyMass = 18,
    MaxBallast = 19,
    ReferenceWeight = 20,
    PolarValueV1 = 21,
    PolarValueV2 = 22,
    PolarValueV3 = 23,
    PolarValueSi1 = 24,
    PolarValueSi2 = 25,
    PolarValueSi3 = 26,
    GliderSymbol = 27,
    BatteryGood = 28,
    BatteryLow = 29,
    DrainPinConfig = 30,
    FlowEmpty = 31,
    FlowSlope = 32,
    FlashControl = 33,
    SpeedToFlyPinConfig = 34,
    GearPinConfig = 35,
    AirbrakesPinConfig = 36,
    GearAlarmMode = 37,
    AlarmVolume = 38,
    StfUpperLimit = 39,
    StfLowerLimit = 40,
    AvgClimbeRateSrc = 41,
    StfClimbrateAlt = 42, // no longer in use
    TcCircleHysteresis = 43,
    EnergyArrowMult = 44,
    VarioUpperLimit = 45,
    VarioLowerLimit = 46,
    Info1Stf = 47,
    Info2Stf = 48,
    Info3Vario = 49,
    Info3Stf = 50,
    UnitHorizontalSpeed = 51,
    UnitVerticalSpeed = 52,
    UnitHeight = 53,
    ClubMode = 54,
    Date = 55,
    Waveform = 56,
    SoundSpreading = 57,
    SoundStfMode = 58,
    VarioNettoMode = 59,
    LastItem = 60, // Items smaller than this are stored in eeprom

    // Special function Ids
    VarioMode = 65532,
    UserProfile = 65533,
    DeleteAll = 65534,
    #[default]
    DoNotStore = 65535,
}

/// This list defines which Ids are stored only in user profile 0
const PROFILE_0_IDS: &[PersistenceId] = &[
    PersistenceId::Glider,
    PersistenceId::EmptyMass,
    PersistenceId::MaxBallast,
    PersistenceId::ReferenceWeight,
    PersistenceId::PolarValueV1,
    PersistenceId::PolarValueV2,
    PersistenceId::PolarValueV3,
    PersistenceId::PolarValueSi1,
    PersistenceId::PolarValueSi2,
    PersistenceId::PolarValueSi3,
    PersistenceId::DrainPinConfig,
    PersistenceId::FlowEmpty,
    PersistenceId::FlowSlope,
    PersistenceId::FlashControl,
    PersistenceId::SpeedToFlyPinConfig,
    PersistenceId::GearPinConfig,
    PersistenceId::AirbrakesPinConfig,
    PersistenceId::GearAlarmMode,
    PersistenceId::ClubMode,
    PersistenceId::Date,
];

/// This list defines which data is destroyed when a profile is deleted
const DELETE_CONFIG_LIST: &[PersistenceId] = &[
    PersistenceId::Volume,
    PersistenceId::McCready,
    PersistenceId::WaterBallast,
    PersistenceId::PilotWeight,
    PersistenceId::VarioModeControl,
    PersistenceId::DisplayTheme,
    PersistenceId::Qnh,
    PersistenceId::Bugs,
    PersistenceId::Display,
    PersistenceId::TcClimbRate,
    PersistenceId::TcSpeedToFly,
    PersistenceId::Info1Vario,
    PersistenceId::Info2Vario,
    PersistenceId::Rotation,
    PersistenceId::CenterFrequency,
    PersistenceId::CenterViewCircling,
    PersistenceId::CenterViewStraight,
    PersistenceId::GliderSymbol,
    PersistenceId::BatteryGood,
    PersistenceId::BatteryLow,
    PersistenceId::FlowEmpty,
    PersistenceId::FlowSlope,
    PersistenceId::AlarmVolume,
    PersistenceId::StfUpperLimit,
    PersistenceId::StfLowerLimit,
    PersistenceId::AvgClimbeRateSrc,
    PersistenceId::StfClimbrateAlt,
    PersistenceId::TcCircleHysteresis,
    PersistenceId::EnergyArrowMult,
    PersistenceId::Info1Stf,
    PersistenceId::Info2Stf,
    PersistenceId::Info3Vario,
    PersistenceId::Info3Stf,
    PersistenceId::Waveform,
    PersistenceId::SoundSpreading,
    PersistenceId::SoundStfMode,
    PersistenceId::VarioNettoMode,
    PersistenceId::VarioUpperLimit,
    PersistenceId::VarioLowerLimit,
    PersistenceId::UnitHorizontalSpeed,
    PersistenceId::UnitVerticalSpeed,
    PersistenceId::UnitHeight,
];

/// The following data is deleted when a new glider is selected
const SPECIFIC_POLAR_SETTINGS: &[PersistenceId] = &[
    PersistenceId::EmptyMass,
    PersistenceId::MaxBallast,
    PersistenceId::ReferenceWeight,
    PersistenceId::PolarValueV1,
    PersistenceId::PolarValueV2,
    PersistenceId::PolarValueV3,
    PersistenceId::PolarValueSi1,
    PersistenceId::PolarValueSi2,
    PersistenceId::PolarValueSi3,
];

/// Check if PersistenceId is in the list of profile 0
pub fn profile_always_0(id: PersistenceId) -> bool {
    let mut is_unique = false;
    for iter_id in PROFILE_0_IDS {
        if *iter_id == id {
            is_unique = true;
            break;
        }
    }
    is_unique
}

#[derive(Clone, Copy, PartialEq)]
pub enum Echo {
    None,
    Nmea,
    Can,
    NmeaAndCan,
    NmeaAndCanNoEeprom,
}

/// Größter einstellbarer Höchstballast in kg
const MAX_BALLAST_LIMIT: f32 = 350.0;

/// Erlaubter Bereich von Zahlenwerten, bei denen ein Ausreißer Anzeige, Polare oder Sollfahrt
/// verfälschen würde. Entspricht den Editoren, in der Einheit mit dem größten Bereich.
fn valid_range(id: PersistenceId) -> Option<core::ops::RangeInclusive<f32>> {
    Some(match id {
        PersistenceId::McCready => 0.0..=10.3, // m/s
        PersistenceId::PilotWeight => 0.0..=250.0,
        PersistenceId::Qnh => 850.0..=1100.0, // hPa
        PersistenceId::EmptyMass => 5.0..=850.0,
        PersistenceId::MaxBallast => 0.0..=MAX_BALLAST_LIMIT,
        PersistenceId::ReferenceWeight => 100.0..=1000.0,
        PersistenceId::PolarValueV1 | PersistenceId::PolarValueV2 | PersistenceId::PolarValueV3 => {
            30.0..=250.0
        }
        PersistenceId::PolarValueSi1
        | PersistenceId::PolarValueSi2
        | PersistenceId::PolarValueSi3 => -15.0..=0.0,
        PersistenceId::BatteryGood | PersistenceId::BatteryLow => 7.0..=15.0,
        PersistenceId::CenterFrequency => 500.0..=1000.0,
        PersistenceId::SoundSpreading => 0.5..=2.0,
        PersistenceId::EnergyArrowMult => 0.0..=10.0,
        PersistenceId::FlowEmpty => 1.0..=200.0,
        PersistenceId::FlowSlope => -1.0..=1.0,
        PersistenceId::StfUpperLimit => 0.0..=26.0, // m/s, 50 kt
        PersistenceId::StfLowerLimit => -26.0..=0.0,
        PersistenceId::VarioUpperLimit | PersistenceId::VarioLowerLimit => -10.3..=10.3, // m/s, 20 kt
        _ => return None,
    })
}

/// Werte außerhalb von `valid_range` (auch NaN) werden verworfen, der bisherige Wert bleibt
fn is_valid(item: &PersistenceItem) -> bool {
    match valid_range(item.id) {
        Some(range) => item.to_f32().is_ok_and(|v| range.contains(&v)),
        None => true,
    }
}

/// Begrenzt Werte auf die Bereiche der Editoren. Gelöschte Zellen (0xFF) oder falsche CAN-Werte
/// dürfen keine unsinnigen Einstellungen ergeben (z. B. Zeitkonstante 0 oder negative Lautstärke).
fn limited(item: PersistenceItem) -> PersistenceItem {
    match item.id {
        PersistenceId::Volume | PersistenceId::AlarmVolume => {
            PersistenceItem::from_i8(item.id, item.to_i8().min(50))
        }
        PersistenceId::TcCircleHysteresis => {
            PersistenceItem::from_i8(item.id, item.to_i8().clamp(3, 30))
        }
        PersistenceId::TcClimbRate => limited_f32(item, 15.0, 120.0),
        PersistenceId::TcSpeedToFly => limited_f32(item, 1.0, 60.0),
        _ => item,
    }
}

/// Klemmt einen f32-Wert; ungültige Werte (NaN, inf) bleiben unverändert, damit `to_f32` sie
/// weiterhin ablehnt.
fn limited_f32(item: PersistenceItem, min: f32, max: f32) -> PersistenceItem {
    match item.to_f32() {
        Ok(v) => PersistenceItem::from_f32(item.id, v.clamp(min, max)),
        Err(_) => item,
    }
}

/// Store item content into data model
///
/// This method is also called directly from the idle-loop during start-up
pub fn restore_item(
    cc: &mut CoreController,
    cm: &mut CoreModel,
    item: PersistenceItem,
) -> Result<(), CoreError> {
    if !is_valid(&item) {
        return Err(CoreError::ParseError);
    }
    let item = limited(item);
    match item.id {
        // Gelöschte Zelle (-1): bisherige Lautstärke behalten. 0 würde auch den Alarm abschalten.
        PersistenceId::Volume | PersistenceId::AlarmVolume if item.to_i8() < 0 => {
            return Err(CoreError::ParseError)
        }
        PersistenceId::Volume => cm.config.volume = item.to_i8(),
        PersistenceId::McCready => cm.config.mc_cready = Speed::from_m_s(item.to_f32()?),
        PersistenceId::WaterBallast => cm.glider_data.water_ballast = Mass::from_kg(item.to_f32()?),
        PersistenceId::PilotWeight => cm.glider_data.pilot_weight = Mass::from_kg(item.to_f32()?),
        PersistenceId::Glider => {
            let raw_idx = if item.to_i32() as usize >= polar_store::POLARS.len() {
                0
            } else {
                item.to_i32()
            };
            cm.config.glider_idx = raw_idx;
            cm.glider_data.basic_glider_data = polar_store::POLARS[raw_idx as usize];
        }
        PersistenceId::VarioModeControl => {
            cm.control.vario_mode_control = VarioModeControl::from(item.to_u8())
        }
        PersistenceId::DisplayTheme => {
            cm.config.theme = if item.to_i32() == 0 {
                &cm.device_const.dark_theme
            } else {
                &cm.device_const.bright_theme
            }
        }
        PersistenceId::Qnh => {
            let qnh = Pressure::from_hpa(item.to_f32()?);
            cm.sensor.pressure_altitude.set_qnh(qnh)
        }
        PersistenceId::Bugs => cm.glider_data.set_bugs(item.to_f32()?),
        PersistenceId::Display => cm.config.base_display = item.to_u8().into(),
        PersistenceId::TcClimbRate => {
            let tc = item.to_f32()?;
            cm.config.av2_climb_rate_tc = tc;
            cc.av2_climb_rate.set_time_const(tc);
        }
        PersistenceId::TcSpeedToFly => {
            let tc = item.to_f32()?;
            cm.config.av_speed_to_fly_tc = tc;
            cc.av_speed_to_fly.set_time_const(tc);
        }
        PersistenceId::Info1Vario => cm.config.info1_vario = LineView::from(item.to_u8()),
        PersistenceId::Info2Vario => cm.config.info2_vario = LineView::from(item.to_u8()),
        PersistenceId::Rotation => cm.control.rotation = Rotation::from(item.to_u8()),
        PersistenceId::CenterFrequency => cm.config.snd_center_freq = item.to_f32()?,
        PersistenceId::CenterViewCircling => {
            cm.config.center_circling = CenterView::from(item.to_u8())
        }
        PersistenceId::CenterViewStraight => {
            cm.config.center_straight = CenterView::from(item.to_u8())
        }
        PersistenceId::EmptyMass => cm.glider_data.basic_glider_data.empty_mass = item.to_f32()?,
        PersistenceId::MaxBallast => {
            cm.glider_data.basic_glider_data.max_ballast = item.to_f32()?
        }
        PersistenceId::ReferenceWeight => {
            cm.glider_data.basic_glider_data.reference_weight = item.to_f32()?
        }
        PersistenceId::PolarValueV1 => {
            cm.glider_data.basic_glider_data.polar_values[0][0] = item.to_f32()?
        }
        PersistenceId::PolarValueV2 => {
            cm.glider_data.basic_glider_data.polar_values[1][0] = item.to_f32()?
        }
        PersistenceId::PolarValueV3 => {
            cm.glider_data.basic_glider_data.polar_values[2][0] = item.to_f32()?
        }
        PersistenceId::PolarValueSi1 => {
            cm.glider_data.basic_glider_data.polar_values[0][1] = item.to_f32()?
        }
        PersistenceId::PolarValueSi2 => {
            cm.glider_data.basic_glider_data.polar_values[1][1] = item.to_f32()?
        }
        PersistenceId::PolarValueSi3 => {
            cm.glider_data.basic_glider_data.polar_values[2][1] = item.to_f32()?
        }
        PersistenceId::GliderSymbol => cm.config.glider_symbol = item.to_bool(),
        PersistenceId::BatteryGood => cm.config.battery_good = item.to_f32()?,
        PersistenceId::BatteryLow => cm.config.battery_low = item.to_f32()?,
        PersistenceId::DrainPinConfig => cc
            .drain_control
            .set_pin_function(InPinFunction::from(item.to_u8()), cm),
        PersistenceId::FlowEmpty => cc.drain_control.flow_rate_offset = item.to_f32()?,
        PersistenceId::FlowSlope => cc.drain_control.flow_rate_slope = item.to_f32()?,
        PersistenceId::FlashControl => cc
            .flash_control
            .set_pin_function(OutPinFunction::from(item.to_u8())),
        PersistenceId::SpeedToFlyPinConfig => cc
            .speed_to_fly_control
            .set_pin_function(InTogglePinFunction::from(item.to_u8())),
        PersistenceId::GearPinConfig => cc
            .gear_alarm_control
            .set_gear_pin_function(InPinFunction::from(item.to_u8())),
        PersistenceId::AirbrakesPinConfig => cc
            .gear_alarm_control
            .set_airbrakes_pin_function(InPinFunction::from(item.to_u8())),
        PersistenceId::GearAlarmMode => cc
            .gear_alarm_control
            .set_gear_pin_mode(GearPins::from(item.to_u8())),
        PersistenceId::AlarmVolume => cm.control.alarm_volume = item.to_i8(),
        PersistenceId::StfUpperLimit => cm.config.stf_upper_limit = item.to_f32()?.m_s(),
        PersistenceId::StfLowerLimit => cm.config.stf_lower_limit = item.to_f32()?.m_s(),
        PersistenceId::AvgClimbeRateSrc => {
            cm.control.avg_climb_rate_src = DataSource::from(item.to_u8())
        }
        PersistenceId::StfClimbrateAlt => (),
        PersistenceId::TcCircleHysteresis => cm.config.circle_hysteresis_tc = item.to_i8(),
        PersistenceId::EnergyArrowMult => cm.control.energy_arrow_mult = item.to_f32()?,
        PersistenceId::VarioUpperLimit => cm.config.vario_upper_limit = item.to_f32()?.m_s(),
        PersistenceId::VarioLowerLimit => cm.config.vario_lower_limit = item.to_f32()?.m_s(),
        PersistenceId::Info1Stf => cm.config.info1_stf = LineView::from(item.to_u8()),
        PersistenceId::Info2Stf => cm.config.info2_stf = LineView::from(item.to_u8()),
        PersistenceId::Info3Vario => cm.config.info3_vario = Info3View::from(item.to_u8()),
        PersistenceId::Info3Stf => cm.config.info3_stf = Info3View::from(item.to_u8()),
        PersistenceId::UnitHorizontalSpeed => {
            cm.config.unit_horizontal_speed = UnitHorizontalSpeed::from(item.to_u8())
        }
        PersistenceId::UnitVerticalSpeed => {
            cm.config.unit_vertical_speed = UnitVerticalSpeed::from(item.to_u8())
        }
        PersistenceId::UnitHeight => cm.config.unit_height = UnitHeight::from(item.to_u8()),
        PersistenceId::ClubMode => cm.config.club_mode = item.to_bool(),
        PersistenceId::Date => {
            let data = item.to_4u8();
            cm.sensor.gps_date_time.mut_date().from_array_4u8(data);
        }
        PersistenceId::Waveform => {
            cm.calculated.sound_params.waveform = Waveform::from(item.to_u8())
        }
        PersistenceId::SoundSpreading => set_snd_spreading_factor(cm, item.to_f32()?),
        PersistenceId::SoundStfMode => cm.config.snd_stf_mode = StfSoundMode::from(item.to_u8()),
        PersistenceId::VarioNettoMode => {
            cm.control.vario_netto_mode = VarioNettoMode::from(item.to_u8())
        }

        // Special function Ids
        PersistenceId::UserProfile => cm.config.user_profile = item.to_u8(),

        // Not stored in EEPROM
        PersistenceId::VarioMode => cm.control.vario_mode = VarioMode::from(item.to_u8()),
        PersistenceId::DeleteAll => (),
        PersistenceId::DoNotStore => (),
        PersistenceId::LastItem => (),
    }

    // We don't know, if someone has changed glider polar settings
    cc.recalc_glider(cm);

    Ok(())
}

/// Begrenzt den Wasserballast auf 0..max_ballast des gewählten Musters
fn limit_water_ballast(cm: &CoreModel, item: PersistenceItem) -> PersistenceItem {
    match item.to_f32() {
        Ok(v) => {
            let max = cm.glider_data.basic_glider_data.max_ballast.max(0.0);
            PersistenceItem::from_f32(item.id, v.clamp(0.0, max))
        }
        Err(_) => item,
    }
}

/// Begrenzt einen zu großen Wasserballast auf den Höchstwert des Musters und meldet das über CAN
/// und NMEA. Läuft jede Sekunde, sobald alle Einstellungen geladen sind (der Ballast wird vor dem
/// Muster geladen). Nicht bei offenem Editor: Der stellt jedes Muster beim Blättern sofort ein,
/// auch solche ohne Ballast; der Ballast des Piloten ginge sonst verloren.
pub fn limit_restored_ballast(cc: &mut CoreController, cm: &mut CoreModel) {
    if cm.control.editor.active || is_loading(cc) {
        return;
    }
    let ballast = cm.glider_data.water_ballast.to_kg();
    let item = PersistenceItem::from_f32(PersistenceId::WaterBallast, ballast);
    let limited = limit_water_ballast(cm, item);
    if limited.data != item.data {
        persist_set(
            cc,
            cm,
            Variant::F32(ballast),
            PersistenceId::WaterBallast,
            Echo::NmeaAndCan,
        );
    }
}

pub fn persist_set(
    cc: &mut CoreController,
    cm: &mut CoreModel,
    variant: Variant,
    id: PersistenceId,
    echo: Echo,
) {
    let item = limited(PersistenceItem::from_variant(id, variant));
    if !is_valid(&item) {
        return; // weder übernehmen noch speichern
    }
    // Wasserballast nie über dem Höchstwert des gewählten Musters. Während des Ladens ist das
    // Muster noch nicht bekannt, dann begrenzt limit_restored_ballast() danach.
    let item = if id == PersistenceId::WaterBallast && !is_loading(cc) {
        limit_water_ballast(cm, item)
    } else {
        item
    };
    if id == PersistenceId::WaterBallast {
        cc.late_ballast = None; // Die jüngste Eingabe gilt
    }
    // silently ignore values like NAN, is_subnormal etc
    let _ = restore_item(cc, cm, item);

    if id == PersistenceId::Glider {
        // When we choose a new glider polar, the buffered own polar settings of the old glider
        // are discarded. The stored ones are deleted in store_persistence_ids() just before the
        // new glider is written.
        for polar_id in SPECIFIC_POLAR_SETTINGS {
            cc.pers_vals.remove(polar_id);
        }
    }

    // prepare data for NMEA interface
    if echo == Echo::Nmea || echo == Echo::NmeaAndCan || echo == Echo::NmeaAndCanNoEeprom {
        // Buffer NMEA datagrams in IndexSet
        let _ = cc.nmea_vals.insert(id); // send only last content
    }

    // prepare data to send via CAN bus
    if echo == Echo::Can || echo == Echo::NmeaAndCan || echo == Echo::NmeaAndCanNoEeprom {
        // Queue directly to canbus
        let frame = cm.can_frame_sys_config(CanConfigId::from(id));
        if let Some(frame) = frame {
            let _ = cc.p_tx_frames.enqueue(frame);
        }
        // The sensorbox needs fraction of water ballast to be able to generate the NMEA sentence
        if id == PersistenceId::WaterBallast {
            if let Some(frame) = cm.can_frame_sys_config(CanConfigId::WaterBallastFraction) {
                let _ = cc.p_tx_frames.enqueue(frame);
            }
        }
    }

    // prepare data to store permanently in EEPROM
    if echo != Echo::NmeaAndCanNoEeprom && (id as u16) < (PersistenceId::LastItem as u16) {
        let _ = cc.pers_vals.insert(id, item); // Buffer item to write it to EEPROM
    }

    cc.scheduler
        .after(crate::Timer::PersistSetting, PERSISTENCE_TIMEOUT.millis());
}

pub fn send_can_config_frame(
    cm: &mut CoreModel,
    cc: &mut CoreController,
    config_id: CanConfigId,
    get_set: RemoteConfig,
) {
    // get command is sent immidiatly, set command after a while, if no new changes are made
    match get_set {
        RemoteConfig::Get => {
            cc.remote_get_id = Some(config_id);
            let frame = cm.can_frame_remote_config(config_id, get_set);
            if let Some(frame) = frame {
                let _ = cc.p_tx_frames.enqueue(frame);
            }
        }
        RemoteConfig::Set => {
            cc.remote_val = Some((config_id, get_set));
            cc.scheduler
                .after(crate::Timer::PersistSetting, PERSISTENCE_TIMEOUT.millis());
        }
    }
}

pub fn send_can_test_func(cc: &mut CoreController, no: u8) {
    // send test function with parameter no to sensorbox
    let data = [0u8; 5];
    let frame = Frame::generic(
        CanFrame::empty_from_id(0)
            .push_u16(CanConfigId::CmdTestFunction as u16)
            .push_u8(no)
            .push_slice(&data),
        GenericId::SetSysSetting as u16,
    );
    let _ = cc.p_tx_frames.enqueue(frame);
}

pub fn delete_config(cm: &mut CoreModel, cc: &mut CoreController) {
    store_before_reload(cm, cc);
    cc.send_idle_event(IdleEvent::ClearEepromItems(DELETE_CONFIG_LIST));
    reload(cm, cc);
    cc.drain_control.reset_flow_rate();
    cc.late_ballast = None;
    cc.late_vario_mode.clear();
}

pub fn factory_reset(cm: &mut CoreModel, cc: &mut CoreController) {
    store_before_reload(cm, cc);
    let item = PersistenceItem::from_i8(PersistenceId::DeleteAll, 0);
    cc.send_idle_event(IdleEvent::SetEepromItem(item));
    reload(cm, cc);
    // Geladen wird nach dem Löschen nichts mehr
    reset_controller_config(cm, cc);
    cc.speed_to_fly_control.reset_config();
    cc.gear_alarm_control.reset_config();
    cc.late_ballast = None;
    cc.late_vario_mode.clear();
}

/// Einstellungen, die nur im Regler stehen und die `cm.reset()` deshalb nicht erreicht
fn reset_controller_config(cm: &mut CoreModel, cc: &mut CoreController) {
    reset_filter_times(cm, cc);
    cc.drain_control.reset_flow_rate();
    cc.drain_control.set_pin_function(InPinFunction::None, cm);
    cc.flash_control.set_pin_function(OutPinFunction::None);
    cc.speed_to_fly_control.reset_pin_function();
    cc.gear_alarm_control.reset_pin_functions();
}

fn reset_filter_times(cm: &CoreModel, cc: &mut CoreController) {
    cc.av2_climb_rate
        .set_time_const(cm.config.av2_climb_rate_tc);
    cc.av_speed_to_fly
        .set_time_const(cm.config.av_speed_to_fly_tc);
}

pub fn user_profile(cm: &mut CoreModel, cc: &mut CoreController) {
    store_before_reload(cm, cc);
    let item = PersistenceItem::from_u8(PersistenceId::UserProfile, cm.config.user_profile);
    cc.send_idle_event(IdleEvent::SetEepromItem(item));
    // Solange noch geladen wird, steht hier der Standardwert, nicht der des Piloten
    if !is_loading(cc) {
        let item = PersistenceItem::from_bool(PersistenceId::ClubMode, cm.config.club_mode);
        cc.send_idle_event(IdleEvent::SetEepromItem(item));
    }
    reload(cm, cc);
}

pub fn restore_stanard_proflile(cm: &mut CoreModel, cc: &mut CoreController) {
    store_before_reload(cm, cc);
    cc.send_idle_event(IdleEvent::RestoreToSandardProfile);
    reload(cm, cc);
}

/// Im Vereinsmodus wird bei neuem Tag auf das Standardprofil zurückgesetzt, aber nur
/// am Boden (Fahrt bekannt und unter dieser Grenze) und höchstens einmal je Einschaltvorgang.
const CLUB_RESET_MAX_SPEED_KMH: f32 = 40.0;

pub fn set_date_time(cm: &mut CoreModel, cc: &mut CoreController, date_time: DateTime) {
    // Solange geladen wird, sind Vereinsmodus und gespeichertes Datum noch nicht bekannt
    if cm.control.alive_ticks < 10 || cm.sensor.gps_state == GpsState::NoGps || is_loading(cc) {
        return;
    }
    let new_date = *date_time.date();
    let old_date = *cm.sensor.gps_date_time.date();
    cm.sensor.gps_date_time = date_time;

    if !cm.config.club_mode {
        // Wird der Vereinsmodus später wieder eingeschaltet, zählt erst der nächste neue Tag
        cc.club_reset_pending = false;
    }
    if new_date != old_date {
        if cm.config.club_mode {
            // Das Datum wird erst beim Zurücksetzen gespeichert. Würde es schon im Flug
            // gespeichert, fiele das Zurücksetzen am nächsten Flugtag aus.
            cc.club_reset_pending = true;
        } else {
            let data = new_date.as_array_4u8();
            let item = PersistenceItem::from_array_4u8(PersistenceId::Date, data);
            cc.send_idle_event(IdleEvent::SetEepromItem(item));
        }
    }

    if cc.club_reset_pending
        && cm.config.club_mode
        && !cc.club_reset_done
        && cm.sensor.gps_speed_valid
        && cm.sensor.gps_ground_speed < CLUB_RESET_MAX_SPEED_KMH.km_h()
        // bei starkem Gegenwind ist die Fahrt über Grund auch im Flug klein
        && cm.sensor.airspeed.tas() < CLUB_RESET_MAX_SPEED_KMH.km_h()
    {
        store_before_reload(cm, cc);
        cc.club_reset_pending = false;
        cc.club_reset_done = true;
        let item = PersistenceItem::from_u8(PersistenceId::UserProfile, 1);
        cc.send_idle_event(IdleEvent::SetEepromItem(item));
        cc.send_idle_event(IdleEvent::RestoreToSandardProfile);
        // Das Datum zuletzt: Fällt vorher der Strom aus, wird nach dem Einschalten neu begonnen
        let data = new_date.as_array_4u8();
        let item = PersistenceItem::from_array_4u8(PersistenceId::Date, data);
        cc.send_idle_event(IdleEvent::SetEepromItem(item));
        reload(cm, cc);
    }
}

/// Vor Profilwechsel und Zurücksetzen: Noch wartende Werte gehören zum alten Profil und würden
/// sonst erst danach, also ins neue Profil, geschrieben.
fn store_before_reload(cm: &mut CoreModel, cc: &mut CoreController) {
    send_remote_value(cm, cc);
    store_eeprom(cc);
}

/// So oft wird das Speichern höchstens um PERSISTENCE_TIMEOUT verschoben (zusammen 10 s). Das
/// Kopieren des Standardprofils und das Laden dauern auch mit Wiederholungen nicht so lange.
pub(super) const RELOAD_WAIT: u8 = 20;

/// Standardwerte einstellen und die Einstellungen neu aus dem EEPROM laden lassen
fn reload(cm: &mut CoreModel, cc: &mut CoreController) {
    // 0 gehört dem Laden beim Einschalten
    cc.reload_number = cc.reload_number.wrapping_add(1).max(1);
    cc.reload_wait = RELOAD_WAIT;
    cc.send_idle_event(IdleEvent::RestoreEepromItems(cc.reload_number));
    cm.reset();
    // Ein Profil ohne eigene Filterzeiten bekommt die Standardwerte
    reset_filter_times(cm, cc);
    // Ohne EEPROM kommt kein Wert, der die Polare neu rechnen ließe
    cc.polar.recalc_glider(&cm.glider_data);
    cc.scheduler
        .after(crate::Timer::PersistSetting, PERSISTENCE_TIMEOUT.millis());
}

/// Nach Einschalten, Profilwechsel oder Zurücksetzen sind noch nicht alle Einstellungen geladen
pub fn is_loading(cc: &CoreController) -> bool {
    cc.reload_wait > 0
}

/// Ballast, wie ihn Sensorbox oder NMEA-Gerät melden
#[derive(Clone, Copy)]
pub enum ExternalBallast {
    Mass(Mass),
    /// Anteil am Höchstballast des Musters, 0..1
    Fraction(f32),
}

/// Ballast von außen übernehmen. Unzulässige Werte werden verworfen, der bisherige bleibt.
/// Während des Ladens ist das Muster noch nicht bekannt: Der Wert wird bis zum Ende gemerkt.
pub fn set_external_ballast(
    cc: &mut CoreController,
    cm: &mut CoreModel,
    ballast: ExternalBallast,
    echo: Echo,
) {
    if is_loading(cc) {
        let valid = match ballast {
            ExternalBallast::Mass(mass) => (0.0..=MAX_BALLAST_LIMIT).contains(&mass.to_kg()),
            ExternalBallast::Fraction(fraction) => (0.0..=1.0).contains(&fraction),
        };
        if valid {
            cc.late_ballast = Some((ballast, echo));
        }
        return;
    }
    let max = cm.glider_data.basic_glider_data.max_ballast;
    let mass = match ballast {
        ExternalBallast::Mass(mass) if (0.0..=max).contains(&mass.to_kg()) => mass,
        ExternalBallast::Fraction(fraction) if (0.0..=1.0).contains(&fraction) => {
            cm.glider_data.set_ballast_fraction(fraction);
            cm.glider_data.water_ballast
        }
        _ => return,
    };
    persist_set(
        cc,
        cm,
        Variant::Mass(mass),
        PersistenceId::WaterBallast,
        echo,
    );
}

/// Was während des Ladens von außen kam und erst mit den geladenen Einstellungen prüfbar ist
fn apply_late_values(cc: &mut CoreController, cm: &mut CoreModel) {
    for (vario_mode, source) in core::mem::take(&mut cc.late_vario_mode) {
        set_vario_mode(cm, cc, vario_mode, source);
    }
    if let Some((ballast, echo)) = cc.late_ballast.take() {
        set_external_ballast(cc, cm, ballast, echo);
    }
}

/// Die Hauptschleife hat alle Einstellungen des Auftrags `number` geschickt
pub(super) fn settings_loaded(cc: &mut CoreController, cm: &mut CoreModel, number: u8) {
    if number != cc.reload_number {
        // Inzwischen wurde erneut gewechselt: Reste des übersprungenen Profils verwerfen
        cm.reset();
        reset_controller_config(cm, cc);
        return;
    }
    cc.reload_wait = 0;
    // Was während des Ladens verstellt wurde, hat der geladene Wert überschrieben. In der
    // Reihenfolge der Eingabe: Eigene Polarenwerte stehen immer hinter dem Muster (persist_set).
    let mut items = Vec::<PersistenceItem, MAX_PERS_IDS>::new();
    items.extend(cc.pers_vals.values().copied());
    for item in items {
        let _ = restore_item(cc, cm, item);
    }
    // Sofort, bevor der Sekundentakt den geladenen Ballast erneut meldet
    apply_late_values(cc, cm);
}

// This function is called by Timer::PersistSetting after a short period to avoid
// flooting EEPROM and NMEA Interface with to much data
pub fn store_persistence_ids(cm: &mut CoreModel, cc: &mut CoreController) {
    send_remote_value(cm, cc);

    // Solange geladen wird, gilt noch der Standardwert oder ein Wert, den das Laden gleich
    // überschreibt: weder speichern noch über NMEA melden.
    cc.reload_wait = cc.reload_wait.saturating_sub(1);
    if cc.reload_wait > 0 {
        cc.scheduler
            .after(crate::Timer::PersistSetting, PERSISTENCE_TIMEOUT.millis());
        return;
    }
    apply_late_values(cc, cm); // falls die Endmarke ausblieb
    store_eeprom(cc);

    let mut ids = Vec::<PersistenceId, MAX_PERS_IDS>::new();
    // We must first copy the ids into a Vec, because we can't borrow cc twice
    for id in cc.nmea_vals.iter() {
        let _ = ids.push(*id);
    }
    cc.nmea_vals.clear();
    while let Some(id) = ids.pop() {
        // Send data via NMEA
        cc.nmea_send_config_data(id);
    }
}

fn store_eeprom(cc: &mut CoreController) {
    let mut items = Vec::<PersistenceItem, MAX_PERS_IDS>::new();

    // We must first copy the ids into a Vec, because we can't borrow cc twice
    for (_id, item) in cc.pers_vals.iter() {
        let _ = items.push(*item);
    }
    cc.pers_vals.clear();
    // Neues Muster: erst die eigenen Polarwerte des alten löschen, dann sofort das Muster
    // schreiben (verhindert neues Muster mit alten Eigenwerten), danach die übrigen Werte.
    if let Some(pos) = items.iter().position(|i| i.id == PersistenceId::Glider) {
        let glider = items.swap_remove(pos);
        cc.send_idle_event(IdleEvent::ClearEepromItems(SPECIFIC_POLAR_SETTINGS));
        cc.send_idle_event(IdleEvent::SetEepromItem(glider));
    }
    while let Some(item) = items.pop() {
        // Store data in EEPROM
        cc.send_idle_event(IdleEvent::SetEepromItem(item));
    }
}

/// send remote value if necessary
fn send_remote_value(cm: &mut CoreModel, cc: &mut CoreController) {
    if let Some((config_id, get_set)) = cc.remote_val {
        let frame = cm.can_frame_remote_config(config_id, get_set);
        if let Some(frame) = frame {
            let _ = cc.p_tx_frames.enqueue(frame);
        }
        cc.remote_val = None;
    }
}

pub fn set_vario_mode(
    cm: &mut CoreModel,
    cc: &mut CoreController,
    vario_mode: VarioMode,
    source: VarioModeControl,
) {
    if is_loading(cc) {
        // Wer den Modus bestimmt, ist noch nicht bekannt: je Quelle den letzten Befehl merken
        cc.late_vario_mode.retain(|(_, s)| *s != source);
        let _ = cc.late_vario_mode.push((vario_mode, source));
        return;
    }
    #[allow(clippy::if_same_then_else)]
    let vario_mode = if source == cm.control.vario_mode_control {
        vario_mode
    } else if source == VarioModeControl::Can
        && cm.control.vario_mode_control == VarioModeControl::Nmea
    {
        vario_mode
    } else {
        cm.control.vario_mode
    };

    if vario_mode != cm.control.vario_mode {
        let echo = match source {
            VarioModeControl::Auto | VarioModeControl::InputPin => Echo::NmeaAndCan,
            VarioModeControl::Nmea => Echo::Can,
            VarioModeControl::Can => Echo::Nmea,
        };
        persist_set(
            cc,
            cm,
            Variant::U8(vario_mode as u8),
            PersistenceId::VarioMode,
            echo,
        );
    }
}

mod calculated;
mod config;
mod control;
mod device;
mod device_const;
pub mod device_info;
pub mod editable;
mod fw_update;
pub mod menu;
mod sensor;

use crate::{
    flight_physics::{polar_store, GliderData},
    model::fw_update::FwUpdate,
};
use calculated::Calculated;
pub use config::{
    BaseDisplay, Config, DisplayTheme, Overlay1Display, Overlay2Display, OverlayMode, StfSoundMode,
    TypeOfInfo, UnitHeight, UnitHorizontalSpeed, UnitVerticalSpeed,
};
pub use control::{
    CirclingDirection, Control, DataSource, FlyMode, SystemState, TcrMode, VarioMode,
    VarioModeControl, VarioNettoMode, VisibleIcon,
};
use device::Device;
pub use device_const::{
    DeviceConst, DisplaySizes, HorizonSizes, Images, Misc, Palette, Sizes, VarioSizes,
    VisibleIconData,
};
pub use editable::Editable;
pub use sensor::{GpsState, Sensor};

/// Data model for the entire device
///
/// In the CoreModel all variables of the display are kept in a structure, which is used by
/// different modules. The CoreModel is filled by the CoreController, which holds the different
/// channels to the data sources like Larus, controls, sensors, inputs and time. The View
/// modules display the data contents. The LCD display and the sound system are the most
/// important ones.
#[derive(Clone, Copy)]
pub struct CoreModel {
    pub calculated: Calculated,
    pub config: Config,
    pub control: Control,
    pub device: Device,
    pub device_const: &'static DeviceConst,
    pub fw_update: FwUpdate,
    pub glider_data: GliderData,
    pub sensor: Sensor,
}

impl CoreModel {
    /// Bartsteigen stammt aus der GPS-Höhe oder vom Master: ohne beide ist es veraltet
    pub fn thermal_climb_available(&self) -> bool {
        self.control.avg_climb_slave_ticks > 0 || self.sensor.gps_state != GpsState::NoGps
    }

    pub fn new(device_const: &'static DeviceConst, uuid: u32) -> Self {
        defmt::info!("Device UUID: {=u32:#x}", &uuid);
        let calculated = Calculated::default();
        let config = Config::default(&device_const.dark_theme, uuid);
        let control = Control::default();
        let device = Device::default();
        let fw_update = FwUpdate::default();
        let glider_data = GliderData::from_basic_glider_data(*polar_store::from_raw_idx(
            config.glider_idx as usize,
        ));

        let sensor = Sensor::default();
        CoreModel {
            calculated,
            config,
            control,
            device,
            device_const,
            fw_update,
            glider_data,
            sensor,
        }
    }

    pub fn reset(&mut self) {
        // Der Verstärker behält seine Einstellung, bis ihm eine andere gemeldet wird
        let gain = self.calculated.sound_params.gain;
        self.calculated = Calculated::default();
        self.calculated.sound_params.gain = gain;
        self.config = Config::default(&self.device_const.dark_theme, self.config.uuid);
        // Hauptrolle am Bus, Schalterstellungen und der von außen befohlene Modus werden nur bei
        // Änderungen gemeldet
        self.control = Control {
            is_can_master: self.control.is_can_master,
            hw_pins: self.control.hw_pins,
            vario_mode: self.control.vario_mode,
            ..Control::default()
        };
        self.device = Device::default();
        self.glider_data = GliderData::from_basic_glider_data(*polar_store::from_raw_idx(
            self.config.glider_idx as usize,
        ));
        self.sensor = Sensor::default();
    }

    pub fn alive_ms(&self) -> u32 {
        self.control.alive_ticks.wrapping_mul(100)
    }
}

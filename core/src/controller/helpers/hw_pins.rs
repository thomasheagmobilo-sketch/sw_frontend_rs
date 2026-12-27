use crate::{
    model::{Overlay1Display, TypeOfInfo, VisibleIcon},
    CoreModel, FloatToMass, PinState, VarioMode,
};

pub const PIN_NONE: &str = "Not connected";
pub const PIN_IN_CLOSE: &str = "When closed";
pub const PIN_IN_OPEN: &str = "When opened";

#[derive(Clone, Copy, PartialEq)]
pub enum InPinFunction {
    None,
    OnClose,
    OnOpen,
}

impl From<u8> for InPinFunction {
    fn from(value: u8) -> Self {
        match value {
            1 => InPinFunction::OnClose,
            2 => InPinFunction::OnOpen,
            _ => InPinFunction::None,
        }
    }
}

impl From<&str> for InPinFunction {
    fn from(value: &str) -> Self {
        match value {
            PIN_IN_CLOSE => InPinFunction::OnClose,
            PIN_IN_OPEN => InPinFunction::OnOpen,
            _ => InPinFunction::None,
        }
    }
}

impl InPinFunction {
    pub fn as_str(&self) -> &'static str {
        match self {
            InPinFunction::None => PIN_NONE,
            InPinFunction::OnClose => PIN_IN_CLOSE,
            InPinFunction::OnOpen => PIN_IN_OPEN,
        }
    }
}

pub const PIN_IN_TOGGLE: &str = "When toggled";

#[derive(Clone, Copy, PartialEq)]
pub enum InTogglePinFunction {
    None,
    OnClose,
    OnOpen,
    OnToggled,
}

impl From<u8> for InTogglePinFunction {
    fn from(value: u8) -> Self {
        match value {
            1 => InTogglePinFunction::OnClose,
            2 => InTogglePinFunction::OnOpen,
            3 => InTogglePinFunction::OnToggled,
            _ => InTogglePinFunction::None,
        }
    }
}

impl From<&str> for InTogglePinFunction {
    fn from(value: &str) -> Self {
        match value {
            PIN_IN_CLOSE => InTogglePinFunction::OnClose,
            PIN_IN_OPEN => InTogglePinFunction::OnOpen,
            PIN_IN_TOGGLE => InTogglePinFunction::OnToggled,
            _ => InTogglePinFunction::None,
        }
    }
}

impl InTogglePinFunction {
    pub fn as_str(&self) -> &'static str {
        match self {
            InTogglePinFunction::None => PIN_NONE,
            InTogglePinFunction::OnClose => PIN_IN_CLOSE,
            InTogglePinFunction::OnOpen => PIN_IN_OPEN,
            InTogglePinFunction::OnToggled => PIN_IN_TOGGLE,
        }
    }
}

pub const PIN_OUT_CLOSE: &str = "Active: close";
pub const PIN_OUT_OPEN: &str = "Active: open";

#[derive(Clone, Copy, PartialEq)]
pub enum OutPinFunction {
    None,
    Closed,
    Opened,
}

impl From<u8> for OutPinFunction {
    fn from(value: u8) -> Self {
        match value {
            1 => OutPinFunction::Closed,
            2 => OutPinFunction::Opened,
            _ => OutPinFunction::None,
        }
    }
}

impl From<&str> for OutPinFunction {
    fn from(value: &str) -> Self {
        match value {
            PIN_OUT_CLOSE => OutPinFunction::Closed,
            PIN_OUT_OPEN => OutPinFunction::Opened,
            _ => OutPinFunction::None,
        }
    }
}

impl OutPinFunction {
    pub fn as_str(&self) -> &'static str {
        match self {
            OutPinFunction::None => PIN_NONE,
            OutPinFunction::Closed => PIN_OUT_CLOSE,
            OutPinFunction::Opened => PIN_OUT_OPEN,
        }
    }
}

pub struct DrainControl {
    pin_function: InPinFunction,
    pin_state: PinState,
    is_flowing: bool,
    pub flow_rate_offset: f32, // flow rate [l/min] at 0kg ballast
    pub flow_rate_slope: f32,  // flow rate dif [l/min*s per l]
}

impl Default for DrainControl {
    fn default() -> Self {
        DrainControl {
            pin_function: InPinFunction::None,
            pin_state: PinState::High,
            is_flowing: false,
            flow_rate_offset: 30.0, // l/min
            flow_rate_slope: 0.0,   // l/min*kg*s
        }
    }
}

impl DrainControl {
    pub fn set_state(&mut self, cm: &mut CoreModel, pin_state: PinState) {
        self.pin_state = pin_state;
        cm.control.hw_pins.in_drain = pin_state;
        self.adjust(cm);
    }

    pub fn tick_1s(&mut self, cm: &mut CoreModel) {
        if self.is_flowing {
            let flow_rate =
                self.flow_rate_offset + cm.glider_data.water_ballast.to_kg() * self.flow_rate_slope;
            cm.glider_data.water_ballast -= (flow_rate / 60.0).kg();
            if cm.glider_data.water_ballast.to_kg() <= 0.0 {
                cm.glider_data.water_ballast = 0.0.kg();
            }
            self.adjust(cm);
        }
    }

    /// Abflussrate zurück auf den Standard
    pub fn reset_flow_rate(&mut self) {
        let standard = Self::default();
        self.flow_rate_offset = standard.flow_rate_offset;
        self.flow_rate_slope = standard.flow_rate_slope;
    }

    pub fn is_flowing(&self) -> bool {
        self.is_flowing
    }

    pub fn pin_function(&self) -> InPinFunction {
        self.pin_function
    }

    pub fn set_pin_function(&mut self, pin_function: InPinFunction, cm: &mut CoreModel) {
        self.pin_function = pin_function;
        self.adjust(cm);
    }

    fn adjust(&mut self, cm: &mut CoreModel) {
        self.is_flowing = if cm.glider_data.water_ballast.to_kg() <= 0.0 {
            false
        } else {
            match self.pin_function {
                InPinFunction::OnClose => match self.pin_state {
                    PinState::High => false,
                    PinState::Low => true,
                },
                InPinFunction::OnOpen => match self.pin_state {
                    PinState::High => true,
                    PinState::Low => false,
                },
                InPinFunction::None => false,
            }
        };

        let mode = cm.device_const.misc.overlay_mode;
        if self.is_flowing {
            if cm.config.overlay1_display == Overlay1Display::None {
                cm.config.overlay1_display = Overlay1Display::Info(mode);
                cm.config.type_of_info = TypeOfInfo::WaterBallast;
            }
        } else if cm.config.type_of_info == TypeOfInfo::WaterBallast {
            cm.config.type_of_info = TypeOfInfo::None;
            if cm.config.overlay1_display == Overlay1Display::Info(mode) {
                cm.config.overlay1_display = Overlay1Display::None;
            }
        }
    }
}

pub struct FlashControl {
    pin_function: OutPinFunction,
    pub test_counter: u8,
    // Ausgang noch einmal auf Aus stellen, nachdem die Funktion abgewählt wurde
    pending_off: Option<PinState>,
}

impl Default for FlashControl {
    fn default() -> Self {
        FlashControl {
            pin_function: OutPinFunction::None,
            test_counter: 0,
            pending_off: None,
        }
    }
}

impl FlashControl {
    pub fn tick_1s(&mut self, cm: &mut CoreModel) -> Option<PinState> {
        if let Some(state) = self.pending_off.take() {
            cm.control.hw_pins.out_flash = state;
            return Some(state);
        }
        if self.test_counter > 0 {
            self.test_counter -= 1;
            return self.switch_on(cm);
        }
        if cm.sensor.airspeed.ias().to_km_h() > 40.0 {
            self.switch_on(cm)
        } else {
            self.switch_off(cm)
        }
    }

    pub fn activate_test(&mut self) {
        self.test_counter = 10;
    }

    pub fn pin_function(&self) -> OutPinFunction {
        self.pin_function
    }

    pub fn set_pin_function(&mut self, pin_function: OutPinFunction) {
        self.pending_off = match (pin_function, self.pin_function) {
            (OutPinFunction::None, OutPinFunction::None) => self.pending_off,
            (OutPinFunction::None, OutPinFunction::Closed) => Some(PinState::High),
            (OutPinFunction::None, OutPinFunction::Opened) => Some(PinState::Low),
            _ => None,
        };
        self.pin_function = pin_function;
    }

    fn switch_on(&mut self, cm: &mut CoreModel) -> Option<PinState> {
        let state = match self.pin_function {
            OutPinFunction::None => return None,
            OutPinFunction::Closed => PinState::Low,
            OutPinFunction::Opened => PinState::High,
        };
        cm.control.hw_pins.out_flash = state;
        Some(state)
    }

    fn switch_off(&mut self, cm: &mut CoreModel) -> Option<PinState> {
        let state = match self.pin_function {
            OutPinFunction::None => return None,
            OutPinFunction::Closed => PinState::High,
            OutPinFunction::Opened => PinState::Low,
        };
        cm.control.hw_pins.out_flash = state;
        Some(state)
    }
}

pub struct SpeedToFlyControl {
    pin_function: InTogglePinFunction,
    vario_mode: VarioMode,
    // raw pin state: the function may be loaded after the first pin event
    raw_state: Option<PinState>,
}

impl Default for SpeedToFlyControl {
    fn default() -> Self {
        SpeedToFlyControl {
            pin_function: InTogglePinFunction::None,
            vario_mode: VarioMode::Vario,
            raw_state: None,
        }
    }
}

impl SpeedToFlyControl {
    /// Einstellung zurück auf den Standard; die Schalterstellung bleibt bekannt
    pub fn reset_config(&mut self) {
        *self = SpeedToFlyControl {
            raw_state: self.raw_state,
            ..Self::default()
        };
    }

    /// Wie `reset_config`, der getastete Modus bleibt. Ein Schalter gibt ihn beim Laden neu vor.
    pub fn reset_pin_function(&mut self) {
        use InTogglePinFunction::{OnClose, OnOpen};
        if matches!(self.pin_function, OnClose | OnOpen) {
            self.vario_mode = VarioMode::Vario;
        }
        self.pin_function = InTogglePinFunction::None;
    }

    pub fn set_state(&mut self, cm: &mut CoreModel, pin_state: PinState) {
        cm.control.hw_pins.in_speed_to_fly = pin_state;
        self.raw_state = Some(pin_state);
        self.apply_state(pin_state);
    }

    fn apply_state(&mut self, pin_state: PinState) {
        self.vario_mode = match pin_state {
            PinState::High => match self.pin_function {
                InTogglePinFunction::None => return,
                InTogglePinFunction::OnClose => VarioMode::Vario,
                InTogglePinFunction::OnOpen => VarioMode::SpeedToFly,
                InTogglePinFunction::OnToggled => return,
            },
            PinState::Low => match self.pin_function {
                InTogglePinFunction::None => return,
                InTogglePinFunction::OnClose => VarioMode::SpeedToFly,
                InTogglePinFunction::OnOpen => VarioMode::Vario,
                InTogglePinFunction::OnToggled => !self.vario_mode,
            },
        };
    }

    pub fn pin_function(&self) -> InTogglePinFunction {
        self.pin_function
    }

    pub fn set_pin_function(&mut self, pin_function: InTogglePinFunction) {
        self.pin_function = pin_function;
        // A pin state seen before the function was known counts now (not for toggling)
        if let Some(pin_state) = self.raw_state {
            if pin_function != InTogglePinFunction::OnToggled {
                self.apply_state(pin_state);
            }
        }
    }

    pub fn vario_mode(&self) -> VarioMode {
        self.vario_mode
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum GearPins {
    OnePinMode,
    TwoPinMode,
}

pub const ONE_PIN_MODE: &str = "One Pin Mode";
pub const TWO_PIN_MODE: &str = "Two Pin Mode";

impl GearPins {
    pub fn as_str(&self) -> &'static str {
        match self {
            GearPins::OnePinMode => ONE_PIN_MODE,
            GearPins::TwoPinMode => TWO_PIN_MODE,
        }
    }
}

impl From<u8> for GearPins {
    fn from(value: u8) -> Self {
        match value {
            1 => GearPins::TwoPinMode,
            _ => GearPins::OnePinMode,
        }
    }
}

impl From<&str> for GearPins {
    fn from(value: &str) -> Self {
        match value {
            ONE_PIN_MODE => GearPins::OnePinMode,
            _ => GearPins::TwoPinMode,
        }
    }
}

pub struct GearAlarmControl {
    gear_pins: GearPins,
    pin_gear_or_both_function: InPinFunction,
    pin_airbrakes_function: InPinFunction,
    // raw pin states: the function may be loaded after the first pin event
    raw_gear: Option<PinState>,
    raw_airbrakes: Option<PinState>,
    silent_mode: bool,
}

impl Default for GearAlarmControl {
    fn default() -> Self {
        GearAlarmControl {
            gear_pins: GearPins::TwoPinMode,
            pin_gear_or_both_function: InPinFunction::None,
            pin_airbrakes_function: InPinFunction::None,
            raw_gear: None,
            raw_airbrakes: None,
            silent_mode: false,
        }
    }
}

/// True if the pin is in its active state according to the configured function
fn pin_is_active(function: InPinFunction, state: Option<PinState>) -> bool {
    matches!(
        (function, state),
        (InPinFunction::OnClose, Some(PinState::Low))
            | (InPinFunction::OnOpen, Some(PinState::High))
    )
}

impl GearAlarmControl {
    /// Einstellungen zurück auf den Standard; die Schalterstellungen bleiben bekannt
    pub fn reset_config(&mut self) {
        *self = GearAlarmControl {
            raw_gear: self.raw_gear,
            raw_airbrakes: self.raw_airbrakes,
            ..Self::default()
        };
    }

    /// Wie `reset_config`, stummgeschaltet bleibt stumm
    pub fn reset_pin_functions(&mut self) {
        let silent_mode = self.silent_mode;
        self.reset_config();
        self.silent_mode = silent_mode;
    }

    // sets the pin state and returns true, if the alarm sound is wanted
    pub fn set_gear_pin_state(&mut self, cm: &mut CoreModel, state: PinState) -> bool {
        self.raw_gear = Some(state);
        cm.control.hw_pins.in_gear = state;
        self.alarm_is_active(cm)
    }

    // true while the alarm condition exists, regardless of silent mode
    fn alarm_condition(&self) -> bool {
        let gear = pin_is_active(self.pin_gear_or_both_function, self.raw_gear);
        match self.gear_pins {
            GearPins::OnePinMode => gear,
            GearPins::TwoPinMode => {
                gear && pin_is_active(self.pin_airbrakes_function, self.raw_airbrakes)
            }
        }
    }

    // true, if the alarm is present and not silenced by the pilot
    pub fn is_audible(&self) -> bool {
        self.alarm_condition() && !self.silent_mode
    }

    pub fn silent_mode(&mut self, cm: &mut CoreModel) {
        self.silent_mode = true;
        cm.control.vislible_icons.show(VisibleIcon::GearAlarm);
        // close only the own overlay, not a foreign one
        if cm.config.type_of_info == TypeOfInfo::GearAlarm {
            if let Overlay1Display::Info(_) = cm.config.overlay1_display {
                cm.config.overlay1_display = Overlay1Display::None;
            }
            cm.config.type_of_info = TypeOfInfo::None;
        }
    }

    pub fn gear_pin_function(&self) -> InPinFunction {
        self.pin_gear_or_both_function
    }

    pub fn set_gear_pin_function(&mut self, function: InPinFunction) {
        self.pin_gear_or_both_function = function;
    }

    pub fn set_airbrakes_pin_state(&mut self, cm: &mut CoreModel, state: PinState) -> bool {
        self.raw_airbrakes = Some(state);
        cm.control.hw_pins.in_breakes = state;
        self.alarm_is_active(cm)
    }

    pub fn airbrakes_pin_function(&self) -> InPinFunction {
        self.pin_airbrakes_function
    }

    pub fn set_airbrakes_pin_function(&mut self, function: InPinFunction) {
        self.pin_airbrakes_function = function;
    }

    pub fn gear_pin_mode(&self) -> GearPins {
        self.gear_pins
    }

    pub fn set_gear_pin_mode(&mut self, mode: GearPins) {
        self.gear_pins = mode;
    }

    /// Während des Ladens fehlt kurz die Pinfunktion. Das ist kein Ende der Warnung, das die
    /// Stummschaltung aufhebt.
    pub fn tick_1s(&mut self, cm: &mut CoreModel, loading: bool) -> bool {
        let silent_mode = self.silent_mode;
        let active = self.alarm_is_active(cm);
        if loading {
            self.silent_mode = silent_mode;
        }
        active
    }

    // Evaluates the raw pin states with the current configuration, shows or hides the overlay
    // and returns true, if the alarm sound is wanted (alarm present and not silenced).
    pub fn alarm_is_active(&mut self, cm: &mut CoreModel) -> bool {
        let alarm = self.alarm_condition();

        let mode = cm.device_const.misc.overlay_mode;
        if alarm {
            if !self.silent_mode {
                // the alarm may displace the water ballast info, but no other overlay
                let free = match cm.config.overlay1_display {
                    Overlay1Display::None => true,
                    Overlay1Display::Info(_) => cm.config.type_of_info == TypeOfInfo::WaterBallast,
                    _ => false,
                };
                if free {
                    cm.config.overlay1_display = Overlay1Display::Info(mode);
                    cm.config.type_of_info = TypeOfInfo::GearAlarm;
                }
            } else {
                // Nach dem Neuladen der Einstellungen fehlt das Symbol
                cm.control.vislible_icons.show(VisibleIcon::GearAlarm);
            }
        } else {
            if cm.config.type_of_info == TypeOfInfo::GearAlarm {
                cm.config.type_of_info = TypeOfInfo::None;
                if cm.config.overlay1_display == Overlay1Display::Info(mode) {
                    cm.config.overlay1_display = Overlay1Display::None;
                }
            }
            cm.control.vislible_icons.hide(VisibleIcon::GearAlarm);
            self.silent_mode = false;
        }
        alarm && !self.silent_mode
    }
}

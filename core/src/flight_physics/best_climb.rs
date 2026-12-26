//! Best Climb: Auswertung der vom Sensor geschätzten Thermik.
//!
//! Der Sensor schätzt den Aufwind luftmassenfest als Glocke `w(ρ) = w0·exp(−(ρ/R)²)` und sendet
//! Stärke, Radius, Kernlage relativ zum Flugzeug und eine Konfidenz in einem CAN-Frame (0x12c).
//! Das Display schätzt nichts selbst. Es rechnet aus diesen Werten und der Kreisflugpolare:
//!
//! * wohin der Kreis zu verlagern ist (Hauptaussage),
//! * welche Querneigung das meiste Steigen bringt (Zusatz),
//! * wie viel Steigen gerade verschenkt wird (Versatz und Querneigung getrennt).
//!
//! Ohne gültige Daten gibt es keinen Ersatzwert, sondern einen Zustand ohne Zahlen.
//!
//! Alle Größen in SI-Einheiten, Winkel in Radiant, Geschwindigkeiten als TAS.

#[allow(unused_imports)]
use micromath::F32Ext;

pub const G: f32 = 9.80665;
/// Suchbereich der Soll-Querneigung
pub const BANK_MIN: f32 = 15.0 * DEG;
pub const BANK_MAX: f32 = 60.0 * DEG;
pub const DEG: f32 = core::f32::consts::PI / 180.0;
/// Unterhalb dieser Querneigung gibt es keinen auswertbaren Kreis
pub const BANK_CIRCLING_MIN: f32 = 8.0 * DEG;
/// Abstand zur Überziehgeschwindigkeit, mit dem das Optimum gerechnet wird.
///
/// Die Überziehgeschwindigkeit ist ein Rechenwert aus Flächenbelastung und angenommenem
/// Höchstauftriebsbeiwert, kein Handbuchwert. Die Abstände tragen diese Unsicherheit: bis
/// 0.4.1.1-Runde 6 galten 1,08 und 1,04, seither 1,12 und 1,08 (entspricht einem Beiwert von
/// 1,20 bzw. 1,29 statt 1,5).
pub const STALL_MARGIN_OPT: f32 = 1.12;
/// Unterhalb dieses Abstands wird gewarnt
pub const STALL_MARGIN_WARN: f32 = 1.08;
/// Bis zu dieser Querneigung wächst die Überziehgeschwindigkeit mit √(1/cos φ); darüber bleibt
/// sie beim Wert für 85° (das 3,4-Fache), damit nichts unendlich wird.
pub const STALL_BANK_CAP: f32 = 85.0 * DEG;
/// Größte Fahrt, mit der noch eine Empfehlung gerechnet wird (m/s)
pub const TAS_MAX: f32 = 150.0;
/// Größter angezeigter Verlust in Zehntel m/s
pub const LOSS_DM_MAX: i16 = 999;
/// Verlustgrenzen der Ampel in m/s
pub const LOSS_GREEN: f32 = 0.10;
pub const LOSS_YELLOW: f32 = 0.25;
/// Breite des flachen Optimums: Querneigungen, die höchstens so viel schlechter sind
pub const BAND_LOSS: f32 = 0.05;
/// Unterhalb dieser Konfidenz wird keine Empfehlung gezeigt
pub const CONFIDENCE_MIN: f32 = 0.30;
/// Ist die Empfehlung einmal da, bleibt sie bis unter diese Konfidenz stehen (kein Flackern)
pub const CONFIDENCE_HOLD: f32 = 0.20;
/// Ohne Frame gilt der Sensor nach so vielen 100-ms-Takten als stumm
pub const STALE_RX_TICKS: u32 = 20;
/// Steht der Zähler so lange, rechnet der Schätzer nicht mehr
pub const STALE_COUNTER_TICKS: u32 = 30;
/// Ab diesem Versatz lohnt eine Verlagerung
pub const SHIFT_MIN_M: f32 = 15.0;
/// Halbe Breite des Fensters "jetzt aufrichten" um die Kernrichtung
pub const SHIFT_NOW_HALF_WIDTH: f32 = 25.0 * DEG;
/// Schaltabstand der Ampel in m/s: eine Stufe wechselt erst, wenn der Verlust ihre Grenze um
/// diesen Betrag überschritten hat
pub const LEVEL_HYST: f32 = 0.02;
/// Verweildauer der Ampelstufe in 100-ms-Takten: Die Stufe wechselt erst, wenn die gezeigte so
/// lange nicht mehr gilt. Der Verlust folgt der Querneigung des Augenblicks und ändert sich im
/// Flug von Sekunde zu Sekunde um mehr als den Abstand der Stufen; ein größerer Schaltabstand
/// hilft dagegen kaum. Gilt nur für die Ampelstufe, nicht für Überziehwarnung und Zahlen.
pub const LEVEL_CONFIRM_TICKS: u32 = 30;
/// Ein gezeigter Kernpfeil bleibt, bis die Verlagerung unter diesen Wert fällt
pub const SHIFT_HOLD_M: f32 = 10.0;
/// „Jetzt aufrichten“ bleibt, bis die Nase so weit am Kern vorbei ist
pub const SHIFT_NOW_HOLD_HALF_WIDTH: f32 = 32.0 * DEG;
/// Eine gezeigte Zahl wechselt erst, wenn der Wert so weit (in Anzeigeschritten) von ihr weg ist
pub const NUMBER_HOLD: f32 = 0.75;
/// Tendenz des Kernabstands: erst eine Änderung um so viele Meter gilt als Schritt
pub const TREND_STEP_M: f32 = 10.0;
/// Drehung, über die der eigene Kreisradius für den gezeigten Kernabstand gemittelt wird
pub const SHIFT_RADIUS_TURN: f32 = core::f32::consts::FRAC_PI_2;
/// Ohne weiteren Schritt erlischt die Tendenz nach so vielen Empfehlungen (10 Hz: 6 s)
pub const TREND_HOLD_TICKS: u8 = 60;

// ------------------------------------------------------------------ Rechenhilfen
//
// micromath nähert exp und sqrt nur grob an. Beide gehen hier in Differenzen kleiner Zahlen ein,
// deshalb eigene Fassungen mit bekannter Genauigkeit (relativ besser als 1e-5). Sie laufen auf dem
// Host und auf dem Gerät gleich, die Tests prüfen also den Code, der auch fliegt.

/// exp(−x) für x ≥ 0
pub fn exp_neg(x: f32) -> f32 {
    if x.is_nan() {
        return f32::NAN;
    }
    if x <= 0.0 {
        return 1.0;
    }
    if x > 80.0 {
        return 0.0;
    }
    const LN2: f32 = core::f32::consts::LN_2;
    let k = (x / LN2 + 0.5) as i32; // x = k·ln2 + r, |r| ≤ ln2/2
    let r = -(x - k as f32 * LN2);
    let p = 1.0
        + r * (1.0
            + r * (0.5 + r * (1.0 / 6.0 + r * (1.0 / 24.0 + r * (1.0 / 120.0 + r / 720.0)))));
    // 2^-k über den Exponenten, k ≤ 116
    p * f32::from_bits(((127 - k) as u32) << 23)
}

/// Begrenzen ohne den Abbruchpfad von `f32::clamp`: der prüft `lo <= hi` und zieht mit seiner
/// Meldung die Fließkomma-Ausgabe (rund 13 KB) ins Programm. NaN bleibt NaN.
pub fn clampf(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// Wurzel mit zwei Newton-Schritten auf dem Bit-Startwert
pub fn sqrt(x: f32) -> f32 {
    if x.is_nan() || x <= 0.0 {
        return if x.is_nan() { f32::NAN } else { 0.0 };
    }
    if x.is_infinite() {
        return x;
    }
    let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1fc0_0000);
    y = 0.5 * (y + x / y);
    y = 0.5 * (y + x / y);
    0.5 * (y + x / y)
}

/// Modifizierte Besselfunktion I0, skaliert: `I0(x)·exp(−x)` für x ≥ 0
///
/// Polynomnäherung nach Abramowitz/Stegun 9.8.1 und 9.8.2. Die Tests vergleichen gegen die
/// Mittelung über den Kreis.
/// Tangens mit bekannter Genauigkeit (relativ besser als 1e-5 bis 1,5 rad = 86°).
///
/// `F32Ext::tan` ist je nach micromath-Version verschieden gerechnet: bis 2.1 als Quotient der
/// groben Näherungen für Sinus und Kosinus (Fehler bis 0,6 %), ab 2.2 als eigene Reihe. Die Geräte
/// sind auf 2.0 und 2.1 festgeschrieben, die Tests der Kernbibliothek nehmen die neueste Fassung –
/// sie prüften also einen Tangens, der nicht fliegt. Hier deshalb die Reihen für Sinus und Kosinus
/// ausgeschrieben: Gerät, Host-Test und Simulator rechnen dieselben Bits.
pub fn tan(x: f32) -> f32 {
    if x.is_nan() {
        return f32::NAN;
    }
    if !(-1.5..=1.5).contains(&x) {
        return F32Ext::sin(x) / F32Ext::cos(x); // Querneigungen liegen weit darunter
    }
    let q = x * x;
    let s = x
        * (1.0
            + q * (-1.0 / 6.0
                + q * (1.0 / 120.0
                    + q * (-1.0 / 5040.0
                        + q * (1.0 / 362_880.0
                            + q * (-1.0 / 39_916_800.0 + q / 6_227_020_800.0))))));
    let c = 1.0
        + q * (-0.5
            + q * (1.0 / 24.0
                + q * (-1.0 / 720.0
                    + q * (1.0 / 40_320.0
                        + q * (-1.0 / 3_628_800.0
                            + q * (1.0 / 479_001_600.0 - q / 87_178_291_200.0))))));
    s / c
}

pub fn bessel_i0e(x: f32) -> f32 {
    let x = if x < 0.0 { -x } else { x };
    if x < 3.75 {
        let t = (x / 3.75) * (x / 3.75);
        let p = 1.0
            + t * (3.515_623
                + t * (3.089_942_4
                    + t * (1.206_749_2 + t * (0.265_973_2 + t * (0.036_076_8 + t * 0.004_581_3)))));
        p * exp_neg(x)
    } else {
        let t = 3.75 / x;
        let p = 0.398_942_3
            + t * (0.013_285_92
                + t * (0.002_253_19
                    + t * (-0.001_575_65
                        + t * (0.009_162_81
                            + t * (-0.020_577_06
                                + t * (0.026_355_37 + t * (-0.016_476_33 + t * 0.003_923_77)))))));
        p / sqrt(x)
    }
}

/// Der Schätzer des Sensors überschätzt bei Böen die Spitze des Aufwinds und unterschätzt seine
/// Breite. Soll-Querneigung und Verlust rechnen deshalb mit einer gedämpften Glocke. Die Werte sind
/// eine Schätzung aus vier aufgezeichneten Flügen und künstlichen Aufwinden, nicht am Gerät geprüft.
const W0_CORRECTION: f32 = 0.85;
const R_CORRECTION: f32 = 1.15;

// ------------------------------------------------------------------ CAN-Frame 0x12c

/// Inhalt des Thermik-Frames des Sensors
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ThermalMsg {
    /// Aufwind im Kern in m/s (Luftmasse, ohne Eigensinken)
    pub w0: f32,
    /// Radius der Glocke in m
    pub r: f32,
    /// 0..1
    pub confidence: f32,
    pub valid: bool,
    pub circling: bool,
    /// Der Radius ist gemessen und nicht nur angenommen. Nur dann sind Entfernung, Soll-Querneigung
    /// und Verlust belastbar; die Richtung zum Kern stimmt auch ohne.
    pub r_known: bool,
    /// Der Sensor rechnet mit der Polare, die das Display gesendet hat
    pub polar_from_display: bool,
    /// Läuft mit jedem Rechenschritt des Schätzers weiter (modulo 16)
    pub counter: u8,
    /// Kern relativ zum Flugzeug in m
    pub core_east: f32,
    pub core_north: f32,
}

impl ThermalMsg {
    pub const W0_SCALE: f32 = 0.05;
    pub const R_SCALE: f32 = 2.0;

    /// Liest die 8 Datenbytes. Zu kurze Frames ergeben `None`.
    ///
    /// Ein ungültiger Frame liefert keine Werte, auch wenn in den Bytes welche stehen.
    pub fn decode(data: &[u8]) -> Option<ThermalMsg> {
        let d: &[u8; 8] = data.get(0..8)?.try_into().ok()?;
        let flags = d[3];
        let valid = flags & 0x01 != 0;
        let mut msg = ThermalMsg {
            valid,
            circling: flags & 0x02 != 0,
            r_known: flags & 0x04 != 0,
            polar_from_display: flags & 0x08 != 0,
            counter: flags >> 4,
            ..Default::default()
        };
        if valid {
            msg.w0 = d[0] as f32 * Self::W0_SCALE;
            msg.r = d[1] as f32 * Self::R_SCALE;
            msg.confidence = d[2] as f32 / 255.0;
            msg.core_east = i16::from_le_bytes([d[4], d[5]]) as f32;
            msg.core_north = i16::from_le_bytes([d[6], d[7]]) as f32;
        } else {
            msg.r_known = false;
        }
        Some(msg)
    }
}

/// Empfangszustand des Thermik-Frames
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ThermalRx {
    pub msg: ThermalMsg,
    /// Es ist seit dem Start mindestens ein Frame angekommen
    pub seen: bool,
    /// Takt (100 ms) des letzten Frames
    pub rx_tick: u32,
    /// Takt, in dem der Zähler zuletzt weiterlief
    pub counter_tick: u32,
    /// Die Schätzung ist glaubwürdig genug für eine Empfehlung (mit Hysterese)
    pub trusted: bool,
}

impl ThermalRx {
    pub fn receive(&mut self, msg: ThermalMsg, now_tick: u32) {
        // Nach einer Lücke (Funk oder stehender Zähler) beginnt es wie frisch eingeschaltet:
        // die Anzeige zeigte zwischendurch "keine Daten", also gilt die Einschaltschwelle.
        let held = self.trusted && !self.is_stale(now_tick);
        // Der erste Frame nach einer Funklücke ist frisch, auch wenn der Zähler zufällig gleich
        // ist. Ein stehender Zähler bei lebenden Frames bleibt dagegen erkennbar.
        let funk_luecke = now_tick.wrapping_sub(self.rx_tick) > STALE_RX_TICKS;
        if !self.seen || funk_luecke || msg.counter != self.msg.counter {
            self.counter_tick = now_tick;
        }
        self.seen = true;
        self.rx_tick = now_tick;
        let limit = if held {
            CONFIDENCE_HOLD
        } else {
            CONFIDENCE_MIN
        };
        // NaN besteht den Vergleich nicht
        self.trusted = msg.valid && msg.circling && msg.confidence >= limit;
        self.msg = msg;
    }

    /// Der Sensor sendet nicht mehr oder sein Schätzer steht
    pub fn is_stale(&self, now_tick: u32) -> bool {
        !self.seen
            || now_tick.wrapping_sub(self.rx_tick) > STALE_RX_TICKS
            || now_tick.wrapping_sub(self.counter_tick) > STALE_COUNTER_TICKS
    }
}

// ------------------------------------------------------------------ Kreisflugpolare

/// Polare für den Kreisflug: `sinken(V) = s_min + a·(V − v_ms)²` im Geradeausflug
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CirclePolar {
    /// Geschwindigkeit des geringsten Sinkens in m/s
    pub v_ms: f32,
    /// geringstes Sinken in m/s, positiv
    pub s_min: f32,
    /// Krümmung in (m/s)/(m/s)²
    pub a: f32,
    /// Überziehgeschwindigkeit im Geradeausflug in m/s. Sie darf über `v_ms` liegen: `v_ms` ist
    /// der Scheitel der Näherungsparabel und bei manchen Mustern langsamer als das Flugzeug kann.
    pub v_stall: f32,
}

impl CirclePolar {
    pub fn is_plausible(&self) -> bool {
        (10.0..=60.0).contains(&self.v_ms)
            && (0.2..=3.0).contains(&self.s_min)
            && (1.0e-4..=0.02).contains(&self.a)
            && (10.0..=45.0).contains(&self.v_stall)
    }

    /// Nutzdaten für den Sensor: v_ms·100, s_min·1000, a·10⁶ als u16, niederwertiges Byte zuerst
    pub fn encode(&self) -> Option<[u8; 6]> {
        if !self.is_plausible() {
            return None;
        }
        let v = (self.v_ms * 100.0 + 0.5) as u16;
        let s = (self.s_min * 1000.0 + 0.5) as u16;
        let a = (self.a * 1.0e6 + 0.5) as u16;
        let (v, s, a) = (v.to_le_bytes(), s.to_le_bytes(), a.to_le_bytes());
        Some([v[0], v[1], s[0], s[1], a[0], a[1]])
    }

    /// Geschwindigkeit, mit der bei dieser Querneigung gekreist werden soll
    pub fn speed_opt(&self, bank: f32) -> f32 {
        let v0 = self.v_ms.max(self.v_stall * STALL_MARGIN_OPT);
        v0 * sqrt(load_factor(bank))
    }

    /// Eigensinken im Kreis bei beliebiger Geschwindigkeit, positiv
    pub fn sink(&self, bank: f32, tas: f32) -> f32 {
        let n = load_factor(bank);
        let dv = tas / sqrt(n) - self.v_ms;
        (self.s_min + self.a * dv * dv) * n * sqrt(n)
    }

    /// Überziehgeschwindigkeit bei dieser Querneigung.
    ///
    /// Bewusst nicht über [`load_factor`]: dessen Deckel bei 70° gilt für Eigensinken und
    /// Kreisradius. Für die Warnung wäre er auf der falschen Seite – steiler als 70° stünde die
    /// Grenze zu niedrig und die Warnung bliebe aus.
    pub fn stall_speed(&self, bank: f32) -> f32 {
        let b = bank.abs().min(STALL_BANK_CAP);
        self.v_stall * sqrt(1.0 / F32Ext::cos(b))
    }

    /// Langsamste Fahrt, mit der Best Climb bei dieser Querneigung rechnet
    pub fn speed_min(&self, bank: f32) -> f32 {
        self.stall_speed(bank) * STALL_MARGIN_OPT
    }
}

/// Lastvielfaches im stationären Kreis, begrenzt auf 70° Querneigung
pub fn load_factor(bank: f32) -> f32 {
    let b = bank.abs().min(70.0 * DEG);
    1.0 / F32Ext::cos(b)
}

/// Kreisradius in m
pub fn circle_radius(bank: f32, tas: f32) -> f32 {
    let b = bank.abs().clamp(1.0 * DEG, 70.0 * DEG);
    tas * tas / (G * tan(b))
}

/// Mittlerer Aufwind auf einem Kreis mit Radius `r`, dessen Mitte `d` neben dem Kern liegt
pub fn mean_lift(w0: f32, r_thermal: f32, r: f32, d: f32) -> f32 {
    if r_thermal.is_nan() || r_thermal < 1.0 {
        return 0.0;
    }
    let rr = r_thermal * r_thermal;
    // w0·exp(−(r²+d²)/R²)·I0(2rd/R²) = w0·exp(−(r−d)²/R²)·I0e(2rd/R²)
    w0 * exp_neg((r - d) * (r - d) / rr) * bessel_i0e(2.0 * r * d / rr)
}

/// Steigen bei zentriertem Kreis mit der Soll-Geschwindigkeit
pub fn climb_centered(polar: &CirclePolar, w0: f32, r_thermal: f32, bank: f32) -> f32 {
    let v = polar.speed_opt(bank);
    mean_lift(w0, r_thermal, circle_radius(bank, v), 0.0) - polar.sink(bank, v)
}

/// Beste Querneigung und der Bereich, in dem sie kaum eine Rolle spielt
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Optimum {
    pub bank: f32,
    pub climb: f32,
    /// flaches Optimum: zwischen diesen Querneigungen fehlen höchstens [BAND_LOSS]
    pub band_lo: f32,
    pub band_hi: f32,
}

/// Sucht die Querneigung mit dem größten Steigen im zentrierten Kreis
pub fn optimum(polar: &CirclePolar, w0: f32, r_thermal: f32) -> Optimum {
    const STEPS: usize = 45;
    let step = (BANK_MAX - BANK_MIN) / STEPS as f32;
    let mut c = [0.0_f32; STEPS + 1];
    let mut best = 0;
    for (i, ci) in c.iter_mut().enumerate() {
        *ci = climb_centered(polar, w0, r_thermal, BANK_MIN + i as f32 * step);
    }
    for i in 1..=STEPS {
        if c[i] > c[best] {
            best = i;
        }
    }
    // Scheitel der Parabel durch die drei Punkte um das Maximum
    let (mut bank, mut climb) = (BANK_MIN + best as f32 * step, c[best]);
    if best > 0 && best < STEPS {
        let (l, m, r) = (c[best - 1], c[best], c[best + 1]);
        let den = l - 2.0 * m + r;
        if den < -1.0e-9 {
            let x = (0.5 * (l - r) / den).clamp(-0.5, 0.5);
            bank += x * step;
            climb = m - 0.25 * (l - r) * x;
        }
    }
    let limit = climb - BAND_LOSS;
    let edge = |from: usize, dir: i32| -> f32 {
        let mut i = from as i32;
        loop {
            let j = i + dir;
            if j < 0 || j > STEPS as i32 {
                return BANK_MIN + i as f32 * step;
            }
            if c[j as usize] < limit {
                let (ci, cj) = (c[i as usize], c[j as usize]);
                let f = if ci > cj {
                    ((ci - limit) / (ci - cj)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return BANK_MIN + (i as f32 + dir as f32 * f) * step;
            }
            i = j;
        }
    };
    Optimum {
        bank,
        climb,
        band_lo: edge(best, -1).min(bank),
        band_hi: edge(best, 1).max(bank),
    }
}

// ------------------------------------------------------------------ Empfehlung

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Status {
    /// Der Sensor sendet keine Thermikdaten
    #[default]
    NoData,
    /// Kein Kreisflug
    NotCircling,
    /// Kreisflug, aber das Display hat keine brauchbare Polare
    NoPolar,
    /// Kreisflug, aber noch keine belastbare Schätzung
    Searching,
    /// Empfehlung liegt vor
    Ok,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Level {
    #[default]
    Unknown,
    Green,
    Yellow,
    Red,
}

/// Tendenz des Kernabstands
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Trend {
    #[default]
    Steady,
    /// Der Kern kommt näher: die Verlagerung wird kleiner
    Closer,
    Farther,
}

/// Flugzustand, wie ihn das Display vom Sensor kennt
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct FlightState {
    /// Querneigung, rechts positiv
    pub roll: f32,
    /// Steuerkurs, von Nord im Uhrzeigersinn
    pub heading: f32,
    pub tas: f32,
}

/// Alles, was die Anzeige braucht
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Advice {
    pub status: Status,
    /// Entfernung, Soll-Querneigung und Verlust sind belastbar
    pub r_known: bool,
    pub turn_right: bool,
    /// Verlagerung von der Kreismitte zum Kern, flugzeugfest: rechts und voraus in m
    pub shift_right: f32,
    pub shift_ahead: f32,
    pub shift_m: f32,
    /// Richtung der Verlagerung relativ zur Flugzeugnase, rechts positiv, −π..π
    pub shift_bearing: f32,
    /// Die Nase zeigt gerade zum Kern: jetzt kurz aufrichten
    pub shift_now: bool,
    pub bank: f32,
    pub bank_opt: f32,
    pub band_lo: f32,
    pub band_hi: f32,
    pub radius: f32,
    /// Eigener Kreisradius, über etwa einen Viertelkreis gemittelt; nur er geht in den
    /// gezeigten Kernabstand ein. [`advise`] setzt ihn auf `radius`, [`settle`] mittelt.
    pub radius_shift: f32,
    /// Zeit dieser Empfehlung in 100-ms-Takten; [`settle`] rechnet daraus die Drehung seit der
    /// vorigen
    pub tick: u32,
    pub r_thermal: f32,
    pub w0: f32,
    pub confidence: f32,
    /// Steigen im zentrierten Kreis mit bester Querneigung
    pub climb_opt: f32,
    pub loss: f32,
    pub loss_bank: f32,
    pub loss_shift: f32,
    pub level: Level,
    /// Die Rechnung verlangt eine andere Stufe als die gezeigte, seit `level_since`; nur
    /// [`settle`] setzt beides
    pub level_pending: bool,
    pub level_since: u32,
    pub stall_warning: bool,
    /// Die Verlagerung ist groß genug für einen Kernpfeil
    pub has_shift: bool,
    /// Gezeigte Zahlen: Soll-Querneigung in Grad, Verlust in Zehntel m/s
    pub bank_opt_deg: i16,
    pub loss_dm: i16,
    /// Tendenz des Kernabstands; nur [`settle`] setzt sie
    pub trend: Trend,
    /// Abstand beim letzten Schritt der Tendenz und Empfehlungen seither
    pub trend_ref_m: f32,
    pub trend_age: u8,
}

fn level_of(loss: f32, green: f32, yellow: f32) -> Level {
    if loss < green {
        Level::Green
    } else if loss < yellow {
        Level::Yellow
    } else {
        Level::Red
    }
}

fn hold_number(shown: i16, x: f32) -> i16 {
    if (x - shown as f32).abs() < NUMBER_HOLD {
        shown
    } else {
        (x + 0.5) as i16
    }
}

/// Mittelt den eigenen Kreisradius über etwa einen Viertelkreis und rechnet damit Kernabstand
/// und Pfeilrichtung neu. Der Radius v²/(g·tan φ) folgt jeder Böe in der Querneigung; im Flug
/// sprang der gezeigte Abstand deshalb von Sekunde zu Sekunde, obwohl die Kernlage ruhig war.
/// Gewichtet wird mit der Drehung seit der vorigen Empfehlung, nicht mit der Zahl der Aufrufe:
/// nach [`SHIFT_RADIUS_TURN`] Drehung sind 63 % einer Änderung übernommen. Die Drehung folgt
/// aus Zeit, Querneigung und Radius (ω = √(g·tan φ / r)), nicht aus dem gemessenen Kurs: ein
/// stehender oder unsinniger Kurs hält das Mittel so nicht an.
///
/// Nur der gezeigte Abstand ist gemittelt. Überziehwarnung, Soll-Querneigung, Verlust und Ampel
/// rechnet [`advise`] weiter mit Querneigung und Fahrt des Augenblicks.
fn smooth_shift(prev: &Advice, adv: &mut Advice) {
    let seconds = adv.tick.wrapping_sub(prev.tick) as f32 * 0.1;
    let turned = sqrt(G * tan(adv.bank.abs()) / adv.radius) * seconds;
    let mut weight = 1.0 - exp_neg(turned / SHIFT_RADIUS_TURN);
    // Drehung ohne Zahl: Mittel anhalten; voriges Mittel unbrauchbar: neu beginnen
    if !weight.is_finite() {
        weight = 0.0;
    }
    if !(prev.radius_shift.is_finite() && prev.radius_shift > 0.0) {
        weight = 1.0;
    }
    let weight = clampf(weight, 0.0, 1.0);
    let mean = prev.radius_shift + weight * (adv.radius - prev.radius_shift);
    // Das Mittel liegt immer zwischen vorigem Mittel und neuem Wert; alles andere ist ein
    // Rechenfehler und fällt auf den Augenblickswert zurück
    let diff = adv.radius - mean;
    if !mean.is_finite() || !diff.is_finite() || diff == 0.0 {
        return;
    }
    adv.radius_shift = mean;
    // advise hat mit dem Augenblicksradius gerechnet: Kreismitte um den Unterschied versetzen
    adv.shift_right += if adv.turn_right { diff } else { -diff };
    adv.shift_m = sqrt(adv.shift_right * adv.shift_right + adv.shift_ahead * adv.shift_ahead);
    adv.shift_bearing = F32Ext::atan2(adv.shift_right, adv.shift_ahead);
    adv.trend_ref_m = adv.shift_m;
    adv.has_shift = adv.shift_m >= SHIFT_MIN_M;
}

/// Beruhigt, was die Anzeige schaltet: Ampelstufe, Kernpfeil, „jetzt aufrichten“ und die beiden
/// Zahlen wechseln gegenüber der vorigen Empfehlung `prev` erst mit Schaltabstand, die
/// Ampelstufe zusätzlich erst nach [`LEVEL_CONFIRM_TICKS`]. Die
/// Messwerte selbst (Querneigung, Verlust, Verlagerung) bleiben unverzögert.
pub fn settle(prev: &Advice, adv: &mut Advice) {
    if prev.status != Status::Ok || adv.status != Status::Ok || prev.turn_right != adv.turn_right {
        return;
    }
    // der eigene Kreisradius hängt nicht daran, ob der Sensor den Radius des Aufwinds kennt
    smooth_shift(prev, adv);
    if prev.r_known != adv.r_known {
        return;
    }
    // Tendenz des Kernabstands: ein Schritt zählt erst ab TREND_STEP_M gegenüber dem Abstand
    // beim letzten Schritt. Zittern unterhalb davon ändert nichts, eine Umkehr braucht den
    // ganzen Schritt in Gegenrichtung. Ohne belastbaren Abstand gibt es keine Tendenz.
    if adv.r_known {
        let step = adv.shift_m - prev.trend_ref_m;
        if step.abs() >= TREND_STEP_M {
            adv.trend = if step < 0.0 {
                Trend::Closer
            } else {
                Trend::Farther
            };
        } else {
            adv.trend_ref_m = prev.trend_ref_m;
            adv.trend_age = prev.trend_age.saturating_add(1);
            if adv.trend_age < TREND_HOLD_TICKS {
                adv.trend = prev.trend;
            }
        }
    }
    if adv.level != Level::Unknown {
        let (green, yellow) = match prev.level {
            Level::Green => (LOSS_GREEN + LEVEL_HYST, LOSS_YELLOW),
            Level::Yellow => (LOSS_GREEN - LEVEL_HYST, LOSS_YELLOW + LEVEL_HYST),
            Level::Red => (LOSS_GREEN, LOSS_YELLOW - LEVEL_HYST),
            Level::Unknown => (LOSS_GREEN, LOSS_YELLOW),
        };
        adv.level = level_of(adv.loss, green, yellow);
        // Verweildauer: gezählt wird ab dem Verlassen der gezeigten Stufe, gleich wohin; so
        // ist die Verzögerung eines bleibenden Wechsels auf LEVEL_CONFIRM_TICKS begrenzt
        if adv.level != prev.level && prev.level != Level::Unknown {
            let since = if prev.level_pending {
                prev.level_since
            } else {
                adv.tick
            };
            if adv.tick.wrapping_sub(since) < LEVEL_CONFIRM_TICKS {
                adv.level = prev.level;
                adv.level_pending = true;
                adv.level_since = since;
            }
        }
    }
    if prev.has_shift {
        adv.has_shift = adv.shift_m >= SHIFT_HOLD_M;
    }
    let half_width = if prev.shift_now {
        SHIFT_NOW_HOLD_HALF_WIDTH
    } else {
        SHIFT_NOW_HALF_WIDTH
    };
    adv.shift_now = adv.has_shift && adv.shift_bearing.abs() < half_width;
    adv.bank_opt_deg = hold_number(prev.bank_opt_deg, adv.bank_opt / DEG);
    adv.loss_dm = hold_number(prev.loss_dm, adv.loss * 10.0).min(LOSS_DM_MAX);
}

/// Rechnet die Empfehlung. Jede nicht endliche Eingabe führt zu einem Zustand ohne Zahlen.
pub fn advise(
    rx: &ThermalRx,
    now_tick: u32,
    polar: Option<&CirclePolar>,
    fs: &FlightState,
) -> Advice {
    let mut adv = Advice::default();
    if rx.is_stale(now_tick) {
        return adv;
    }
    let msg = &rx.msg;
    adv.status = Status::NotCircling;
    if !msg.circling {
        return adv;
    }
    adv.status = Status::Searching;
    adv.confidence = if msg.confidence.is_finite() {
        msg.confidence
    } else {
        0.0
    };
    // Fahrt über 150 m/s oder mehr als 85° Querneigung sind kein Kreisflug, den die Rechnung
    // abbildet: keine Empfehlung (die Fahrtwarnung unten bleibt davon unberührt)
    let finite = fs.roll.abs() <= STALL_BANK_CAP
        && fs.heading.is_finite()
        && fs.tas <= TAS_MAX
        && msg.w0.is_finite()
        && msg.r.is_finite()
        && msg.core_east.is_finite()
        && msg.core_north.is_finite();
    let polar = match polar {
        Some(p) if p.is_plausible() => p,
        _ => {
            adv.status = Status::NoPolar;
            return adv;
        }
    };
    // Die Warnung braucht keine Thermikschätzung: Polare, Fahrt und Querneigung genügen. Sie
    // steht deshalb vor allen Ausstiegen, die nur die Empfehlung betreffen („SUCHE KERN“).
    let flying = fs.roll.is_finite()
        && fs.tas.is_finite()
        && fs.roll.abs() >= BANK_CIRCLING_MIN
        && fs.tas >= 0.5 * polar.v_stall;
    adv.stall_warning = flying && fs.tas < polar.stall_speed(fs.roll) * STALL_MARGIN_WARN;
    if !finite
        || !msg.valid
        || !rx.trusted
        || msg.r < 10.0
        || msg.w0 <= 0.0
        || fs.roll.abs() < BANK_CIRCLING_MIN
        || fs.tas < 0.5 * polar.v_stall
    {
        return adv;
    }

    let turn_right = fs.roll > 0.0;
    let radius = circle_radius(fs.roll, fs.tas);
    // Kreismitte liegt querab auf der Kurveninnenseite. Flugzeugfest: x rechts, y voraus.
    let (sin_h, cos_h) = (F32Ext::sin(fs.heading), F32Ext::cos(fs.heading));
    let core_right = msg.core_east * cos_h - msg.core_north * sin_h;
    let core_ahead = msg.core_east * sin_h + msg.core_north * cos_h;
    let shift_right = core_right - if turn_right { radius } else { -radius };
    let shift_ahead = core_ahead;
    let shift_m = sqrt(shift_right * shift_right + shift_ahead * shift_ahead);
    let shift_bearing = F32Ext::atan2(shift_right, shift_ahead);

    let (w0, r_thermal) = (msg.w0 * W0_CORRECTION, msg.r * R_CORRECTION);
    let opt = optimum(polar, w0, r_thermal);
    // Bewertet wird nie mit weniger als der Mindestfahrt zu dieser Querneigung: Wer langsamer
    // fliegt, kreist enger und sinkt nach der Näherungsparabel womöglich weniger – das darf
    // nicht als Gewinn erscheinen, sonst lobt die Ampel den Weg zum Überziehen.
    let v_eval = fs.tas.max(polar.speed_min(fs.roll));
    let r_eval = circle_radius(fs.roll, v_eval);
    let sink = polar.sink(fs.roll, v_eval);
    let climb_centered_now = mean_lift(w0, r_thermal, r_eval, 0.0) - sink;
    let climb_now = mean_lift(w0, r_thermal, r_eval, shift_m) - sink;
    let loss = (opt.climb - climb_now).max(0.0);
    let loss_shift = (climb_centered_now - climb_now).max(0.0);
    let loss_bank = (opt.climb - climb_centered_now).max(0.0);
    if !(loss.is_finite() && shift_m.is_finite() && opt.bank.is_finite()) {
        return adv;
    }

    adv.status = Status::Ok;
    adv.r_known = msg.r_known;
    adv.turn_right = turn_right;
    adv.shift_right = shift_right;
    adv.shift_ahead = shift_ahead;
    adv.shift_m = shift_m;
    adv.shift_bearing = shift_bearing;
    adv.trend_ref_m = shift_m;
    adv.has_shift = shift_m >= SHIFT_MIN_M;
    adv.shift_now = adv.has_shift && shift_bearing.abs() < SHIFT_NOW_HALF_WIDTH;
    adv.bank = fs.roll;
    adv.bank_opt = opt.bank;
    adv.band_lo = opt.band_lo;
    adv.band_hi = opt.band_hi;
    adv.radius = radius;
    adv.radius_shift = radius;
    adv.tick = now_tick;
    adv.r_thermal = msg.r;
    adv.w0 = msg.w0;
    adv.climb_opt = opt.climb;
    adv.loss = loss;
    adv.loss_bank = loss_bank;
    adv.loss_shift = loss_shift;
    // Ohne gemessenen Radius ist der Verlust nur eine Annahme: keine Ampelfarbe
    adv.level = if msg.r_known {
        level_of(loss, LOSS_GREEN, LOSS_YELLOW)
    } else {
        Level::Unknown
    };
    adv.bank_opt_deg = (opt.bank / DEG + 0.5) as i16;
    adv.loss_dm = ((loss * 10.0 + 0.5) as i16).min(LOSS_DM_MAX);
    adv
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{vec, vec::Vec};

    const POLAR: CirclePolar = CirclePolar {
        v_ms: 22.5,
        s_min: 0.62,
        a: 0.0021,
        v_stall: 19.0,
    };

    fn rx(msg: ThermalMsg) -> ThermalRx {
        let mut rx = ThermalRx::default();
        rx.receive(msg, 100);
        rx
    }

    fn msg(w0: f32, r: f32, east: f32, north: f32) -> ThermalMsg {
        ThermalMsg {
            w0,
            r,
            confidence: 0.8,
            valid: true,
            circling: true,
            r_known: true,
            polar_from_display: true,
            counter: 1,
            core_east: east,
            core_north: north,
        }
    }

    fn hex(line: &str) -> Vec<u8> {
        let l = line.trim();
        (0..l.len() / 2)
            .map(|i| u8::from_str_radix(&l[2 * i..2 * i + 2], 16).unwrap())
            .collect()
    }

    // ---------------------------------------------------------- zweiter Rechenweg, f64, std

    fn sink64(p: &CirclePolar, bank: f64, tas: f64) -> f64 {
        let n = 1.0 / bank.cos();
        let dv = tas / n.sqrt() - p.v_ms as f64;
        (p.s_min as f64 + p.a as f64 * dv * dv) * n.powf(1.5)
    }

    /// Aufwind über den Kreis gemittelt, 720 Punkte, ohne Besselfunktion
    fn mean_lift64(w0: f64, rt: f64, r: f64, d: f64) -> f64 {
        let n = 720;
        (0..n)
            .map(|i| {
                let t = i as f64 * std::f64::consts::TAU / n as f64;
                let (x, y) = (d + r * t.cos(), r * t.sin());
                w0 * (-(x * x + y * y) / (rt * rt)).exp()
            })
            .sum::<f64>()
            / n as f64
    }

    fn climb64(p: &CirclePolar, w0: f64, rt: f64, bank: f64) -> f64 {
        let v = (p.v_ms as f64).max(p.v_stall as f64 * STALL_MARGIN_OPT as f64)
            * (1.0 / bank.cos()).sqrt();
        let r = v * v / (G as f64 * bank.tan());
        w0 * (-(r * r) / (rt * rt)).exp() - sink64(p, bank, v)
    }

    #[test]
    fn rechenhilfen_genau() {
        let mut x = 0.0_f32;
        while x < 60.0 {
            let (a, b) = (exp_neg(x) as f64, (-(x as f64)).exp());
            assert!((a - b).abs() <= 3.0e-6 * b, "exp_neg({x}) = {a}, soll {b}");
            x += 0.037;
        }
        assert_eq!(exp_neg(0.0), 1.0);
        assert_eq!(exp_neg(200.0), 0.0);
        assert!(exp_neg(f32::NAN).is_nan());
        for x in [1.0e-6_f32, 0.3, 1.0, 2.0, 3.0, 97.0, 12345.6, 3.0e9] {
            let (a, b) = (sqrt(x) as f64, (x as f64).sqrt());
            assert!((a - b).abs() <= 2.0e-6 * b, "sqrt({x}) = {a}, soll {b}");
        }
        assert_eq!(sqrt(-1.0), 0.0);
    }

    #[test]
    fn mittlerer_aufwind_gegen_kreisintegral() {
        let mut worst = 0.0_f64;
        for rt in [40.0_f32, 70.0, 120.0, 200.0, 250.0] {
            for r in [40.0_f32, 80.0, 130.0, 200.0] {
                for d in [0.0_f32, 5.0, 30.0, 80.0, 150.0, 400.0] {
                    let a = mean_lift(3.0, rt, r, d) as f64;
                    let b = mean_lift64(3.0, rt as f64, r as f64, d as f64);
                    worst = worst.max((a - b).abs());
                }
            }
        }
        assert!(worst < 2.0e-4, "größte Abweichung {worst} m/s");
        assert_eq!(mean_lift(3.0, 0.0, 100.0, 0.0), 0.0);
        assert_eq!(mean_lift(3.0, f32::NAN, 100.0, 0.0), 0.0);
    }

    // ---------------------------------------------------------- CAN

    /// Dieselbe Datei prüft im Sensor den Kodierer. Erwartet werden hier die Eingaben des
    /// Sensor-Tests, nicht das Ergebnis eines eigenen Kodierers.
    #[test]
    fn can_rundlauf_sensor_vektoren() {
        let file = include_str!("../../tests/best_climb/testvektoren_0x12c.txt");
        let v: Vec<ThermalMsg> = file
            .lines()
            .map(|l| ThermalMsg::decode(&hex(l)).unwrap())
            .collect();
        assert_eq!(v.len(), 8);
        // w0, R, Konfidenz, Ost, Nord, gültig, Kreisflug, R bekannt, Polare, Zähler
        #[rustfmt::skip]
        #[allow(clippy::type_complexity)]
        let soll: [(f32, f32, f32, f32, f32, bool, bool, bool, bool, u8); 8] = [
            (2.5, 120.0, 0.8, 35.0, -60.0, true, true, true, true, 5),
            (0.0, 0.0, 0.0, 0.0, 0.0, false, false, false, false, 0),
            (1.234, 87.0, 0.5, -1.4, 1.6, true, true, false, true, 15),
            (12.75, 510.0, 1.0, 32767.0, -32767.0, true, true, true, false, 0), // Sättigung
            (0.0, 0.0, 0.0, 0.0, 0.0, false, true, false, true, 9), // ungültig: keine Werte
            (0.0, 0.0, 0.0, 0.0, 0.0, true, true, false, false, 1), // NaN/Inf im Sensor
            (0.024, 1.0, 0.001, -0.5, 0.5, true, false, false, true, 3),
            (4.975, 199.0, 0.998, -299.5, 299.49, true, true, true, true, 7),
        ];
        for (i, (m, s)) in v.iter().zip(soll.iter()).enumerate() {
            assert!((m.w0 - s.0).abs() <= 0.0251, "Vektor {i} w0 {}", m.w0);
            assert!((m.r - s.1).abs() <= 1.001, "Vektor {i} R {}", m.r);
            assert!(
                (m.confidence - s.2).abs() <= 0.5 / 255.0 + 1e-6,
                "Vektor {i} Konfidenz"
            );
            assert!(
                (m.core_east - s.3).abs() <= 0.501,
                "Vektor {i} Ost {}",
                m.core_east
            );
            assert!(
                (m.core_north - s.4).abs() <= 0.501,
                "Vektor {i} Nord {}",
                m.core_north
            );
            assert_eq!(
                (
                    m.valid,
                    m.circling,
                    m.r_known,
                    m.polar_from_display,
                    m.counter
                ),
                (s.5, s.6, s.7, s.8, s.9),
                "Vektor {i} Merker"
            );
        }
        // erster Vektor von Hand: 2,5/0,05 = 50 = 0x32, 120/2 = 60 = 0x3c, 0,8·255 = 204 = 0xcc,
        // Merker 0x5f, Ost 35 = 0x0023, Nord −60 = 0xffc4
        assert_eq!(
            hex(file.lines().next().unwrap()),
            vec![0x32, 0x3c, 0xcc, 0x5f, 0x23, 0x00, 0xc4, 0xff]
        );
        assert_eq!(v[0].core_north, -60.0);
        assert_eq!(v[0].core_east, 35.0);
    }

    #[test]
    fn can_ungueltig_und_kurz() {
        // Werte in den Bytes, aber "gültig" nicht gesetzt: nichts davon darf ankommen
        let m = ThermalMsg::decode(&[0x32, 0x3c, 0xcc, 0x5e, 0x23, 0x00, 0xc4, 0xff]).unwrap();
        assert!(!m.valid && !m.r_known);
        assert_eq!(
            (m.w0, m.r, m.confidence, m.core_east, m.core_north),
            (0.0, 0.0, 0.0, 0.0, 0.0)
        );
        assert_eq!(m.counter, 5);
        for len in 0..8 {
            assert!(
                ThermalMsg::decode(&[0xff; 8][..len]).is_none(),
                "Länge {len}"
            );
        }
    }

    #[test]
    fn polare_fuer_den_sensor() {
        let file = include_str!("../../tests/best_climb/testvektor_polare.txt");
        let mut it = file.split_whitespace();
        let bytes = hex(it.next().unwrap());
        let val: Vec<f32> = it.map(|s| s.parse().unwrap()).collect();
        let p = CirclePolar {
            v_ms: val[0],
            s_min: val[1],
            a: val[2],
            v_stall: 19.0,
        };
        assert_eq!(p.encode().unwrap().to_vec(), bytes);
        // von Hand: 2252 = 0x08cc, 650 = 0x028a, 1100 = 0x044c
        assert_eq!(bytes, vec![0xcc, 0x08, 0x8a, 0x02, 0x4c, 0x04]);
        // unplausible Polaren werden nicht gesendet
        for bad in [
            CirclePolar { v_ms: 5.0, ..p },
            CirclePolar { s_min: 0.0, ..p },
            CirclePolar { a: 0.0, ..p },
            CirclePolar { a: f32::NAN, ..p },
            CirclePolar { v_stall: 0.0, ..p },
        ] {
            assert!(bad.encode().is_none(), "{bad:?}");
        }
    }

    // ---------------------------------------------------------- Stale

    #[test]
    fn sensor_stumm() {
        let fs = FlightState {
            roll: 0.7,
            heading: 0.0,
            tas: 27.0,
        };
        let mut r = ThermalRx::default();
        assert_eq!(
            advise(&r, 0, Some(&POLAR), &fs).status,
            Status::NoData,
            "nie ein Frame"
        );
        let mut m = msg(3.0, 120.0, 60.0, 0.0);
        r.receive(m, 1000);
        assert_eq!(advise(&r, 1000, Some(&POLAR), &fs).status, Status::Ok);
        assert_eq!(
            advise(&r, 1000 + STALE_RX_TICKS, Some(&POLAR), &fs).status,
            Status::Ok
        );
        let a = advise(&r, 1001 + STALE_RX_TICKS, Some(&POLAR), &fs);
        assert_eq!(a, Advice::default(), "stumm: Zustand ohne jede Zahl");
        // Frames kommen weiter, aber der Zähler steht: Schätzer hängt
        for t in 1001..=1000 + STALE_COUNTER_TICKS {
            r.receive(m, t);
            assert_eq!(
                advise(&r, t, Some(&POLAR), &fs).status,
                Status::Ok,
                "Takt {t}"
            );
        }
        r.receive(m, 1001 + STALE_COUNTER_TICKS);
        assert_eq!(
            advise(&r, 1001 + STALE_COUNTER_TICKS, Some(&POLAR), &fs).status,
            Status::NoData
        );
        // Wiederanlauf: Zähler läuft wieder
        m.counter = 2;
        r.receive(m, 1040);
        assert_eq!(advise(&r, 1040, Some(&POLAR), &fs).status, Status::Ok);
        // Überlauf des Taktzählers
        let mut r = ThermalRx::default();
        r.receive(m, u32::MAX - 3);
        assert!(!r.is_stale(5));
        assert!(r.is_stale(30));
    }

    // ---------------------------------------------------------- Optimum

    #[test]
    fn optimum_gegen_feine_suche() {
        for w0 in [1.0_f32, 2.0, 3.5, 5.0] {
            for rt in [60.0_f32, 90.0, 130.0, 200.0] {
                let o = optimum(&POLAR, w0, rt);
                let (mut best, mut best_bank) = (f64::MIN, 0.0);
                let mut b = 15.0_f64;
                while b <= 60.0 {
                    let c = climb64(&POLAR, w0 as f64, rt as f64, b.to_radians());
                    if c > best {
                        (best, best_bank) = (c, b);
                    }
                    b += 0.01;
                }
                assert!(
                    (o.climb as f64 - best).abs() < 0.004,
                    "w0 {w0} R {rt}: {} / {best}",
                    o.climb
                );
                // flaches Optimum: der Winkel darf abweichen, solange das Steigen dasselbe ist
                let c_at = climb64(&POLAR, w0 as f64, rt as f64, o.bank as f64);
                assert!(
                    best - c_at < 0.004,
                    "w0 {w0} R {rt}: {}° statt {best_bank}°",
                    o.bank.to_degrees()
                );
                assert!(o.band_lo <= o.bank && o.bank <= o.band_hi);
                assert!(o.band_lo >= BANK_MIN - 1e-4 && o.band_hi <= BANK_MAX + 1e-4);
                for edge in [o.band_lo, o.band_hi] {
                    let inside = edge > BANK_MIN + 0.01 && edge < BANK_MAX - 0.01;
                    let c = climb64(&POLAR, w0 as f64, rt as f64, edge as f64);
                    if inside {
                        assert!(
                            (best - c - BAND_LOSS as f64).abs() < 0.012,
                            "Bandrand {}",
                            best - c
                        );
                    } else {
                        assert!(best - c <= BAND_LOSS as f64 + 0.012);
                    }
                }
            }
        }
        // enger Bart verlangt steiler als weiter
        assert!(optimum(&POLAR, 3.0, 70.0).bank > optimum(&POLAR, 3.0, 180.0).bank + 0.1);
    }

    #[test]
    fn ueberziehgrenze() {
        // Polare, deren geringstes Sinken knapp über dem Überziehen liegt
        let p = CirclePolar {
            v_stall: 22.0,
            ..POLAR
        };
        for deg in [15.0_f32, 30.0, 45.0, 60.0] {
            let b = deg.to_radians();
            assert!(
                p.speed_opt(b) >= p.stall_speed(b) * STALL_MARGIN_OPT * 0.9999,
                "{deg}°"
            );
        }
        let m = msg(3.0, 120.0, 60.0, 0.0);
        let bank = 45.0_f32.to_radians();
        let slow = FlightState {
            roll: bank,
            heading: 0.0,
            tas: p.stall_speed(bank) * 1.02,
        };
        let ok = FlightState {
            tas: p.stall_speed(bank) * 1.10,
            ..slow
        };
        assert!(advise(&rx(m), 100, Some(&p), &slow).stall_warning);
        assert!(!advise(&rx(m), 100, Some(&p), &ok).stall_warning);
    }

    // ---------------------------------------------------------- Geometrie

    #[test]
    fn kernverlagerung_von_hand() {
        let bank = 40.0_f32.to_radians();
        let tas = 26.0;
        let r = circle_radius(bank, tas);
        assert!(
            (r - 26.0 * 26.0 / (9.80665 * 0.839_099_6)).abs() < 0.2,
            "Radius {r}"
        );
        let fs = FlightState {
            roll: bank,
            heading: 0.0,
            tas,
        };
        // Kurs Nord, Rechtskreis: Mitte liegt r östlich. Kern genau dort: nichts zu verlagern
        let a = advise(&rx(msg(3.0, 120.0, r, 0.0)), 100, Some(&POLAR), &fs);
        assert_eq!(a.status, Status::Ok);
        assert!(
            a.shift_m < 0.3 && !a.shift_now && a.loss_shift < 0.002,
            "{a:?}"
        );
        // Kern 50 m weiter nördlich: Verlagerung voraus, Nase zeigt hin
        let a = advise(&rx(msg(3.0, 120.0, r, 50.0)), 100, Some(&POLAR), &fs);
        assert!(
            (a.shift_m - 50.0).abs() < 0.3 && a.shift_bearing.abs() < 0.01 && a.shift_now,
            "{a:?}"
        );
        // Kern 50 m weiter östlich: Verlagerung nach rechts, 90°
        let a = advise(&rx(msg(3.0, 120.0, r + 50.0, 0.0)), 100, Some(&POLAR), &fs);
        assert!((a.shift_right - 50.0).abs() < 0.3 && !a.shift_now, "{a:?}");
        assert!((a.shift_bearing.to_degrees() - 90.0).abs() < 0.5);
        // Kurs Ost, Rechtskreis: Mitte liegt südlich
        let fs_e = FlightState {
            heading: core::f32::consts::FRAC_PI_2,
            ..fs
        };
        let a = advise(&rx(msg(3.0, 120.0, 0.0, -r)), 100, Some(&POLAR), &fs_e);
        assert!(a.shift_m < 0.5, "{a:?}");
        // Kurs Nord, Linkskreis: Mitte liegt westlich
        let fs_l = FlightState { roll: -bank, ..fs };
        let a = advise(&rx(msg(3.0, 120.0, -r, 0.0)), 100, Some(&POLAR), &fs_l);
        assert!(a.shift_m < 0.3 && !a.turn_right, "{a:?}");
    }

    /// S3: Links- und Rechtskreis sind Spiegelbilder
    #[test]
    fn spiegelsymmetrie() {
        for (h, e, n, roll) in [
            (0.3_f32, 80.0_f32, -40.0_f32, 0.6_f32),
            (2.5, -120.0, 15.0, 0.9),
            (5.0, 10.0, 90.0, 0.35),
        ] {
            let r = advise(
                &rx(msg(2.5, 110.0, e, n)),
                100,
                Some(&POLAR),
                &FlightState {
                    roll,
                    heading: h,
                    tas: 27.0,
                },
            );
            let l = advise(
                &rx(msg(2.5, 110.0, -e, n)),
                100,
                Some(&POLAR),
                &FlightState {
                    roll: -roll,
                    heading: -h,
                    tas: 27.0,
                },
            );
            assert_eq!((r.status, l.status), (Status::Ok, Status::Ok));
            assert!(r.turn_right && !l.turn_right);
            assert!(
                (r.shift_right + l.shift_right).abs() < 0.05,
                "{} {}",
                r.shift_right,
                l.shift_right
            );
            assert!((r.shift_ahead - l.shift_ahead).abs() < 0.05);
            assert!((r.shift_bearing + l.shift_bearing).abs() < 1e-3);
            assert!((r.loss - l.loss).abs() < 1e-4 && (r.shift_m - l.shift_m).abs() < 0.05);
            assert_eq!(
                (r.bank_opt, r.level, r.shift_now),
                (l.bank_opt, l.level, l.shift_now)
            );
            assert_eq!(r.bank, -l.bank);
        }
    }

    /// Der Merker „Radius bekannt“ hängt nicht am Drehsinn: derselbe Frame, gespiegelt geflogen,
    /// gibt auf beiden Seiten dieselbe Auskunft (Anlass: Simulator, Rechtskreis mit „?“).
    #[test]
    fn spiegelsymmetrie_radius_merker() {
        for flags in [0x1b_u8, 0x1f] {
            let known = flags & 0x04 != 0;
            let frame = |east: i16| {
                let e = east.to_le_bytes();
                ThermalMsg::decode(&[52, 53, 186, flags, e[0], e[1], 52, 0]).unwrap()
            };
            let fs = |roll: f32, heading: f32| FlightState {
                roll,
                heading,
                tas: 25.0,
            };
            let r = advise(&rx(frame(-90)), 100, Some(&POLAR), &fs(0.698, 0.4));
            let l = advise(&rx(frame(90)), 100, Some(&POLAR), &fs(-0.698, -0.4));
            assert_eq!((r.status, l.status), (Status::Ok, Status::Ok));
            assert_eq!((r.r_known, l.r_known), (known, known));
            assert_eq!(r.level, l.level);
            assert_eq!(r.level == Level::Unknown, !known);
            assert_eq!(
                (r.bank_opt, r.loss, r.shift_m),
                (l.bank_opt, l.loss, l.shift_m)
            );
            assert!((r.shift_bearing + l.shift_bearing).abs() < 1e-4);
        }
    }

    // ---------------------------------------------------------- Verlust und Ampel

    #[test]
    fn verlust_und_ampel() {
        let (w0, rt) = (3.0_f32, 110.0_f32);
        // bewertet wird mit 0,85·w0 = 2,55 m/s und 1,15·R = 126,5 m
        let o = optimum(&POLAR, 2.55, 126.5);
        let v = POLAR.speed_opt(o.bank);
        let r = circle_radius(o.bank, v);
        let fs = FlightState {
            roll: o.bank,
            heading: 0.0,
            tas: v,
        };
        // genau im Optimum: kein Verlust, grün
        let a = advise(&rx(msg(w0, rt, r, 0.0)), 100, Some(&POLAR), &fs);
        assert!(a.loss < 0.01 && a.level == Level::Green, "{a:?}");
        assert!((a.climb_opt - o.climb).abs() < 1e-6);
        // 70 m daneben: Verlust aus der Mittelung über den Kreis, zweiter Weg
        let a = advise(&rx(msg(w0, rt, r, 70.0)), 100, Some(&POLAR), &fs);
        let soll =
            mean_lift64(2.55, 126.5, r as f64, 0.0) - mean_lift64(2.55, 126.5, r as f64, 70.0);
        assert!(
            (a.loss_shift as f64 - soll).abs() < 0.003,
            "{} / {soll}",
            a.loss_shift
        );
        assert!(a.loss_shift > LOSS_YELLOW && a.level == Level::Red && a.loss_bank < 0.01);
        // zentriert, aber viel zu flach: Verlust kommt aus der Querneigung
        let flat = FlightState {
            roll: 20.0_f32.to_radians(),
            heading: 0.0,
            tas: POLAR.speed_opt(0.35),
        };
        let rf = circle_radius(flat.roll, flat.tas);
        let a = advise(&rx(msg(w0, rt, rf, 0.0)), 100, Some(&POLAR), &flat);
        assert!(a.loss_bank > LOSS_GREEN && a.loss_shift < 0.01, "{a:?}");
        assert!((a.loss - a.loss_bank - a.loss_shift).abs() < 1e-4);
        assert!(a.bank.abs() < a.band_lo, "flacher als das flache Optimum");
        // am Rand des flachen Optimums bleibt die Ampel grün
        let edge = FlightState {
            roll: o.band_lo + 0.005,
            heading: 0.0,
            tas: POLAR.speed_opt(o.band_lo),
        };
        let a = advise(
            &rx(msg(w0, rt, circle_radius(edge.roll, edge.tas), 0.0)),
            100,
            Some(&POLAR),
            &edge,
        );
        assert_eq!(a.level, Level::Green, "{a:?}");
        // Radius nur angenommen: Richtung ja, Ampel nein
        let mut m = msg(w0, rt, r, 70.0);
        m.r_known = false;
        let a = advise(&rx(m), 100, Some(&POLAR), &fs);
        assert_eq!(
            (a.status, a.level, a.r_known),
            (Status::Ok, Level::Unknown, false)
        );
        assert!(a.shift_now && a.shift_bearing.abs() < 0.01);
    }

    // ---------------------------------------------------------- Zustände ohne Zahl

    fn no_numbers(a: &Advice) -> bool {
        let n = Advice {
            status: a.status,
            confidence: a.confidence,
            ..Advice::default()
        };
        *a == n
    }

    #[test]
    fn zustaende_ohne_ersatzwert() {
        let fs = FlightState {
            roll: 0.7,
            heading: 1.0,
            tas: 27.0,
        };
        let good = msg(3.0, 120.0, 60.0, 10.0);
        assert_eq!(advise(&rx(good), 100, Some(&POLAR), &fs).status, Status::Ok);
        let cases: [(&str, ThermalMsg, Status); 6] = [
            (
                "kein Kreisflug",
                ThermalMsg {
                    circling: false,
                    ..good
                },
                Status::NotCircling,
            ),
            (
                "ungültig",
                ThermalMsg {
                    valid: false,
                    ..good
                },
                Status::Searching,
            ),
            (
                "wenig Konfidenz",
                ThermalMsg {
                    confidence: 0.2,
                    ..good
                },
                Status::Searching,
            ),
            (
                "Radius null",
                ThermalMsg { r: 0.0, ..good },
                Status::Searching,
            ),
            (
                "kein Aufwind",
                ThermalMsg { w0: 0.0, ..good },
                Status::Searching,
            ),
            (
                "Konfidenz NaN",
                ThermalMsg {
                    confidence: f32::NAN,
                    ..good
                },
                Status::Searching,
            ),
        ];
        // Ohne brauchbare Polare: eigener Zustand, damit die Anzeige den Grund nennen kann
        let bad = CirclePolar { a: 0.0, ..POLAR };
        for polar in [None, Some(&bad)] {
            let a = advise(&rx(good), 100, polar, &fs);
            assert_eq!(a.status, Status::NoPolar);
            assert!(no_numbers(&a), "{a:?}");
        }
        for (name, m, status) in cases {
            let a = advise(&rx(m), 100, Some(&POLAR), &fs);
            assert_eq!(a.status, status, "{name}");
            assert!(no_numbers(&a), "{name}: {a:?}");
        }
        // keine Polare, unplausible Polare
        assert!(no_numbers(&advise(&rx(good), 100, None, &fs)));
        let bad = CirclePolar {
            a: f32::NAN,
            ..POLAR
        };
        assert!(no_numbers(&advise(&rx(good), 100, Some(&bad), &fs)));
        // Flügel waagerecht: kein Kreis, keine Mitte
        let level = FlightState { roll: 0.02, ..fs };
        assert!(no_numbers(&advise(&rx(good), 100, Some(&POLAR), &level)));
    }

    #[test]
    fn nan_und_inf_robust() {
        let fs = FlightState {
            roll: 0.7,
            heading: 1.0,
            tas: 27.0,
        };
        let good = msg(3.0, 120.0, 60.0, 10.0);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let variants = [
                (ThermalMsg { w0: bad, ..good }, fs),
                (ThermalMsg { r: bad, ..good }, fs),
                (
                    ThermalMsg {
                        core_east: bad,
                        ..good
                    },
                    fs,
                ),
                (
                    ThermalMsg {
                        core_north: bad,
                        ..good
                    },
                    fs,
                ),
                (good, FlightState { roll: bad, ..fs }),
                (good, FlightState { heading: bad, ..fs }),
                (good, FlightState { tas: bad, ..fs }),
            ];
            for (i, (m, f)) in variants.iter().enumerate() {
                let a = advise(&rx(*m), 100, Some(&POLAR), f);
                assert_ne!(a.status, Status::Ok, "Fall {i} mit {bad}");
                assert!(no_numbers(&a), "Fall {i} mit {bad}: {a:?}");
            }
        }
        // Wiederanlauf: derselbe Empfänger liefert mit dem nächsten guten Frame wieder Zahlen
        let mut r = rx(ThermalMsg {
            w0: f32::NAN,
            ..good
        });
        assert_ne!(advise(&r, 100, Some(&POLAR), &fs).status, Status::Ok);
        r.receive(ThermalMsg { counter: 2, ..good }, 101);
        assert_eq!(advise(&r, 101, Some(&POLAR), &fs).status, Status::Ok);
        // extreme, aber endliche Werte: alles bleibt endlich
        let a = advise(
            &rx(msg(12.75, 510.0, 32767.0, -32767.0)),
            100,
            Some(&POLAR),
            &fs,
        );
        assert!(a.loss.is_finite() && a.shift_m.is_finite() && a.loss >= 0.0);
        let a = advise(
            &rx(msg(0.05, 10.0, -30000.0, 30000.0)),
            100,
            Some(&POLAR),
            &fs,
        );
        assert!(a.loss.is_finite() && a.shift_m.is_finite() && a.loss >= 0.0);
    }

    /// Die Empfehlung erscheint ab 0,30 und bleibt bis unter 0,20 stehen
    #[test]
    fn konfidenz_mit_hysterese() {
        let fs = FlightState {
            roll: 40.0 * DEG,
            heading: 0.0,
            tas: 26.0,
        };
        let good = msg(3.0, 110.0, 100.0, 20.0);
        let mut r = ThermalRx::default();
        let mut tick = 100;
        let mut seen = Vec::new();
        for confidence in [
            0.25,
            0.29,
            0.31,
            0.25,
            0.21,
            0.19,
            0.25,
            0.29,
            0.35,
            f32::NAN,
            0.25,
        ] {
            tick += 1;
            let m = ThermalMsg {
                confidence,
                counter: tick as u8,
                ..good
            };
            r.receive(m, tick);
            seen.push(advise(&r, tick, Some(&POLAR), &fs).status == Status::Ok);
        }
        assert_eq!(
            seen,
            [false, false, true, true, true, false, false, false, true, false, false]
        );
        // ein ungültiger Frame beendet das Vertrauen sofort, auch bei hoher Konfidenz
        r.receive(
            ThermalMsg {
                confidence: 0.9,
                ..good
            },
            tick + 1,
        );
        assert!(r.trusted);
        r.receive(
            ThermalMsg {
                confidence: 0.9,
                valid: false,
                ..good
            },
            tick + 2,
        );
        assert!(!r.trusted);
    }

    #[test]
    fn begrenzen_wie_clamp() {
        assert_eq!(clampf(-1.0, 0.0, 2.0), 0.0);
        assert_eq!(clampf(3.0, 0.0, 2.0), 2.0);
        assert_eq!(clampf(1.5, 0.0, 2.0), 1.5);
        assert!(clampf(f32::NAN, 0.0, 2.0).is_nan());
        // vertauschte Grenzen brechen nicht ab
        assert!(clampf(1.0, 2.0, 0.0).is_finite());
    }

    // ---------------------------------------------------------- ruhige Anzeige

    /// Empfehlung mit Kernabstand `shift_m`, wie `advise` sie liefert (Tendenz noch offen)
    fn with_shift(shift_m: f32) -> Advice {
        Advice {
            status: Status::Ok,
            r_known: true,
            turn_right: true,
            shift_m,
            trend_ref_m: shift_m,
            has_shift: shift_m >= SHIFT_MIN_M,
            ..Advice::default()
        }
    }

    /// Spielt Abstände durch `settle`; liefert die Tendenz je Takt
    fn trends(prev: &mut Advice, shifts: impl Iterator<Item = f32>) -> Vec<Trend> {
        shifts
            .map(|m| {
                let mut a = with_shift(m);
                settle(prev, &mut a);
                *prev = a;
                a.trend
            })
            .collect()
    }

    fn switches(t: &[Trend]) -> usize {
        t.windows(2).filter(|w| w[0] != w[1]).count()
    }

    /// Die Tendenz des Kernabstands folgt einer echten Änderung und bleibt bei Zittern still.
    #[test]
    fn tendenz_des_kernabstands() {
        // Zittern mit 8 m Hub um 50 m: die rohe Richtung wechselt jeden Takt, die Tendenz nie
        let mut prev = with_shift(50.0);
        let jitter = |k: usize| if k % 2 == 0 { 4.0 } else { -4.0 };
        let t = trends(&mut prev, (0..200).map(|k| 50.0 + jitter(k)));
        assert!(
            t.iter().all(|x| *x == Trend::Steady),
            "Zittern zeigt Tendenz"
        );

        // Annäherung 80 → 30 m mit 0,5 m je Takt, dazu ±3 m Zittern: genau ein Wechsel
        let mut prev = with_shift(80.0);
        let t = trends(
            &mut prev,
            (0..100).map(|k| 80.0 - 0.5 * k as f32 + 0.75 * jitter(k)),
        );
        assert_eq!(switches(&t), 1, "{t:?}");
        assert_eq!(t[0], Trend::Steady);
        assert_eq!(t[99], Trend::Closer);
        let first = t.iter().position(|x| *x == Trend::Closer).unwrap();
        assert!(
            (10..=30).contains(&first),
            "Tendenz erst nach {first} Takten"
        );

        // Der Abstand bleibt stehen: die Tendenz erlischt nach der Haltezeit, nicht vorher
        let rest = prev.shift_m;
        let age = prev.trend_age as usize;
        let t = trends(&mut prev, (0..100).map(|_| rest));
        let off = t.iter().position(|x| *x == Trend::Steady).unwrap();
        assert_eq!(off + 1 + age, TREND_HOLD_TICKS as usize);
        assert_eq!(switches(&t), 1);

        // Umkehr: erst der ganze Schritt in Gegenrichtung schaltet um
        let mut prev = with_shift(60.0);
        let t = trends(&mut prev, [49.0, 58.5, 49.5, 58.9, 59.1, 70.0].into_iter());
        assert_eq!(
            t,
            [
                Trend::Closer,
                Trend::Closer,
                Trend::Closer,
                Trend::Closer,
                Trend::Farther,
                Trend::Farther
            ]
        );

        // Ohne belastbaren Abstand, nach einem Wechsel der Kreisrichtung und nach einer
        // Lücke in der Empfehlung beginnt die Tendenz neu
        let closer = prev;
        assert_eq!(closer.trend, Trend::Farther);
        let mut a = with_shift(200.0);
        a.r_known = false;
        settle(&closer, &mut a);
        assert_eq!(a.trend, Trend::Steady);
        // auch dann nicht, wenn der Abstand schon vorher nicht belastbar war
        let mut before = with_shift(60.0);
        before.r_known = false;
        let mut a = with_shift(200.0);
        a.r_known = false;
        settle(&before, &mut a);
        assert_eq!(a.trend, Trend::Steady);
        let mut a = with_shift(200.0);
        a.turn_right = false;
        settle(&closer, &mut a);
        assert_eq!((a.trend, a.trend_ref_m), (Trend::Steady, 200.0));
        let mut a = with_shift(200.0);
        settle(&Advice::default(), &mut a);
        assert_eq!((a.trend, a.trend_ref_m), (Trend::Steady, 200.0));
        // advise selbst setzt nie eine Tendenz
        let m = msg(3.0, 110.0, 150.0, 40.0);
        let fs = FlightState {
            roll: 40.0 * DEG,
            heading: 0.0,
            tas: 26.0,
        };
        let adv = advise(&rx(m), 101, Some(&POLAR), &fs);
        assert_eq!(adv.status, Status::Ok);
        assert_eq!(
            (adv.trend, adv.trend_ref_m, adv.trend_age),
            (Trend::Steady, adv.shift_m, 0)
        );
    }

    /// Ein Wert, der um eine Schaltgrenze zittert, lässt die Anzeige nicht mitzittern; ein
    /// echter Wechsel kommt im selben Takt durch.
    #[test]
    fn anzeige_schaltet_mit_abstand() {
        let ok = |loss: f32, shift_m: f32, bearing_deg: f32, opt_deg: f32| {
            let mut a = Advice {
                status: Status::Ok,
                r_known: true,
                turn_right: true,
                loss,
                shift_m,
                shift_bearing: bearing_deg * DEG,
                bank_opt: opt_deg * DEG,
                ..Advice::default()
            };
            a.level = level_of(loss, LOSS_GREEN, LOSS_YELLOW);
            a.has_shift = shift_m >= SHIFT_MIN_M;
            a.shift_now = a.has_shift && a.shift_bearing.abs() < SHIFT_NOW_HALF_WIDTH;
            a.bank_opt_deg = (opt_deg + 0.5) as i16;
            a.loss_dm = (loss * 10.0 + 0.5) as i16;
            a
        };
        // Zittern um jede Grenze: Verlust 0,10 und 0,25 m/s, Verlagerung 15 m, Peilung 25°,
        // Soll 44,5°, Verlust 0,15 (Zahl 0.1/0.2)
        let cases: [(&str, [f32; 4], [f32; 4]); 6] = [
            (
                "gruen/gelb",
                [0.091, 30.0, 90.0, 40.2],
                [0.109, 30.0, 90.0, 40.2],
            ),
            (
                "gelb/rot",
                [0.241, 30.0, 90.0, 40.2],
                [0.259, 30.0, 90.0, 40.2],
            ),
            ("pfeil", [0.3, 13.0, 90.0, 40.2], [0.3, 17.0, 90.0, 40.2]),
            ("jetzt", [0.3, 30.0, 22.0, 40.2], [0.3, 30.0, 28.0, 40.2]),
            ("soll", [0.3, 30.0, 90.0, 44.3], [0.3, 30.0, 90.0, 44.7]),
            (
                "verlust",
                [0.33, 30.0, 90.0, 40.2],
                [0.37, 30.0, 90.0, 40.2],
            ),
        ];
        for (name, lo, hi) in cases {
            let shown = |a: &Advice| (a.level, a.has_shift, a.shift_now, a.bank_opt_deg, a.loss_dm);
            let (mut raw_changes, mut changes) = (0, 0);
            let mut prev = ok(lo[0], lo[1], lo[2], lo[3]);
            let mut prev_raw = prev;
            for i in 1..40 {
                let v = if i % 2 == 0 { lo } else { hi };
                let raw = ok(v[0], v[1], v[2], v[3]);
                let mut a = raw;
                settle(&prev, &mut a);
                raw_changes += (shown(&raw) != shown(&prev_raw)) as u32;
                changes += (shown(&a) != shown(&prev)) as u32;
                prev = a;
                prev_raw = raw;
            }
            assert_eq!(raw_changes, 39, "{name}: der Fall zittert nicht");
            assert!(changes <= 1, "{name}: {changes} Wechsel");
        }
        // Ein echter Wechsel wirkt sofort – bis auf die Ampelstufe, die ihre Verweildauer
        // abwartet: einen Takt vor deren Ablauf steht noch die alte Stufe, danach die neue
        let prev = ok(0.05, 5.0, 90.0, 40.0);
        let mut a = ok(0.40, 60.0, 5.0, 47.0);
        a.tick = 1000;
        settle(&prev, &mut a);
        assert_eq!(
            (a.level, a.has_shift, a.shift_now, a.bank_opt_deg, a.loss_dm),
            (Level::Green, true, true, 47, 4)
        );
        assert!(a.level_pending && a.level_since == 1000);
        for (tick, level) in [(1029, Level::Green), (1030, Level::Red)] {
            let mut b = ok(0.40, 60.0, 5.0, 47.0);
            b.tick = tick;
            settle(&a, &mut b);
            assert_eq!(b.level, level, "Takt {tick}");
            assert_eq!(b.level_pending, level == Level::Green);
        }
        // Grenzen des Schaltabstands (nach Ablauf der Verweildauer)
        for (loss, level) in [
            (LOSS_GREEN + LEVEL_HYST + 0.001, Level::Yellow),
            (LOSS_GREEN + LEVEL_HYST - 0.001, Level::Green),
        ] {
            let mut prev = ok(0.05, 30.0, 90.0, 40.0);
            (prev.level_pending, prev.level_since) = (true, 500);
            let mut a = ok(loss, 30.0, 90.0, 40.0);
            a.tick = 530;
            settle(&prev, &mut a);
            assert_eq!(a.level, level);
            assert!(!a.level_pending);
        }
        let mut a = ok(0.3, SHIFT_HOLD_M - 0.1, 0.0, 40.0);
        settle(&ok(0.3, 30.0, 0.0, 40.0), &mut a);
        assert!(!a.has_shift && !a.shift_now);
        let mut a = ok(0.3, 30.0, -33.0, 40.0);
        settle(&ok(0.3, 30.0, -20.0, 40.0), &mut a);
        assert!(!a.shift_now);
        // Ohne gemessenen Radius bleibt die Ampel aus
        let mut a = ok(0.3, 30.0, 90.0, 40.0);
        a.level = Level::Unknown;
        let mut prev = ok(0.3, 30.0, 90.0, 40.0);
        prev.level = Level::Unknown;
        settle(&prev, &mut a);
        assert_eq!(a.level, Level::Unknown);
        // Stand die Ampel aus, gilt die neue Stufe ohne Verweildauer
        let mut a = ok(0.3, 30.0, 90.0, 40.0);
        a.tick = 700;
        settle(&prev, &mut a);
        assert_eq!((a.level, a.level_pending), (Level::Red, false));
        // Nach einer Unterbrechung, anderem Drehsinn oder neuem Radius-Merker zählt nur der neue Wert
        for prev in [
            Advice::default(),
            Advice {
                turn_right: false,
                ..ok(0.05, 30.0, 0.0, 40.0)
            },
            Advice {
                r_known: false,
                ..ok(0.05, 30.0, 0.0, 40.0)
            },
        ] {
            let raw = ok(0.109, 12.0, 28.0, 40.7);
            let mut a = raw;
            settle(&prev, &mut a);
            assert_eq!(a, raw);
        }
    }

    /// advise() liefert die Anzeigewerte ohne Vorgeschichte: gerundet wie bisher
    #[test]
    fn anzeigewerte_aus_advise() {
        let fs = FlightState {
            roll: 30.0 * DEG,
            heading: 0.0,
            tas: 26.0,
        };
        let r = circle_radius(fs.roll, fs.tas);
        for off in [0.0_f32, 14.0, 16.0, 80.0] {
            let a = advise(&rx(msg(3.0, 110.0, r, off)), 100, Some(&POLAR), &fs);
            assert_eq!(a.status, Status::Ok);
            assert_eq!(a.has_shift, off >= SHIFT_MIN_M);
            assert_eq!(a.bank_opt_deg, (a.bank_opt / DEG + 0.5) as i16);
            assert_eq!(a.loss_dm, (a.loss * 10.0 + 0.5) as i16);
            assert_eq!(a.shift_now, off >= SHIFT_MIN_M);
        }
    }
}

//! Ansicht „Best Climb“: wohin der Kreis verlagert werden soll und wie steil.
//!
//! Die Ansicht rechnet nichts Fliegerisches. Sie zeichnet nur, was
//! [`advise`](crate::flight_physics::best_climb::advise) geliefert hat. Ohne gültige Daten steht
//! ein Fragezeichen da, nie ein Ersatzwert.
//!
//! Alle Linien werden mit Kantenglättung gezeichnet. Die Farbtabelle der Geräte kennt nur die
//! benannten Farben, deshalb wird die Deckung eines Bildpunkts auf die vorhandenen Graustufen
//! bzw. dunkleren Töne derselben Farbe abgebildet (gammarichtig: Deckung 0,14 ≙ DimGray).
//!
//! Aufwand: Nebeneinanderliegende Bildpunkte gleicher Farbe gehen als ein Lauf an das Display
//! (`fill_solid`, auf den Geräten ein Speicherfüllen). Das Skalenband braucht je Bildpunkt keine
//! Winkelfunktion; sein Inneres wird je Zeile aus zwei Wurzeln als fertiger Lauf bestimmt.
//!
//! Koordinaten: Entwurfsmaß ist ein Quadrat mit 480 Einheiten, es wird auf die Displaybreite
//! skaliert. Winkel laufen im Uhrzeigersinn ab „oben“.

use crate::{
    flight_physics::best_climb::{
        clampf, sqrt, tan, Advice, Level, Status, Trend, CONFIDENCE_MIN, DEG,
    },
    model::CoreModel,
    utils::Colors,
    CoreError, DrawImage,
};
use core::f32::consts::TAU;
use embedded_graphics::{prelude::*, primitives::Rectangle};
use u8g2_fonts::{
    fonts,
    types::{FontColor, HorizontalAlignment, VerticalPosition},
    FontRenderer,
};

#[allow(unused_imports)]
use micromath::F32Ext;

/// Schriften. Getrennt vom [`CoreModel`], damit die Ansicht ohne Gerät prüfbar ist.
pub struct Look<'a> {
    /// Hauptzahl
    pub main: &'a FontRenderer,
    /// Nebenwerte
    pub value: &'a FontRenderer,
    /// Beschriftung
    pub label: &'a FontRenderer,
    /// Schattierung (Tiefe im Band, Lichtkanten); siehe [`SHADING`]
    pub shading: bool,
}

/// Stufenregler der Schattierung auf den Geräten. Aus: flache Flächen wie vor der Schattierung,
/// weniger Läufe je Bild.
pub const SHADING: bool = true;

// Die Hauptzahl und auf kleinen Displays auch die Nebenwerte nutzen die Schriften des Geräts;
// eigene Schriften gibt es nur, wo das Gerät keine passende Größe hat.
const VALUE_LARGE: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub20_tr>();
const LABEL_LARGE: FontRenderer = FontRenderer::new::<fonts::u8g2_font_fub11_tr>();
const LABEL_SMALL: FontRenderer = FontRenderer::new::<fonts::u8g2_font_helvB08_tr>();

#[derive(PartialEq)]
pub struct BestClimb {}

impl BestClimb {
    pub fn new() -> BestClimb {
        BestClimb {}
    }

    pub fn draw<D>(&self, display: &mut D, cm: &CoreModel) -> Result<(), CoreError>
    where
        D: DrawTarget<Color = Colors, Error = CoreError> + DrawImage,
    {
        let width = cm.device_const.sizes.display.width;
        draw_advice(display, &cm.calculated.best_climb, &device_look(cm), width)
    }
}

/// Schriften des Geräts für diese Ansicht
fn device_look(cm: &CoreModel) -> Look<'_> {
    if cm.device_const.sizes.display.width >= 400 {
        Look {
            main: &cm.device_const.big_font,
            value: &VALUE_LARGE,
            label: &LABEL_LARGE,
            shading: SHADING,
        }
    } else {
        Look {
            main: &cm.device_const.big_font,
            value: &cm.device_const.small_font,
            label: &LABEL_SMALL,
            shading: SHADING,
        }
    }
}

/// Best Climb als Mitte der Vario-Seite (Auswahl „Best Climb“ unter „Center View Circling“).
///
/// Skala, Zeiger, Zahlen und Ton des Varios bleiben, wie sie sind; gezeichnet wird nur in den
/// freien Kreis in der Mitte. Der Maßstab folgt dem Halbmesser der Vario-Skala.
pub fn draw_center<D>(display: &mut D, cm: &CoreModel) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError> + DrawImage,
{
    let center = cm.device_const.sizes.display.center;
    draw_compact(
        display,
        &cm.calculated.best_climb,
        &device_look(cm),
        center,
        center.y as f32 / 240.0,
    )
}

/// Farbton einer Fläche. Die Stufen darunter dienen der Kantenglättung.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Tone {
    White,
    Mid,
    Dim,
    Green,
    Yellow,
    Red,
    Black,
    /// Schwarz auf dem weißen Band
    Ink,
    /// Füllung des Kernpfeils auf seinem weißen Rand
    BlueFill,
    GreenFill,
    /// Schattenkante an weißen Formen
    Shadow,
    /// Lichtseite des Kernpfeils (harte Kante, liegt auf der Füllung)
    BlueLight,
    GreenLight,
    /// Schattenseite des Zeigers
    Facet,
    /// Hof um den Zielkreis
    Glow,
    /// Eigener Kreis und Zielkreis der Draufsicht
    Own,
    Target,
}

const GRAYS: [(f32, Colors); 8] = [
    (0.07, Colors::DimGray),
    (0.18, Colors::Gray),
    (0.31, Colors::DarkGray),
    (0.47, Colors::Silver),
    (0.60, Colors::LightGray),
    (0.69, Colors::Gainsboro),
    (0.82, Colors::WhiteSmoke),
    (0.96, Colors::White),
];
const GREENS: [(f32, Colors); 4] = [
    (0.10, Colors::DarkGreen),
    (0.28, Colors::Green),
    (0.42, Colors::ForestGreen),
    (0.65, Colors::LimeGreen),
];
const YELLOWS: [(f32, Colors); 3] = [
    (0.12, Colors::Olive),
    (0.50, Colors::Gold),
    (0.85, Colors::Yellow),
];
const REDS: [(f32, Colors); 3] = [
    (0.12, Colors::Maroon),
    (0.35, Colors::FireBrick),
    (0.70, Colors::OrangeRed),
];

const INKS: [(f32, Colors); 7] = [
    (0.15, Colors::Gainsboro),
    (0.30, Colors::LightGray),
    (0.45, Colors::Silver),
    (0.60, Colors::DarkGray),
    (0.72, Colors::Gray),
    (0.84, Colors::DimGray),
    (0.93, Colors::Black),
];
const BLUE_FILL: [(f32, Colors); 2] = [(0.30, Colors::LightSkyBlue), (0.65, Colors::DodgerBlue)];
const GREEN_FILL: [(f32, Colors); 2] = [(0.30, Colors::PaleGreen), (0.65, Colors::LimeGreen)];

/// Farbe für eine Deckung 0..1; `None` heißt: Bildpunkt bleibt, wie er ist.
pub fn shade(tone: Tone, coverage: f32) -> Option<Colors> {
    let (table, gain): (&[(f32, Colors)], f32) = match tone {
        Tone::White => (&GRAYS, 1.0),
        Tone::Mid => (&GRAYS, 0.54),
        Tone::Dim => (&GRAYS, 0.22),
        Tone::Green => (&GREENS, 1.0),
        Tone::Yellow => (&YELLOWS, 1.0),
        Tone::Red => (&REDS, 1.0),
        Tone::Ink => (&INKS, 1.0),
        Tone::BlueFill => (&BLUE_FILL, 1.0),
        Tone::GreenFill => (&GREEN_FILL, 1.0),
        Tone::Shadow => (&GRAYS, 0.50),
        Tone::Glow => (&GRAYS, 0.12),
        Tone::Own => (&GRAYS, 0.34),
        Tone::Target => (&GRAYS, 0.72),
        Tone::BlueLight => (&[(0.5, Colors::LightSkyBlue)], 1.0),
        Tone::GreenLight => (&[(0.5, Colors::PaleGreen)], 1.0),
        Tone::Facet => (&[(0.5, Colors::Gainsboro)], 1.0),
        Tone::Black => {
            return if coverage > 0.5 {
                Some(Colors::Black)
            } else {
                None
            }
        }
    };
    let c = coverage * gain;
    // Die Stufen steigen an: von oben her gilt die erste erreichte
    table
        .iter()
        .rev()
        .find(|(min, _)| c >= *min)
        .map(|(_, color)| *color)
}

fn level_tone(level: Level) -> Tone {
    match level {
        Level::Green => Tone::Green,
        Level::Yellow => Tone::Yellow,
        Level::Red => Tone::Red,
        Level::Unknown => Tone::Mid,
    }
}

fn level_color(level: Level) -> Colors {
    match level {
        Level::Green => Colors::LimeGreen,
        Level::Yellow => Colors::Yellow,
        Level::Red => Colors::OrangeRed,
        Level::Unknown => Colors::Gray,
    }
}

/// Sicherheitsabstand der Abkürzungen in Bildpunkten: Nur was um mehr als diesen Betrag voll
/// gedeckt oder leer ist, wird ohne Rechnung je Bildpunkt gezeichnet oder übergangen. Er ist viel
/// größer als die Rundung und viel kleiner als eine Farbstufe.
const SAFE: f32 = 0.02;
/// Flacher als so viel Steigung je Bildpunkt gilt eine Kante als waagrecht; der Schnitt mit einer
/// Zeile wäre dann zu ungenau.
const FLAT: f32 = 0.01;

/// Bereich von x in der Zeile `lim`, in dem `|k·(x − x0) + c| ≤ half` gilt. Läuft die Kante fast
/// waagrecht, gibt es keinen brauchbaren Schnitt: `outer` (zu besuchender Bereich) liefert dann
/// die ganze Zeile, sonst (sicher erfüllter Bereich) alles oder nichts.
fn row_range(k: f32, c: f32, half: f32, x0: f32, lim: (i32, i32), outer: bool) -> (f32, f32) {
    let (l0, l1) = (lim.0 as f32, lim.1 as f32);
    if k.abs() > FLAT {
        let (mid, reach) = (x0 - c / k, half / k.abs());
        return (clampf(mid - reach, l0, l1), clampf(mid + reach, l0, l1));
    }
    let holds = |x: f32| (k * (x - x0) + c).abs() <= half;
    if outer || (holds(l0) && holds(l1)) {
        (l0, l1)
    } else {
        (l0, l0 - 1.0)
    }
}

/// Zeichenfläche mit geglätteten Grundformen.
///
/// Bildpunkte werden nicht einzeln geschrieben: aufeinanderfolgende Punkte einer Zeile mit
/// derselben Farbe sammelt die Fläche zu einem Lauf und gibt ihn in einem Stück ab.
struct Canvas<'a, D> {
    d: &'a mut D,
    w: i32,
    h: i32,
    run_x: i32,
    run_y: i32,
    run_len: u32,
    run_color: Colors,
}

impl<'a, D> Canvas<'a, D>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    fn new(d: &'a mut D) -> Self {
        let size = d.bounding_box().size;
        Canvas {
            d,
            w: size.width as i32,
            h: size.height as i32,
            run_x: 0,
            run_y: 0,
            run_len: 0,
            run_color: Colors::Black,
        }
    }

    /// Gibt den angesammelten Lauf an das Display ab
    fn flush(&mut self) -> Result<(), CoreError> {
        let len = self.run_len;
        self.run_len = 0;
        match len {
            0 => Ok(()),
            1 => Pixel(Point::new(self.run_x, self.run_y), self.run_color).draw(self.d),
            _ => self.d.fill_solid(
                &Rectangle::new(Point::new(self.run_x, self.run_y), Size::new(len, 1)),
                self.run_color,
            ),
        }
    }

    /// Das Display für Schrift; vorher ist alles Gesammelte abgegeben
    fn raw(&mut self) -> Result<&mut D, CoreError> {
        self.flush()?;
        Ok(self.d)
    }

    fn emit(&mut self, x: i32, y: i32, color: Colors) -> Result<(), CoreError> {
        if x < 0 || y < 0 || x >= self.w || y >= self.h {
            return Ok(());
        }
        if self.run_len > 0
            && y == self.run_y
            && x == self.run_x + self.run_len as i32
            && color == self.run_color
        {
            self.run_len += 1;
            return Ok(());
        }
        self.flush()?;
        self.run_x = x;
        self.run_y = y;
        self.run_len = 1;
        self.run_color = color;
        Ok(())
    }

    /// Fertiger Lauf von `xa` bis einschließlich `xb`
    fn span(&mut self, xa: i32, xb: i32, y: i32, color: Colors) -> Result<(), CoreError> {
        let (xa, xb) = (xa.max(0), xb.min(self.w - 1));
        if y < 0 || y >= self.h || xb < xa {
            return Ok(());
        }
        self.flush()?;
        self.run_x = xa;
        self.run_y = y;
        self.run_len = (xb - xa + 1) as u32;
        self.run_color = color;
        Ok(())
    }

    fn put(&mut self, x: i32, y: i32, tone: Tone, coverage: f32) -> Result<(), CoreError> {
        match shade(tone, coverage) {
            Some(color) => self.emit(x, y, color),
            None => Ok(()),
        }
    }

    /// Voll gedeckter Lauf von `xa` bis einschließlich `xb`; schließt an den gesammelten Lauf an
    fn solid(&mut self, xa: i32, xb: i32, y: i32, color: Option<Colors>) -> Result<(), CoreError> {
        let (xa, xb) = (xa.max(0), xb.min(self.w - 1));
        let Some(color) = color else {
            return Ok(());
        };
        if xb < xa {
            return Ok(());
        }
        self.emit(xa, y, color)?;
        // `emit` verwirft Punkte außerhalb; nur ein angenommener Punkt wird verlängert
        if (0..self.h).contains(&y) {
            self.run_len += (xb - xa) as u32;
        }
        Ok(())
    }

    /// Kreisbogen der halben Strichbreite `hw` mit runden Enden. `a0 < a1` in Radiant; eine
    /// Spanne ab 2π ergibt einen vollen Ring. Es werden nur die Bildpunkte des Rings besucht.
    #[allow(clippy::too_many_arguments)]
    fn arc(
        &mut self,
        cx: f32,
        cy: f32,
        r: f32,
        hw: f32,
        a0: f32,
        a1: f32,
        tone: Tone,
    ) -> Result<(), CoreError> {
        if !(cx.is_finite() && cy.is_finite() && r.is_finite() && a0.is_finite() && a1.is_finite())
            || r <= 0.0
            || r > 4000.0
            || a1 < a0
        {
            return Ok(());
        }
        let full = a1 - a0 >= TAU - 0.01;
        let mid = 0.5 * (a0 + a1);
        let half = 0.5 * (a1 - a0);
        // Der volle Ring braucht keine Winkelfunktion
        let (mx, my, cos_half, e0, e1) = if full {
            (0.0, 0.0, 0.0, (cx, cy), (cx, cy))
        } else {
            (
                F32Ext::sin(mid),
                -F32Ext::cos(mid),
                F32Ext::cos(half),
                (cx + r * F32Ext::sin(a0), cy - r * F32Ext::cos(a0)),
                (cx + r * F32Ext::sin(a1), cy - r * F32Ext::cos(a1)),
            )
        };
        let ro = r + hw + 1.0;
        let ri = (r - hw - 1.0).max(0.0);
        // Zwischen diesen Quadraten ist ein Bildpunkt voll gedeckt, außerhalb der weiteren leer:
        // beides steht ohne Wurzel und Farbtabelle fest. Bei vollen Ringen gilt das überall, bei
        // Bögen nur innerhalb des Winkels.
        let color = shade(tone, 1.0);
        let whole = full || half >= 3.1;
        let sq = |v: f32| v.max(0.0) * v.max(0.0);
        let (fo2, fi2) = (sq(r + hw - 0.5 - SAFE), sq(r - hw + 0.5 + SAFE));
        let (lo2, li2) = (sq(r + hw + 0.5 + SAFE), sq(r - hw - 0.5 - SAFE));
        let y0 = ((cy - ro) as i32).max(0);
        let y1 = ((cy + ro) as i32 + 1).min(self.h - 1);
        for y in y0..=y1 {
            let dy = y as f32 - cy;
            if dy.abs() > ro {
                continue;
            }
            let xo = sqrt(ro * ro - dy * dy);
            let xi = if dy.abs() < ri {
                sqrt(ri * ri - dy * dy)
            } else {
                0.0
            };
            let spans = if xi > 0.0 {
                [(cx - xo, cx - xi), (cx + xi, cx + xo)]
            } else {
                [(cx - xo, cx + xo), (1.0, 0.0)]
            };
            for (xa, xb) in spans {
                let (xa, xb) = ((xa as i32 - 1).max(0), (xb as i32 + 1).min(self.w - 1));
                for x in xa..=xb {
                    let dx = x as f32 - cx;
                    let d2 = dx * dx + dy * dy;
                    if whole {
                        if d2 > lo2 || d2 < li2 {
                            continue;
                        }
                        if d2 >= fi2 && d2 <= fo2 {
                            self.solid(x, x, y, color)?;
                            continue;
                        }
                    }
                    let len = sqrt(d2);
                    let inside = whole || dx * mx + dy * my >= len * cos_half;
                    let dist = if inside {
                        (len - r).abs()
                    } else {
                        let d0 = (x as f32 - e0.0) * (x as f32 - e0.0)
                            + (y as f32 - e0.1) * (y as f32 - e0.1);
                        let d1 = (x as f32 - e1.0) * (x as f32 - e1.0)
                            + (y as f32 - e1.1) * (y as f32 - e1.1);
                        sqrt(d0.min(d1))
                    };
                    self.put(x, y, tone, clampf(0.5 + hw - dist, 0.0, 1.0))?;
                }
            }
        }
        self.flush()
    }

    /// Strich mit runden Enden
    #[allow(clippy::too_many_arguments)]
    fn line(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        hw: f32,
        tone: Tone,
    ) -> Result<(), CoreError> {
        if !(x0.is_finite() && y0.is_finite() && x1.is_finite() && y1.is_finite()) {
            return Ok(());
        }
        let (bx, by) = (x1 - x0, y1 - y0);
        let bb = (bx * bx + by * by).max(1e-6);
        let pad = hw + 1.0;
        let xa = ((x0.min(x1) - pad) as i32).max(0);
        let xb = ((x0.max(x1) + pad) as i32 + 1).min(self.w - 1);
        let ya = ((y0.min(y1) - pad) as i32).max(0);
        let yb = ((y0.max(y1) + pad) as i32 + 1).min(self.h - 1);
        // Je Zeile nur das Stück besuchen, das der Streifen um die Gerade schneidet, und das voll
        // gedeckte Innere als Lauf schreiben. `ux`, `uy` ist die Richtung des Strichs.
        let color = shade(tone, 1.0);
        let len = sqrt(bb);
        let (ux, uy) = (bx / len, by / len);
        let core = hw - 0.5 - SAFE;
        for y in ya..=yb {
            let py = y as f32 - y0;
            // Abstand zur Geraden und Lage längs des Strichs sind linear in x
            let across =
                |half: f32, outer: bool| row_range(uy, -py * ux, half, x0, (xa, xb), outer);
            let (sa, sb) = across(pad, true);
            let (sa, sb) = ((sa as i32 - 1).max(xa), (sb as i32 + 1).min(xb));
            let (mut fa, mut fb) = (1, 0);
            if core > 0.0 && bb > 1.0 {
                let (ca, cb) = across(core, false);
                let (la, lb) = row_range(ux, py * uy - 0.5 * len, 0.5 * len, x0, (xa, xb), false);
                fa = (ca.max(la) + SAFE).ceil() as i32;
                fb = (cb.min(lb) - SAFE).floor() as i32;
            }
            let mut x = sa;
            while x <= sb {
                if x == fa && fb >= fa {
                    self.solid(fa, fb.min(sb), y, color)?;
                    x = fb + 1;
                    continue;
                }
                let px = x as f32 - x0;
                let x_now = x;
                x += 1;
                let t = clampf((px * bx + py * by) / bb, 0.0, 1.0);
                let (qx, qy) = (px - t * bx, py - t * by);
                let d2 = qx * qx + qy * qy;
                if d2 > pad * pad {
                    continue;
                }
                self.put(x_now, y, tone, clampf(0.5 + hw - sqrt(d2), 0.0, 1.0))?;
            }
        }
        self.flush()
    }

    /// Gefüllte Scheibe
    fn disc(&mut self, cx: f32, cy: f32, r: f32, tone: Tone) -> Result<(), CoreError> {
        if !(cx.is_finite() && cy.is_finite() && r.is_finite()) || r > 4000.0 {
            return Ok(());
        }
        let ro = r + 1.0;
        let color = shade(tone, 1.0);
        let full = (r - 0.5 - SAFE).max(0.0);
        for y in ((cy - ro) as i32).max(0)..=((cy + ro) as i32 + 1).min(self.h - 1) {
            let dy = y as f32 - cy;
            if dy.abs() > ro {
                continue;
            }
            let xo = sqrt(ro * ro - dy * dy);
            for x in ((cx - xo) as i32 - 1).max(0)..=((cx + xo) as i32 + 1).min(self.w - 1) {
                let dx = x as f32 - cx;
                let d2 = dx * dx + dy * dy;
                if d2 <= full * full {
                    self.solid(x, x, y, color)?;
                    continue;
                }
                self.put(x, y, tone, clampf(0.5 + r - sqrt(d2), 0.0, 1.0))?;
            }
        }
        self.flush()
    }

    /// Gefülltes Dreieck (Ecken im Uhrzeigersinn auf dem Bildschirm)
    fn triangle(&mut self, p: [(f32, f32); 3], tone: Tone) -> Result<(), CoreError> {
        if p.iter().any(|q| !(q.0.is_finite() && q.1.is_finite())) {
            return Ok(());
        }
        let xa = (p[0].0.min(p[1].0).min(p[2].0) as i32 - 1).max(0);
        let xb = (p[0].0.max(p[1].0).max(p[2].0) as i32 + 2).min(self.w - 1);
        let ya = (p[0].1.min(p[1].1).min(p[2].1) as i32 - 1).max(0);
        let yb = (p[0].1.max(p[1].1).max(p[2].1) as i32 + 2).min(self.h - 1);
        let mut edges = [(0.0f32, 0.0f32, 0.0f32); 3];
        for i in 0..3 {
            let (a, b) = (p[i], p[(i + 1) % 3]);
            let (ex, ey) = (b.0 - a.0, b.1 - a.1);
            let len = sqrt(ex * ex + ey * ey).max(1e-6);
            // Außennormale bei Umlauf im Uhrzeigersinn (y nach unten): (ey, −ex)
            let (nx, ny) = (ey / len, -ex / len);
            edges[i] = (nx, ny, -(nx * a.0 + ny * a.1));
        }
        // Je Zeile: das Stück, in dem alle drei Kanten noch Deckung zulassen, und darin das voll
        // gedeckte Innere
        let color = shade(tone, 1.0);
        for y in ya..=yb {
            let (mut oa, mut ob) = (xa as f32, xb as f32);
            let (mut ia, mut ib) = (oa, ob);
            for (nx, ny, c) in edges {
                let rest = ny * y as f32 + c;
                if nx.abs() > FLAT {
                    let (o, i) = ((0.5 + SAFE - rest) / nx, (-0.5 - SAFE - rest) / nx);
                    if nx > 0.0 {
                        ob = ob.min(o);
                        ib = ib.min(i);
                    } else {
                        oa = oa.max(o);
                        ia = ia.max(i);
                    }
                } else {
                    let (da, db) = (nx * xa as f32 + rest, nx * xb as f32 + rest);
                    if da.min(db) > 0.5 + SAFE {
                        ob = oa - 1.0;
                    }
                    if da.max(db) > -0.5 - SAFE {
                        ib = ia - 1.0;
                    }
                }
            }
            if ob < oa {
                continue;
            }
            let (fa, fb) = ((ia + SAFE).ceil() as i32, (ib - SAFE).floor() as i32);
            let sb = (ob as i32 + 1).min(xb);
            let mut x_next = (oa as i32 - 1).max(xa);
            while x_next <= sb {
                let x = x_next;
                if x == fa && fb >= fa {
                    self.solid(fa, fb.min(sb), y, color)?;
                    x_next = fb + 1;
                    continue;
                }
                x_next += 1;
                let mut d = f32::MIN;
                for (nx, ny, c) in edges {
                    d = d.max(nx * x as f32 + ny * y as f32 + c);
                }
                self.put(x, y, tone, clampf(0.5 - d, 0.0, 1.0))?;
            }
        }
        self.flush()
    }

    /// Ringstück der halben Breite `hw` zwischen den Winkeln `a0 < a1` (Spanne unter π), wahlweise
    /// mit runden Enden.
    ///
    /// `paint(m, deckung, t)` liefert die Farbe; `m` ist der Abstand zur näheren Stirnseite in
    /// Bildpunkten, `t` die Lage quer zum Band (innen negativ, außen positiv). Mit `solid` ist
    /// das voll gedeckte Innere einfarbig und wird je Zeile als fertiger Lauf geschrieben. Mit
    /// `rings` (obere Grenze von `t`, Farbe; aufsteigend, die letzte Grenze zählt nicht) ist es
    /// quer gestuft: je Zeile ein Lauf je Stufe, die Grenzen kommen aus einer Wurzel je Lauf. Gerechnet wird ohne Winkelfunktion je Bildpunkt: die Lage zu
    /// den Stirnseiten ergibt sich aus zwei Skalarprodukten.
    #[allow(clippy::too_many_arguments)]
    fn band<F>(
        &mut self,
        cx: f32,
        cy: f32,
        r: f32,
        hw: f32,
        a0: f32,
        a1: f32,
        round: bool,
        solid: Option<Colors>,
        rings: &[(f32, Colors)],
        paint: F,
    ) -> Result<(), CoreError>
    where
        F: Fn(f32, f32, f32) -> Option<Colors>,
    {
        if !(cx.is_finite() && cy.is_finite() && r.is_finite() && a0.is_finite() && a1.is_finite())
            || r <= 0.0
            || r > 4000.0
            || hw <= 0.0
            || a1 <= a0
            || a1 - a0 >= 3.1
        {
            return Ok(());
        }
        let (s0, c0) = (F32Ext::sin(a0), F32Ext::cos(a0));
        let (s1, c1) = (F32Ext::sin(a1), F32Ext::cos(a1));
        let ends = [(cx + r * s0, cy - r * c0), (cx + r * s1, cy - r * c1)];
        let ro = r + hw + 1.0;
        let ri = (r - hw - 1.0).max(0.0);
        // Zwischen diesen Halbmessern ist ein Bildpunkt voll gedeckt
        let (fo, fi) = (r + hw - 0.5, r - hw + 0.5);
        // Nur die Zeilen und Spalten anfassen, in denen das Ringstück liegen kann
        let a_max = a0.abs().max(a1.abs());
        let y_end = if a_max < 0.25 * TAU {
            cy - ri * F32Ext::cos(a_max) + hw + 2.0
        } else {
            cy + ro
        };
        for y in ((cy - ro) as i32).max(0)..=(y_end as i32 + 1).min(self.h - 1) {
            let dy = y as f32 - cy;
            let xo = sqrt((ro * ro - dy * dy).max(0.0));
            let xi = sqrt((ri * ri - dy * dy).max(0.0)) - 1.0;
            let mut xa = ((cx - xo) as i32).max(0);
            let mut xb = ((cx + xo) as i32 + 1).min(self.w - 1);
            // Jenseits der Stirnseiten ist nichts zu zeichnen; bei runden Enden reicht die Kappe
            // noch die halbe Breite weiter
            let over = if round { hw + 1.0 } else { 0.5 + SAFE };
            if c0 > 0.05 {
                xa = xa.max((cx + (-over - s0 * dy) / c0) as i32 - 1);
            }
            if c1 > 0.05 {
                xb = xb.min((cx + (over - s1 * dy) / c1) as i32 + 1);
            }

            // Volles Inneres dieser Zeile: Ring geschnitten mit den beiden Stirnseiten
            let mut full = [(1i32, 0i32); 2];
            if solid.is_some() && c0 > 0.05 && c1 > 0.05 && dy.abs() < fo && fi > 0.0 {
                let lo = (0.5 - s0 * dy) / c0;
                let hi = (-0.5 - s1 * dy) / c1;
                let wo = sqrt(fo * fo - dy * dy);
                let parts = if dy.abs() < fi {
                    let wi = sqrt(fi * fi - dy * dy);
                    [(-wo, -wi), (wi, wo)]
                } else {
                    [(-wo, wo), (1.0, 0.0)]
                };
                for (k, (a, b)) in parts.into_iter().enumerate() {
                    let (a, b) = (a.max(lo), b.min(hi));
                    if b >= a {
                        full[k] = (
                            ((cx + a).ceil() as i32).max(xa),
                            ((cx + b).floor() as i32).min(xb),
                        );
                    }
                }
            }

            let mut x = xa;
            while x <= xb {
                if let Some(color) = solid {
                    if let Some(&(_, b)) = full.iter().find(|(a, b)| *a == x && *b >= *a) {
                        if rings.is_empty() {
                            self.span(x, b, y, color)?;
                        }
                        let mut xs = x;
                        while xs <= b && !rings.is_empty() {
                            let dxs = xs as f32 - cx;
                            let t = sqrt(dxs * dxs + dy * dy) - r;
                            let k = rings
                                .iter()
                                .position(|(lim, _)| t < *lim)
                                .unwrap_or(rings.len() - 1);
                            // Links der Mitte fällt der Halbmesser mit x, rechts steigt er
                            let leave = if dxs < 0.0 {
                                if k == 0 {
                                    None
                                } else {
                                    Some(r + rings[k - 1].0)
                                }
                            } else if k + 1 == rings.len() {
                                None
                            } else {
                                Some(r + rings[k].0)
                            };
                            let q = leave.map_or(-1.0, |rr| rr * rr - dy * dy);
                            let xe = if q > 0.0 {
                                let cut = if dxs < 0.0 {
                                    cx - sqrt(q)
                                } else {
                                    cx + sqrt(q)
                                };
                                (cut.floor() as i32).max(xs).min(b)
                            } else if dxs < 0.0 {
                                (cx.floor() as i32).max(xs).min(b)
                            } else {
                                b
                            };
                            self.span(xs, xe, y, rings[k].1)?;
                            xs = xe + 1;
                        }
                        x = b + 1;
                        continue;
                    }
                }
                let px = x;
                x += 1;
                let dx = px as f32 - cx;
                if dx.abs() < xi {
                    // Im leeren Innern des Rings: gleich auf die andere Seite
                    x = x.max((cx + xi) as i32);
                    continue;
                }
                let d2 = dx * dx + dy * dy;
                if d2 < ri * ri || d2 > ro * ro {
                    continue;
                }
                // Abstand zu den Stirnseiten: ρ·sin(Winkel − a0) und ρ·sin(a1 − Winkel)
                let m0 = s0 * dy + c0 * dx;
                let m1 = -s1 * dy - c1 * dx;
                let m = m0.min(m1);
                let (cov, t) = if m >= 0.0 || !round {
                    let t = sqrt(d2) - r;
                    let radial = 0.5 + hw - t.abs();
                    if round {
                        (radial, t)
                    } else {
                        (radial.min(0.5 + m), t)
                    }
                } else {
                    // Runde Stirnseite: die Stufen laufen um das Ende herum
                    let e = if m0 < 0.0 { ends[0] } else { ends[1] };
                    let (ex, ey) = (px as f32 - e.0, y as f32 - e.1);
                    let dist = sqrt(ex * ex + ey * ey);
                    // zur Spitze der Kappe hin läuft die Stufung stetig aus
                    let radial = sqrt(d2) - r;
                    let turn = clampf(radial / (0.35 * dist).max(0.01), -1.0, 1.0);
                    (0.5 + hw - dist, dist * turn)
                };
                if cov <= 0.0 {
                    continue;
                }
                if let Some(color) = paint(m, cov.min(1.0), t) {
                    self.emit(px, y, color)?;
                }
            }
        }
        self.flush()
    }
}

/// Zahl ohne Vorzeichen als Text, wahlweise mit einer Nachkommastelle (`value` dann in Zehnteln)
fn fmt_num(buf: &mut [u8; 8], value: i32, tenths: bool, prefix: Option<u8>) -> &str {
    let mut v = value.clamp(0, 9999) as u32;
    let mut i = buf.len();
    if tenths {
        i -= 1;
        buf[i] = b'0' + (v % 10) as u8;
        v /= 10;
        i -= 1;
        buf[i] = b'.';
    }
    loop {
        i -= 1;
        buf[i] = b'0' + (v % 10) as u8;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    if let Some(p) = prefix {
        i -= 1;
        buf[i] = p;
    }
    core::str::from_utf8(&buf[i..]).unwrap_or("")
}

/// Text mittig auf eine Grundlinie; liefert die rechte Kante
fn text<D>(
    display: &mut D,
    font: &FontRenderer,
    s: &str,
    x: f32,
    y: f32,
    color: Colors,
) -> Result<i32, CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    let bounds = font.render_aligned(
        s,
        Point::new(x as i32, y as i32),
        VerticalPosition::Baseline,
        HorizontalAlignment::Center,
        FontColor::Transparent(color),
        display,
    )?;
    Ok(match bounds {
        Some(b) => b.top_left.x + b.size.width as i32,
        None => x as i32,
    })
}

/// Farbstufen der Soll-Zone von der Stirnseite zur Mitte: blass einlaufend, innen satt. Die
/// vierte Stufe ist die Schattenkante (nur mit Schattierung).
fn level_ramp(level: Level) -> Option<[Colors; 4]> {
    match level {
        Level::Green => Some([
            Colors::PaleGreen,
            Colors::LimeGreen,
            Colors::ForestGreen,
            Colors::Green,
        ]),
        Level::Yellow => Some([
            Colors::Khaki,
            Colors::Gold,
            Colors::Goldenrod,
            Colors::DarkGoldenrod,
        ]),
        Level::Red => Some([
            Colors::LightSalmon,
            Colors::Tomato,
            Colors::Crimson,
            Colors::FireBrick,
        ]),
        Level::Unknown => None,
    }
}

/// Stufen quer über das Skalenband im Entwurfsmaß: Lage ab der Bandmitte bis zu der die Stufe
/// reicht, Farbe, Helligkeit für die Kantenglättung. Innen liegt der Schatten, außen eine
/// schmale Kante; dazwischen bleibt das Band weiß, damit die Ziffern klar stehen.
const BAND_STEPS: [(f32, Colors, f32); 7] = [
    (-24.5, Colors::Silver, 0.50),
    (-21.5, Colors::LightGray, 0.62),
    (-17.5, Colors::Gainsboro, 0.72),
    (-12.0, Colors::WhiteSmoke, 0.85),
    (21.5, Colors::White, 1.0),
    (24.5, Colors::WhiteSmoke, 0.85),
    (99.0, Colors::Gainsboro, 0.72),
];

/// Teilung der Skala als Tabelle: Grad, Sinus, Kosinus
const SCALE: [(i32, f32, f32); 5] = [
    (0, 0.0, 1.0),
    (15, 0.258_819, 0.965_926),
    (30, 0.5, 0.866_025),
    (
        45,
        core::f32::consts::FRAC_1_SQRT_2,
        core::f32::consts::FRAC_1_SQRT_2,
    ),
    (60, 0.866_025, 0.5),
];
/// Lage der Buchstaben L und R neben der Nullmarke: Sinus und Kosinus von 9°
const SIDE_LETTER: (f32, f32) = (0.156_434, 0.987_688);

// Maße im Entwurfsmaß 480
/// Mitte und Halbmesser der Draufsicht
const PLAN_Y: f32 = 212.0;
const PLAN_R: f32 = 58.0;
/// Abstand der Nebenwerte von der Mitte und Grundlinie ihrer Beschriftung
const SIDE_X: f32 = 120.0;
const LABEL_Y: f32 = 336.0;

/// Zeichnet die ganze Ansicht aus einer Empfehlung.
///
/// `width` ist die Displaybreite; gezeichnet wird in das Quadrat `width × width` wie beim
/// Vario. Alle Maße sind für 480 Bildpunkte entworfen und werden mit `width / 480` skaliert.
pub fn draw_advice<D>(
    display: &mut D,
    adv: &Advice,
    look: &Look,
    width: u32,
) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    display.clear(Colors::Black)?;
    let u = width as f32 / 480.0;
    let mut cv = Canvas::new(display);
    let full_h = cv.h;
    let c = 240.0 * u;
    let ok = adv.status == Status::Ok;
    let side = if adv.turn_right { 1.0 } else { -1.0 };

    // Skalenband wie die C-Skala des Varios: kräftig, runde Enden. Bogenwinkel = Querneigung.
    let (r_band, hw_band) = (206.0 * u, 27.0 * u);
    let (r_in, r_out) = (r_band - hw_band, r_band + hw_band);
    let a_end = 65.0 * DEG;
    let mut rings = [(0.0f32, Colors::White); 7];
    for (ring, step) in rings.iter_mut().zip(BAND_STEPS) {
        *ring = (step.0 * u, step.1);
    }
    cv.band(
        c,
        c,
        r_band,
        hw_band,
        -a_end,
        a_end,
        true,
        Some(Colors::White),
        if look.shading { &rings } else { &[] },
        |_, cov, t| {
            let gain = if look.shading {
                BAND_STEPS
                    .iter()
                    .find(|step| t < step.0 * u)
                    .map_or(0.72, |step| step.2)
            } else {
                1.0
            };
            shade(Tone::White, cov * gain)
        },
    )?;

    // Soll-Zone: schmaler Streifen am Innenrand des Bands, dort liegt der Zeiger an.
    // Zu den Stirnseiten läuft die Farbe blass aus.
    let (r_zone, hw_zone) = (r_in + 7.5 * u, 5.5 * u);
    if ok && adv.r_known && adv.band_hi > adv.band_lo {
        if let Some(ramp) = level_ramp(adv.level) {
            let lo = clampf(adv.band_lo, 0.0, 63.0 * DEG);
            let hi = clampf(adv.band_hi, 0.0, 63.0 * DEG);
            let (a0, a1) = if adv.turn_right { (lo, hi) } else { (-hi, -lo) };
            let len = r_zone * (a1 - a0);
            let (m_pale, m_mid) = ((0.10 * len).max(1.5), (0.24 * len).max(3.0));
            let shading = look.shading;
            cv.band(
                c,
                c,
                r_zone,
                hw_zone,
                a0,
                a1,
                false,
                None,
                &[],
                |m, cov, t| {
                    if cov <= 0.5 {
                        None
                    } else if m < m_pale {
                        Some(ramp[0])
                    } else if m < m_mid {
                        Some(ramp[1])
                    } else if shading && t > 0.35 * hw_zone {
                        // Lichtkante außen, Schattenkante innen: der Streifen wirkt gewölbt
                        Some(ramp[1])
                    } else if shading && t < -0.55 * hw_zone {
                        Some(ramp[3])
                    } else {
                        Some(ramp[2])
                    }
                },
            )?;
        }
    }

    // Teilung außen, Ziffern in der Bandmitte. Die Skala gilt nach beiden Seiten: L und R an
    // der Nullmarke; im Kreisflug tritt die abgewandte Seite zurück.
    let r_txt = r_in + 28.0 * u;
    for sgn in [-1.0f32, 1.0] {
        let active = !ok || (sgn > 0.0) == adv.turn_right;
        let ink_color = if active {
            Colors::Black
        } else {
            Colors::DarkGray
        };
        for (deg, sin, co) in SCALE {
            if deg == 0 && sgn < 0.0 {
                continue;
            }
            let s = sgn * sin;
            let major = deg % 30 == 0;
            let len = if major { 13.0 } else { 8.0 } * u;
            let hw = if major { 2.2 } else { 1.3 } * u;
            cv.line(
                c + (r_out - len) * s,
                c - (r_out - len) * co,
                c + (r_out - 1.0) * s,
                c - (r_out - 1.0) * co,
                hw.max(0.7),
                Tone::Ink,
            )?;
            if major && deg != 0 {
                let mut buf = [0u8; 8];
                let txt = fmt_num(&mut buf, deg, false, None);
                look.value.render_aligned(
                    txt,
                    Point::new((c + r_txt * s) as i32, (c - r_txt * co) as i32),
                    VerticalPosition::Center,
                    HorizontalAlignment::Center,
                    FontColor::Transparent(ink_color),
                    cv.raw()?,
                )?;
            }
        }
        let (s, co) = (sgn * SIDE_LETTER.0, SIDE_LETTER.1);
        look.value.render_aligned(
            if sgn < 0.0 { "L" } else { "R" },
            Point::new((c + r_txt * s) as i32, (c - r_txt * co) as i32),
            VerticalPosition::Center,
            HorizontalAlignment::Center,
            FontColor::Transparent(ink_color),
            cv.raw()?,
        )?;
    }

    if ok {
        // Marke des Optimums: Keil im Band, Spitze von außen auf den Soll-Streifen
        if adv.r_known {
            let a = side * clampf(adv.bank_opt, 0.0, 63.0 * DEG);
            let (s, co) = (F32Ext::sin(a), F32Ext::cos(a));
            let (tip, base, half) = (r_in + 13.0 * u, r_in + 21.0 * u, 5.5 * u);
            cv.triangle(
                [
                    (c + tip * s, c - tip * co),
                    (c + base * s - half * co, c - base * co - half * s),
                    (c + base * s + half * co, c - base * co + half * s),
                ],
                Tone::Ink,
            )?;
        }
        // Zeiger der eigenen Querneigung: Dreieck innen am Band
        let a = clampf(adv.bank, -64.0 * DEG, 64.0 * DEG);
        let (s, co) = (F32Ext::sin(a), F32Ext::cos(a));
        let (tip, base, half) = (r_in - 3.0 * u, r_in - 25.0 * u, 11.0 * u);
        let tone = if adv.stall_warning {
            Tone::Red
        } else {
            Tone::White
        };
        cv.triangle(
            [
                (c + tip * s, c - tip * co),
                (c + base * s + half * co, c - base * co + half * s),
                (c + base * s - half * co, c - base * co - half * s),
            ],
            tone,
        )?;
        if look.shading && tone == Tone::White {
            // Schattenseite: die untere Hälfte des Zeigers
            let lower = if s >= 0.0 { 1.0 } else { -1.0 };
            cv.triangle(
                [
                    (c + (tip - 5.0 * u) * s, c - (tip - 5.0 * u) * co),
                    (
                        c + (base + 1.5 * u) * s + lower * (half - 3.0 * u) * co,
                        c - (base + 1.5 * u) * co + lower * (half - 3.0 * u) * s,
                    ),
                    (c + (base + 1.5 * u) * s, c - (base + 1.5 * u) * co),
                ],
                Tone::Facet,
            )?;
        }
    }

    if !ok {
        // Kein Ersatzwert: nur sagen, was fehlt
        let caption = match adv.status {
            Status::NoData => "KEINE DATEN",
            Status::NotCircling => "KEIN KREISFLUG",
            Status::NoPolar => "POLARE FEHLT",
            _ => "SUCHE KERN",
        };
        let (cy, r) = (PLAN_Y * u + 18.0 * u, 60.0 * u);
        cv.arc(c, cy, r, (2.0 * u).max(0.8), 0.0, TAU, Tone::Dim)?;
        if adv.status == Status::Searching {
            let part = clampf(adv.confidence / CONFIDENCE_MIN, 0.0, 1.0);
            if part > 0.02 {
                cv.arc(c, cy, r, (2.6 * u).max(0.9), 0.0, part * TAU, Tone::White)?;
            }
        }
        if adv.status == Status::Searching && adv.stall_warning {
            // Die Warnung braucht keine Empfehlung: Sie steht an der Stelle des Fragezeichens
            let h = look.label.get_ascent() as f32;
            stall_flag(&mut cv, look.label, c, cy + 0.5 * h, u)?;
        } else {
            let h = look.main.get_ascent() as f32;
            text(cv.raw()?, look.main, "?", c, cy + 0.5 * h, Colors::Gray)?;
        }
        let d = cv.raw()?;
        text(d, look.label, caption, c, cy + r + 46.0 * u, Colors::Silver)?;
        return Ok(());
    }

    // Textzeilen von unten her festlegen; die Draufsicht endet darüber
    let main_y = 436.0 * u;
    let caption_y = main_y - look.main.get_ascent() as f32 - 10.0 * u;
    let label_y = LABEL_Y * u;
    let value_y = label_y + look.value.get_ascent() as f32 + 6.0 * u;
    cv.h = full_h.min((label_y - look.label.get_ascent() as f32 - 4.0 * u) as i32);

    // Draufsicht, Nase oben: eigener Kreis, Zielkreis um den Kern, Pfeil dorthin
    let (cy, r) = (PLAN_Y * u, PLAN_R * u);
    let scale = r / adv.radius.max(1.0);
    let k = if adv.r_known {
        clampf(adv.shift_m * scale, 24.0 * u, 0.72 * r)
    } else {
        0.55 * r
    };
    let (sb, cb) = (
        F32Ext::sin(adv.shift_bearing),
        F32Ext::cos(adv.shift_bearing),
    );
    let has_shift = adv.has_shift && k.is_finite() && sb.is_finite();
    let k = if has_shift { k } else { 0.0 };
    let (kx, ky) = if has_shift {
        (c + k * sb, cy - k * cb)
    } else {
        (c, cy)
    };
    cv.arc(c, cy, r, (1.4 * u).max(0.7), 0.0, TAU, Tone::Own)?;
    if has_shift {
        let ratio = if adv.r_known {
            clampf(tan(adv.bank.abs()) / tan(adv.bank_opt).max(0.1), 0.78, 1.25)
        } else {
            1.0
        };
        if look.shading {
            // weicher Hof unter dem Zielkreis
            cv.arc(kx, ky, r * ratio, (3.6 * u).max(1.6), 0.0, TAU, Tone::Glow)?;
        }
        cv.arc(
            kx,
            ky,
            r * ratio,
            (1.9 * u).max(0.8),
            0.0,
            TAU,
            Tone::Target,
        )?;
    }
    glider(&mut cv, c - side * r, cy, u, look.shading)?;
    if has_shift {
        arrow(&mut cv, (c, cy), (kx, ky), u, adv.shift_now, look.shading)?;
    } else {
        // Kreis sitzt: Zielmarke in der Mitte
        cv.arc(c, cy, 11.0 * u, (1.5 * u).max(0.7), 0.0, TAU, Tone::Target)?;
        cv.disc(c, cy, 4.5 * u, Tone::White)?;
    }
    cv.h = full_h;

    // Hauptzahl: Verlagerung in Metern
    let mut buf = [0u8; 8];
    let shift_rounded = ((clampf(adv.shift_m, 0.0, 9995.0) / 5.0 + 0.5) as i32) * 5;
    let (prefix, color) = if adv.r_known {
        (None, Colors::White)
    } else {
        (Some(b'~'), Colors::Gray)
    };
    let s = fmt_num(&mut buf, shift_rounded, false, prefix);
    let right = text(cv.raw()?, look.main, s, c - 8.0 * u, main_y, color)?;
    if adv.r_known && has_shift {
        // Tendenz des Abstands links neben der Zahl
        let left = 2.0 * ((c - 8.0 * u) as i32) as f32 - right as f32;
        let ty = main_y - 0.5 * look.main.get_ascent() as f32;
        trend_mark(&mut cv, adv.trend, (left - 26.0 * u, ty), 9.0 * u, 1.6 * u)?;
    }
    look.label.render_aligned(
        "m",
        Point::new(right + (5.0 * u) as i32, main_y as i32),
        VerticalPosition::Baseline,
        HorizontalAlignment::Left,
        FontColor::Transparent(Colors::Silver),
        cv.raw()?,
    )?;
    // Die Hauptzahl heißt immer KERN. Warnung und Hinweis stehen als eigene Marke darüber,
    // zwischen NEIGUNG und VERLUST – sonst liest man „FAHRT 30 m“.
    text(
        cv.raw()?,
        look.label,
        "KERN",
        c,
        caption_y,
        Colors::DarkGray,
    )?;
    if adv.stall_warning {
        stall_flag(&mut cv, look.label, c, label_y, u)?;
    } else if adv.shift_now {
        text(
            cv.raw()?,
            look.label,
            "AUFRICHTEN",
            c,
            label_y,
            Colors::LimeGreen,
        )?;
    }

    // Nebenwerte: Soll-Querneigung links, Verlust rechts
    let (lx, rx) = (c - SIDE_X * u, c + SIDE_X * u);
    text(
        cv.raw()?,
        look.label,
        "NEIGUNG",
        lx,
        label_y,
        Colors::DarkGray,
    )?;
    text(
        cv.raw()?,
        look.label,
        "VERLUST",
        rx,
        label_y,
        Colors::DarkGray,
    )?;
    if adv.r_known {
        let s = fmt_num(&mut buf, adv.bank_opt_deg as i32, false, None);
        let right = text(cv.raw()?, look.value, s, lx, value_y, Colors::White)?;
        let top = value_y - look.value.get_ascent() as f32;
        let rd = (3.2 * u).max(1.8);
        cv.arc(
            right as f32 + rd + 2.0 * u,
            top + rd,
            rd,
            (1.1 * u).max(0.7),
            0.0,
            TAU,
            Tone::White,
        )?;
        let s = fmt_num(&mut buf, adv.loss_dm as i32, true, None);
        text(
            cv.raw()?,
            look.value,
            s,
            rx,
            value_y,
            level_color(adv.level),
        )?;
        let (sy, sr) = (value_y + 15.0 * u, (5.5 * u).max(3.0));
        level_mark(&mut cv, adv.level, rx, sy, sr, u)?;
    } else {
        text(cv.raw()?, look.value, "?", lx, value_y, Colors::Gray)?;
        text(cv.raw()?, look.value, "?", rx, value_y, Colors::Gray)?;
    }
    Ok(())
}

/// Warnung „FAHRT“ (zu langsam für diese Querneigung): rotes Feld mit schwarzer Schrift, mittig
/// auf der Grundlinie `y`. Die Breite kommt aus einem ersten Durchgang der Schrift.
fn stall_flag<D>(
    cv: &mut Canvas<D>,
    font: &FontRenderer,
    x: f32,
    y: f32,
    u: f32,
) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    let d = cv.raw()?;
    let right = text(d, font, "FAHRT", x, y, Colors::OrangeRed)?;
    let pad = (3.0 * u).max(2.0) as i32;
    let half = right - x as i32 + 2 * pad;
    let top = y as i32 - font.get_ascent() as i32 - pad;
    d.fill_solid(
        &Rectangle::new(
            Point::new(x as i32 - half, top),
            Size::new(2 * half as u32, (y as i32 + pad - top) as u32),
        ),
        Colors::OrangeRed,
    )?;
    text(d, font, "FAHRT", x, y, Colors::Black)?;
    Ok(())
}

/// Ampel zusätzlich als Form, lesbar ohne Farbensehen: Scheibe gut, Ring mäßig, Dreieck schlecht
fn level_mark<D>(
    cv: &mut Canvas<D>,
    level: Level,
    x: f32,
    y: f32,
    r: f32,
    u: f32,
) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    let tone = level_tone(level);
    match level {
        Level::Green => cv.disc(x, y, r, tone),
        Level::Yellow => cv.arc(x, y, r, (1.6 * u).max(0.8), 0.0, TAU, tone),
        Level::Red => cv.triangle(
            [
                (x, y - r * 1.1),
                (x + r * 1.2, y + r * 0.9),
                (x - r * 1.2, y + r * 0.9),
            ],
            tone,
        ),
        Level::Unknown => Ok(()),
    }
}

/// Tendenz des Kernabstands als Form: zwei Winkel, die aufeinander zeigen (der Kern kommt
/// näher) oder auseinander (er entfernt sich). Ohne Tendenz steht nichts da.
fn trend_mark<D>(
    cv: &mut Canvas<D>,
    trend: Trend,
    (x, y): (f32, f32),
    h: f32,
    u: f32,
) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    // `h` ist die halbe Höhe; Tiefe eines Winkels und halber Abstand der beiden Winkel
    let (d, g) = ((4.0 * u).max(3.0), (3.0 * u).max(2.0));
    // Lage der Spitze und der Schenkelenden, von der Mitte aus
    let (apex, ends) = match trend {
        Trend::Steady => return Ok(()),
        Trend::Closer => (g, g + d),
        Trend::Farther => (g + d, g),
    };
    let hw = (0.9 * u).max(0.75);
    for sgn in [-1.0f32, 1.0] {
        for dy in [-h, h] {
            cv.line(x + sgn * apex, y, x + sgn * ends, y + dy, hw, Tone::White)?;
        }
    }
    Ok(())
}

/// Kernpfeil: gefüllt in der Larus-Pfeilfarbe, weißer Rand, schwarzer Saum gegen die Kreise
fn arrow<D>(
    cv: &mut Canvas<D>,
    from: (f32, f32),
    to: (f32, f32),
    u: f32,
    now: bool,
    shading: bool,
) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let len = sqrt(dx * dx + dy * dy);
    if !len.is_finite() || len < 1.0 {
        return Ok(());
    }
    let (ex, ey) = (dx / len, dy / len);
    let (head, half, shaft) = ((19.0 * u).min(0.8 * len), 10.5 * u, 3.4 * u);
    let fill = if now { Tone::GreenFill } else { Tone::BlueFill };
    // Schichten: Saum, Rand, Füllung
    for (grow, tone) in [(2.6 * u, Tone::Black), (0.0, Tone::White), (-2.0 * u, fill)] {
        // Die Spitze ragt ein Stück über den Kern hinaus, damit sie ihn trifft
        let tip = (
            to.0 + ex * (4.0 * u + 1.6 * grow),
            to.1 + ey * (4.0 * u + 1.6 * grow),
        );
        let base = (to.0 - ex * (head + grow), to.1 - ey * (head + grow));
        let h = half + 1.2 * grow;
        let hw = (shaft + grow).max(0.6);
        if len > head + 2.0 {
            cv.line(from.0, from.1, base.0, base.1, hw, tone)?;
        }
        cv.triangle(
            [
                tip,
                (base.0 - ey * h, base.1 + ex * h),
                (base.0 + ey * h, base.1 - ex * h),
            ],
            tone,
        )?;
    }
    if shading {
        // Lichtseite: die dem Licht von links oben zugewandte Hälfte der Spitze ist heller
        let grow = -2.0 * u;
        let side = if ex - ey >= 0.0 { 1.0 } else { -1.0 };
        let tip = (
            to.0 + ex * (4.0 * u + 1.6 * grow),
            to.1 + ey * (4.0 * u + 1.6 * grow),
        );
        let base = (to.0 - ex * (head + grow), to.1 - ey * (head + grow));
        let h = side * (half + 1.2 * grow);
        let corner = (base.0 - ey * h, base.1 + ex * h);
        let light = if now {
            Tone::GreenLight
        } else {
            Tone::BlueLight
        };
        // Umlaufsinn je nach Seite, damit die Außennormalen stimmen
        let p = if side > 0.0 {
            [tip, corner, base]
        } else {
            [tip, base, corner]
        };
        cv.triangle(p, light)?;
    }
    Ok(())
}

/// Segelflugzeug von oben, Nase oben, mit schwarzem Saum
fn glider<D>(cv: &mut Canvas<D>, x: f32, y: f32, u: f32, shading: bool) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    let s = 1.15 * u;
    // (x0, y0, x1, y1, halbe Breite)
    const PARTS: [(f32, f32, f32, f32, f32); 5] = [
        (0.0, -11.0, 0.0, 2.0, 2.6),
        (0.0, 2.0, 0.0, 15.0, 1.3),
        (-23.0, -2.5, 23.0, -2.5, 1.4),
        (-9.0, -2.5, 9.0, -2.5, 2.3),
        (-7.0, 14.0, 7.0, 14.0, 1.3),
    ];
    // Mit Schattierung: Schattenkante rechts unten, die weiße Form rückt nach links oben
    let layers: &[(f32, f32, Tone)] = if shading {
        &[
            (2.4, 0.0, Tone::Black),
            (0.0, 0.0, Tone::Shadow),
            (-0.45, -0.55, Tone::White),
        ]
    } else {
        &[(2.4, 0.0, Tone::Black), (0.0, 0.0, Tone::White)]
    };
    for &(grow, off, tone) in layers {
        for (x0, y0, x1, y1, hw) in PARTS {
            cv.line(
                x + (x0 + off) * s,
                y + (y0 + off) * s,
                x + (x1 + off) * s,
                y + (y1 + off) * s,
                ((hw + grow) * s).max(0.7),
                tone,
            )?;
        }
    }
    Ok(())
}

// Maße der kompakten Fassung im Entwurfsmaß (Vario-Skala mit Halbmesser 240)
/// Halbmesser und halbe Breite des kleinen Neigungsbands
const COMPACT_BAND: (f32, f32) = (90.0, 7.0);
/// Mitte (über der Displaymitte) und Halbmesser der kleinen Draufsicht
const COMPACT_PLAN: (f32, f32) = (7.0, 33.0);
/// Abstand der beiden Zahlen von der Mitte und Grundlinie ihrer Beschriftung unter der Mitte
const COMPACT_SIDE: (f32, f32) = (50.0, 47.0);
/// Teilung des kleinen Bands: Sinus, Kosinus, Hauptstrich
const COMPACT_SCALE: [(f32, f32, bool); 5] = [
    (0.0, 1.0, true),
    (0.258_819, 0.965_926, false),
    (0.5, 0.866_025, true),
    (
        core::f32::consts::FRAC_1_SQRT_2,
        core::f32::consts::FRAC_1_SQRT_2,
        false,
    ),
    (0.866_025, 0.5, true),
];

/// Zeichnet die kompakte Fassung um `center`: kleines Neigungsband mit Soll-Zone in Ampelfarbe
/// (steht über beide Bandkanten hinaus, heller Strich = beste Querneigung) und Zeiger der
/// eigenen Querneigung innen, darin die Draufsicht mit Kernpfeil, darunter Soll-Querneigung
/// und Verlust. Nichts reicht weiter als 100 Einheiten von der Mitte.
///
/// Der Untergrund wird nicht gelöscht; `u` ist der Maßstab (1 = Vario-Skala mit Halbmesser 240).
pub fn draw_compact<D>(
    display: &mut D,
    adv: &Advice,
    look: &Look,
    center: Point,
    u: f32,
) -> Result<(), CoreError>
where
    D: DrawTarget<Color = Colors, Error = CoreError>,
{
    let mut cv = Canvas::new(display);
    let (cx, cy) = (center.x as f32, center.y as f32);
    let ok = adv.status == Status::Ok;
    let side = if adv.turn_right { 1.0 } else { -1.0 };
    let shading = look.shading;

    let (r_band, hw_band) = (COMPACT_BAND.0 * u, COMPACT_BAND.1 * u);
    let (r_in, r_out) = (r_band - hw_band, r_band + hw_band);
    let a_end = 65.0 * DEG;
    // Ohne Empfehlung tritt das Band zurück
    let base = if ok { 1.0 } else { 0.5 };
    let edge = -0.4 * hw_band;
    let rings = [
        (edge, if ok { Colors::Gainsboro } else { Colors::Gray }),
        (99.0, if ok { Colors::White } else { Colors::Silver }),
    ];
    cv.band(
        cx,
        cy,
        r_band,
        hw_band,
        -a_end,
        a_end,
        true,
        Some(if ok { Colors::White } else { Colors::Silver }),
        if shading { &rings } else { &[] },
        |_, cov, t| {
            let gain = if shading && t < edge { 0.72 } else { 1.0 };
            shade(Tone::White, cov * gain * base)
        },
    )?;

    // Soll-Zone: das Band selbst trägt die Ampelfarbe; sie steht über beide Kanten hinaus
    if ok && adv.r_known && adv.band_hi > adv.band_lo {
        if let Some(ramp) = level_ramp(adv.level) {
            let lo = clampf(adv.band_lo, 0.0, 63.0 * DEG);
            let hi = clampf(adv.band_hi, 0.0, 63.0 * DEG);
            let (a0, a1) = if adv.turn_right { (lo, hi) } else { (-hi, -lo) };
            let hw_zone = hw_band + (2.0 * u).max(1.0);
            cv.band(
                cx,
                cy,
                r_band,
                hw_zone,
                a0,
                a1,
                false,
                None,
                &[],
                |_, cov, t| {
                    if cov <= 0.5 {
                        None
                    } else if shading && t < -0.5 * hw_zone {
                        Some(ramp[3])
                    } else {
                        Some(ramp[2])
                    }
                },
            )?;
        }
    }

    // Teilung 0/15/30/45/60° nach beiden Seiten
    for sgn in [-1.0f32, 1.0] {
        for (sin, co, major) in COMPACT_SCALE {
            if sin == 0.0 && sgn < 0.0 {
                continue;
            }
            let s = sgn * sin;
            let from = if major { r_in + 1.0 } else { r_band };
            cv.line(
                cx + from * s,
                cy - from * co,
                cx + (r_out - 1.0) * s,
                cy - (r_out - 1.0) * co,
                (if major { 1.5 } else { 1.0 } * u).max(0.7),
                Tone::Ink,
            )?;
        }
    }

    let (py, pr) = (cy - COMPACT_PLAN.0 * u, COMPACT_PLAN.1 * u);
    if !ok {
        let caption = match adv.status {
            Status::NoData => "KEINE DATEN",
            Status::NotCircling => "KEIN KREISFLUG",
            Status::NoPolar => "POLARE FEHLT",
            _ => "SUCHE KERN",
        };
        cv.arc(cx, py, pr, (1.4 * u).max(0.7), 0.0, TAU, Tone::Dim)?;
        if adv.status == Status::Searching {
            let part = clampf(adv.confidence / CONFIDENCE_MIN, 0.0, 1.0);
            if part > 0.02 {
                cv.arc(cx, py, pr, (2.0 * u).max(0.9), 0.0, part * TAU, Tone::White)?;
            }
        }
        if adv.status == Status::Searching && adv.stall_warning {
            let h = look.label.get_ascent() as f32;
            stall_flag(&mut cv, look.label, cx, py + 0.5 * h, u)?;
        } else {
            let h = look.value.get_ascent() as f32;
            text(cv.raw()?, look.value, "?", cx, py + 0.5 * h, Colors::Gray)?;
        }
        let d = cv.raw()?;
        let y = cy + COMPACT_SIDE.1 * u + look.label.get_ascent() as f32;
        text(d, look.label, caption, cx, y, Colors::Silver)?;
        return Ok(());
    }

    // Beste Querneigung: heller Strich quer über die Zone. Zeiger der eigenen Querneigung innen.
    if adv.r_known {
        let a = side * clampf(adv.bank_opt, 0.0, 63.0 * DEG);
        let (s, co) = (F32Ext::sin(a), F32Ext::cos(a));
        let (from, to) = (r_in - 1.0 * u, r_out + 1.0 * u);
        cv.line(
            cx + from * s,
            cy - from * co,
            cx + to * s,
            cy - to * co,
            (1.3 * u).max(0.8),
            Tone::White,
        )?;
    }
    let a = clampf(adv.bank, -64.0 * DEG, 64.0 * DEG);
    let (s, co) = (F32Ext::sin(a), F32Ext::cos(a));
    let (tip, base, half) = (r_in - 2.0 * u, r_in - 19.0 * u, 9.0 * u);
    let tone = if adv.stall_warning {
        Tone::Red
    } else {
        Tone::White
    };
    cv.triangle(
        [
            (cx + tip * s, cy - tip * co),
            (cx + base * s + half * co, cy - base * co + half * s),
            (cx + base * s - half * co, cy - base * co - half * s),
        ],
        tone,
    )?;

    // Draufsicht, Nase oben: eigener Kreis, Zielkreis um den Kern, Pfeil dorthin.
    // Sie endet über der Beschriftung der Zahlen.
    let (lx, rx) = (cx - COMPACT_SIDE.0 * u, cx + COMPACT_SIDE.0 * u);
    let label_y = cy + COMPACT_SIDE.1 * u;
    let value_y = label_y + look.value.get_ascent() as f32 + 4.0 * u;
    let full_h = cv.h;
    cv.h = full_h.min((label_y - look.label.get_ascent() as f32 - (3.0 * u).max(2.0)) as i32);
    let us = 0.62 * u;
    let scale = pr / adv.radius.max(1.0);
    let k = if adv.r_known {
        clampf(adv.shift_m * scale, 15.0 * u, 0.72 * pr)
    } else {
        0.55 * pr
    };
    let (sb, cb) = (
        F32Ext::sin(adv.shift_bearing),
        F32Ext::cos(adv.shift_bearing),
    );
    let has_shift = adv.has_shift && k.is_finite() && sb.is_finite();
    cv.arc(cx, py, pr, (1.2 * u).max(0.7), 0.0, TAU, Tone::Own)?;
    let (kx, ky) = (cx + k * sb, py - k * cb);
    if has_shift {
        cv.arc(kx, ky, pr, (1.5 * u).max(0.8), 0.0, TAU, Tone::Target)?;
    }
    // Das Flugzeug liegt über beiden Kreisen, der Pfeil über allem
    glider(&mut cv, cx - side * pr, py, us, shading)?;
    if has_shift {
        arrow(&mut cv, (cx, py), (kx, ky), us, adv.shift_now, shading)?;
    } else {
        // Kreis sitzt: Zielmarke in der Mitte
        cv.arc(cx, py, 8.0 * u, (1.3 * u).max(0.7), 0.0, TAU, Tone::Target)?;
        cv.disc(cx, py, 3.5 * u, Tone::White)?;
    }

    cv.flush()?;
    cv.h = full_h;

    // Soll-Querneigung links, Verlust rechts
    let d = cv.raw()?;
    let soll_end = text(d, look.label, "SOLL", lx, label_y, Colors::DarkGray)?;
    let loss_end = text(d, look.label, "VERLUST", rx, label_y, Colors::DarkGray)?;
    if adv.r_known && has_shift {
        // Tendenz des Kernabstands: frei zwischen den beiden Beschriftungen
        let loss_start = 2.0 * (rx as i32) as f32 - loss_end as f32;
        let ty = label_y - 0.5 * look.label.get_ascent() as f32;
        let th = (0.5 * look.label.get_ascent() as f32 - 0.5).max(3.5);
        let tx = 0.5 * (soll_end as f32 + loss_start);
        trend_mark(&mut cv, adv.trend, (tx, ty), th, u)?;
    }
    if adv.r_known {
        let mut buf = [0u8; 8];
        let s = fmt_num(&mut buf, adv.bank_opt_deg as i32, false, None);
        let right = text(cv.raw()?, look.value, s, lx, value_y, Colors::White)?;
        let top = value_y - look.value.get_ascent() as f32;
        let rd = (3.2 * u).max(1.8);
        cv.arc(
            right as f32 + rd + 2.0 * u,
            top + rd,
            rd,
            (1.1 * u).max(0.7),
            0.0,
            TAU,
            Tone::White,
        )?;
        let soll_right = right as f32 + 2.0 * rd + 2.0 * u;
        let s = fmt_num(&mut buf, adv.loss_dm as i32, true, None);
        let color = level_color(adv.level);
        let right = text(cv.raw()?, look.value, s, rx, value_y, color)?;
        // Dieselbe Formmarke wie auf der eigenen Seite, frei zwischen den beiden Zahlen: mit
        // Abstand zu den Ziffern, damit der Ring nicht als Null gelesen wird
        let left = 2.0 * (rx as i32) as f32 - right as f32;
        let sr = (5.0 * u).max(3.5);
        let sy = value_y - 0.5 * look.value.get_ascent() as f32;
        level_mark(&mut cv, adv.level, 0.5 * (soll_right + left), sy, sr, u)?;
    } else {
        let d = cv.raw()?;
        text(d, look.value, "?", lx, value_y, Colors::Gray)?;
        text(d, look.value, "?", rx, value_y, Colors::Gray)?;
    }
    cv.flush()
}

use super::Ltdc;
use crate::{DISPLAY_HEIGHT, DISPLAY_WIDTH};
use core::{mem, ptr::addr_of_mut};

pub const AVAIL_PIXELS: usize = (DISPLAY_HEIGHT * DISPLAY_WIDTH) as usize;
pub type TBuffer = &'static mut [u8; AVAIL_PIXELS];

#[link_section = ".axisram.AXISRAM"]
pub static mut FRAME_BUFFER_1: [u8; AVAIL_PIXELS] = [0; AVAIL_PIXELS];

#[link_section = ".axisram.AXISRAM"]
pub static mut FRAME_BUFFER_2: [u8; AVAIL_PIXELS] = [0; AVAIL_PIXELS];

/// Two static buffers are used. One to supply the LCD and one to build up the next image. This
/// always takes place alternately.
pub struct FrameBuffer {
    // Rohzeiger statt zweier `&'static mut`: So halten wir selbst nie eine Referenz, die mit der
    // an den Aufrufer herausgegebenen aliasiert.
    foreground: *mut [u8; AVAIL_PIXELS],
    background: *mut [u8; AVAIL_PIXELS],
    ltdc: Ltdc,
}

// SAFETY: Die Zeiger verweisen auf zwei statische Puffer. Die Puffer sind `pub static mut` und
// `new`/`swap_buffers` sind sichere Funktionen: Einmaligkeit ist nur durch die Nutzung
// (`display.rs`, eine Instanz) gegeben, NICHT vom Typsystem erzwungen. Entspricht dem bisherigen
// `&'static mut`, das ebenfalls `Send` war.
unsafe impl Send for FrameBuffer {}

impl FrameBuffer {
    pub fn new(mut ltdc: Ltdc) -> Self {
        let foreground = addr_of_mut!(FRAME_BUFFER_1);
        let background = addr_of_mut!(FRAME_BUFFER_2);
        // `write_bytes` statt `&mut`-Zugriff: der Speicher liegt in .axisram (NOLOAD), ist also nicht
        // initialisiert.
        // SAFETY: `new` läuft einmalig in der Initialisierung, bevor LTDC oder andere Kontexte die
        // Puffer nutzen; es existiert keine weitere Referenz auf die beiden statischen Puffer.
        unsafe {
            core::ptr::write_bytes(foreground, 7, 1); // Black
            core::ptr::write_bytes(background, 7, 1); // Black
        }

        ltdc.init_layer(background as *const u8);
        FrameBuffer {
            foreground,
            background,
            ltdc,
        }
    }

    /// Swap foreground and background and return the reference to the current foreground. At the
    /// same time, the LTDC is informed to use the buffer for background.
    ///
    /// Der Aufrufer darf die zuvor erhaltene Referenz nach dem Aufruf nicht mehr verwenden
    /// (`display.rs` überschreibt sie unmittelbar).
    pub fn swap_buffers(&mut self) -> TBuffer {
        mem::swap(&mut self.foreground, &mut self.background);
        self.ltdc.set_frame_buffer(self.background as *const u8);

        // SAFETY: Der Zeiger stammt von einem der beiden statischen Puffer. Hier wird die einzige
        // Referenz auf den Vordergrundpuffer erzeugt. UNGEPRÜFT: `set_frame_buffer` übernimmt die
        // neue Adresse über SRCR.VBR erst in der Austastlücke und niemand wartet darauf; bis dahin
        // kann die LTDC noch den soeben herausgegebenen Puffer lesen (Bildtakt 50/100 ms).
        unsafe { &mut *self.foreground }
    }
}

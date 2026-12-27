use super::file_sys::{FileSys, FILE_SYS};
use crate::SW_VERSION;
use core::{mem::MaybeUninit, panic::PanicInfo, ptr::addr_of_mut};
use corelib::{tformat, CoreError, DateTime};
use defmt_rtt as _;
use embedded_sdmmc::{Mode, Volume, VolumeIdx};

#[repr(C)]
#[derive(Debug)]
pub struct ResetWatch {
    signature: u32,
    date_time: DateTime,
    signature2: u32,
}

const SIGNATURE: u32 = 0x09d2_889f;
const SIGNATURE2: u32 = 0x1234_5678;

#[link_section = ".ccmram.BUFFERS"]
// SAFETY: `MaybeUninit<T>` ist auch uninitialisiert gültig.
static mut RESET_WATCH: MaybeUninit<ResetWatch> = unsafe { MaybeUninit::uninit().assume_init() };

impl ResetWatch {
    #[allow(clippy::new_ret_no_self)]
    pub fn new() {
        // SAFETY: The signature ensures that we are either dealing with an initialised data
        // structure or are initialising it.
        unsafe {
            let reset_watch = core::mem::transmute::<
                *mut MaybeUninit<ResetWatch>,
                &'static mut ResetWatch,
            >(addr_of_mut!(RESET_WATCH));

            if (reset_watch.signature == SIGNATURE) && (reset_watch.signature2 == SIGNATURE2) {
                let s =
                    tformat!(50, "Reset - Firmware {}", SW_VERSION.as_string().as_str()).unwrap();
                let _ = write_panic_msg(s.as_bytes());
            } else {
                reset_watch.signature = SIGNATURE;
                reset_watch.date_time = DateTime::new();
                reset_watch.signature2 = SIGNATURE2;
            }
        }
    }

    pub fn init() -> Option<&'static mut Self> {
        // SAFETY: The signature ensures that we are either dealing with an initialised data
        // structure or are initialising it.
        unsafe {
            let reset_watch = core::mem::transmute::<
                *mut MaybeUninit<ResetWatch>,
                &'static mut ResetWatch,
            >(addr_of_mut!(RESET_WATCH));

            if (reset_watch.signature == SIGNATURE) && (reset_watch.signature2 == SIGNATURE2) {
                Some(reset_watch)
            } else {
                None
            }
        }
    }

    pub fn date_time(&mut self) -> &mut DateTime {
        &mut self.date_time
    }
}

fn write_panic_msg(msg: &[u8]) -> Result<(), CoreError> {
    FILE_SYS.lock_during_use(|opt_fs| {
        let Some(fs) = opt_fs else {
            return Err(CoreError::SdCard);
        };
        // Datei, Ordner und Datenträger auch nach einem Fehler schließen. Sonst bleibt der
        // Datenträger belegt, und die Suche nach einem Update auf der Karte schlägt fehl.
        let volume = fs
            .vol_mgr()
            .open_volume(VolumeIdx(0))
            .map_err(|_| CoreError::SdCard)?;
        let result = append_to_log(fs, volume, msg);
        let closed = fs.vol_mgr().close_volume(volume);
        result.and(closed.map_err(|_| CoreError::SdCard))
    })
}

fn append_to_log(fs: &mut FileSys, volume: Volume, msg: &[u8]) -> Result<(), CoreError> {
    let root_dir = fs
        .vol_mgr()
        .open_root_dir(volume)
        .map_err(|_| CoreError::SdCard)?;
    let file = fs
        .vol_mgr()
        .open_file_in_dir(root_dir, "PANIC.LOG", Mode::ReadWriteCreateOrAppend);
    let result = match file {
        Ok(file) => {
            let dt = if let Some(rw) = ResetWatch::init() {
                rw.date_time().to_bytes()
            } else {
                DateTime::new().to_bytes()
            };
            let written = [&dt[..], b" ", msg, b"\n"]
                .iter()
                .try_for_each(|part| fs.vol_mgr().write(file, part).map(|_| ()));
            let closed = fs.vol_mgr().close_file(file);
            written.and(closed).map_err(|_| CoreError::SdCard)
        }
        Err(_) => Err(CoreError::SdCard),
    };
    let closed = fs.vol_mgr().close_dir(root_dir);
    result.and(closed.map_err(|_| CoreError::SdCard))
}

/// Kürzt einen langen Quellpfad von vorn, damit Datei und Zeile in die Meldung passen.
fn short_path(p: &str) -> &str {
    const MAX: usize = 120;
    if p.len() <= MAX {
        return p;
    }
    let mut i = p.len() - MAX;
    while !p.is_char_boundary(i) {
        i += 1;
    }
    &p[i..]
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable(); // Please not interrupts any more, we will reset device anyway

    let msg = if let Some(location) = info.location() {
        tformat!(
            200,
            "Panic in '{}' line {}",
            short_path(location.file()),
            location.line()
        )
    } else {
        tformat!(200, "Panic without location info")
    };

    // Kein unwrap im Panic-Handler: eine zu lange Meldung würde sonst erneut paniken.
    match msg {
        Ok(m) => {
            let _ = write_panic_msg(m.as_bytes());
        }
        Err(_) => {
            let _ = write_panic_msg(b"Panic (message too long)");
        }
    }

    loop {}
}

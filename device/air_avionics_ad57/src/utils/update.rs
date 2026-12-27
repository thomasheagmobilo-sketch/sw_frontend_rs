use core::str;
use corelib::{stm32_crc, MetaDataV1, SwVersion, VersionCheck, SIZE_METADATA_V1};
use embedded_sdmmc::{Directory, File, Mode, ShortFileName, VolumeIdx};
use embedded_storage::nor_flash::NorFlash;
use heapless::{String, Vec};
use stm32f4xx_hal::flash::{FlashExt, LockedFlash};

use crate::{driver::*, HW_VERSION};

use super::SW_VERSION;

pub fn update_available() -> Option<SwVersion> {
    FILE_SYS.lock_during_use(|opt_fs| match opt_fs {
        Some(fs) => update_available_private(fs),
        None => None,
    })
}

fn update_available_private(fs: &mut FileSys) -> Option<SwVersion> {
    // open filesystem
    let volume = fs.vol_mgr().open_volume(VolumeIdx(0)).ok()?;
    // Auch nach einem Fehler alles wieder schließen: sonst bleibt der Datenträger belegt und
    // PANIC.LOG lässt sich bis zum Neustart nicht mehr schreiben.
    let result = match fs.vol_mgr().open_root_dir(volume) {
        Ok(root_dir) => {
            let result = search_update(fs, root_dir);
            let _ = fs.vol_mgr().close_dir(root_dir);
            result
        }
        Err(_) => None,
    };
    let _ = fs.vol_mgr().close_volume(volume);
    result
}

fn search_update(fs: &mut FileSys, root_dir: Directory) -> Option<SwVersion> {
    // read root directory, look after *.bin files
    let mut files = Vec::<ShortFileName, 20>::new();
    fs.vol_mgr()
        .iterate_dir(root_dir, |entry| {
            if entry.name.extension() == [66, 73, 78] && // BIN
                entry.size > SIZE_METADATA_V1 as u32
            {
                let _ = files.push(entry.name.clone());
            }
        })
        .ok()?;

    // check the *.bin files if there is something interesting there
    let mut check = VersionCheck::new(HW_VERSION, SW_VERSION);
    let mut buffer = [0_u8; SIZE_METADATA_V1];
    for name in files {
        let mut fname = String::<12>::new();
        // Dateinamen der SD-Karte sind nicht zwingend gültiges UTF-8: solche Einträge überspringen.
        let Ok(base) = str::from_utf8(name.base_name()) else {
            continue;
        };
        let _ = fname.push_str(base);
        let _ = fname.push('.');
        // Dateinamen der SD-Karte sind nicht zwingend gültiges UTF-8: solche Einträge überspringen.
        let Ok(ext) = str::from_utf8(name.extension()) else {
            continue;
        };
        let _ = fname.push_str(ext);

        // Eine unlesbare Datei darf die Suche in den übrigen nicht beenden
        let Ok(file) =
            fs.vol_mgr()
                .open_file_in_dir(root_dir, fname.as_str(), Mode::ReadOnly)
        else {
            continue;
        };
        let num_read = fs.vol_mgr().read(file, &mut buffer);
        if num_read.is_ok_and(|n| n == SIZE_METADATA_V1) {
            check.analyse(fname.as_str(), &buffer)
        }
        let _ = fs.vol_mgr().close_file(file);
    }

    let image_name = check.new_image_name()?;
    // a new image file was found
    let image_file = fs
        .vol_mgr()
        .open_file_in_dir(root_dir, image_name.as_str(), Mode::ReadOnly)
        .ok()?;
    let copied = copy_to_flash(fs, image_file);
    let _ = fs.vol_mgr().close_file(image_file);
    copied?;

    // Check crc
    let meta_data = meta_data();
    // SAFETY: Bereich STORAGE..STORAGE+512 KiB liegt innerhalb des Flash laut memory.x, 4-Byte-
    // ausgerichtet, nur lesend, jedes Bitmuster ist gültiges u32.
    let upper_flash_u32 = unsafe { &*core::ptr::with_exposed_provenance::<[u32; 0x2_0000]>(STORAGE) };
    // Metadaten stammen aus dem Flash und sind bis zur CRC-Prüfung unbestätigt: keine
    // ungeprüfte Arithmetik / kein Slice-Panic bei beschädigtem Image.
    let new_app_start_idx = (meta_data.new_app as usize).checked_sub(STORAGE)?;
    let new_app_end_idx = new_app_start_idx.checked_add(meta_data.new_app_len as usize)?;
    if new_app_end_idx / 4 < 3 || new_app_end_idx / 4 > upper_flash_u32.len() {
        return None;
    }

    // Check magic number
    if meta_data.magic != 0x1c80_73ab_2085_3579 {
        return None; // We should never come here
    }

    // Check CRC of uploaded data
    let crc = stm32_crc(&upper_flash_u32[3..new_app_end_idx / 4]);
    if crc != meta_data.crc {
        return None; // We should never come here;
    }
    Some(check.new_sw_version())
}

/// Bild von der SD-Karte in den oberen Flash-Bereich schreiben
fn copy_to_flash(fs: &mut FileSys, image_file: File) -> Option<()> {
    // SAFETY: FLASH wird sonst nirgends im Crate benutzt (grep) und update_available() läuft
    // nur aus dem Idle-Task; Peripherals::steal ist hier also exklusiv für FLASH.
    let dp = unsafe { stm32f4xx_hal::pac::Peripherals::steal() };
    let mut flash = LockedFlash::new(dp.FLASH);
    let mut unlocked_flash = flash.unlocked();

    let image_size = fs.vol_mgr().file_length(image_file).ok()?;

    let flash_offset = (STORAGE - BEGIN_FLASH) as u32;

    // Zu große Bilder vor dem Löschen ablehnen; Löschfehler nicht als Panic
    if image_size > corelib::MAX_FW_IMAGE_SIZE {
        return None;
    }
    NorFlash::erase(&mut unlocked_flash, flash_offset, flash_offset + image_size).ok()?;

    // write image file to flash memory
    corelib::copy_image(
        |buffer| fs.vol_mgr().read(image_file, buffer).ok(),
        |offset, bytes| {
            NorFlash::write(&mut unlocked_flash, flash_offset + offset, bytes).ok()
        },
    ).map(|_| ())
}

pub fn install_and_restart() {
    let meta_data = meta_data();
    // Magic number verified, CRC checked – so that’s confirmed and all right
    // SAFETY: UNGEPRÜFT – Magic-Nummer und CRC werden vorher in upper_flash_has_fw_image geprüft,
    // die Adresse copy_func selbst wird weder gegen den Flash-Bereich noch auf das Thumb-Bit
    // geprüft.
    let func = unsafe { core::mem::transmute::<u32, fn()>(meta_data.copy_func) };
    func();

    #[allow(clippy::empty_loop)]
    loop {} // We should never come here;
}

const STORAGE: usize = 0x0808_0000;
const BEGIN_FLASH: usize = 0x0800_0000;

fn meta_data() -> &'static MetaDataV1 {
    // SAFETY: STORAGE liegt im Flash, 8-Byte-ausgerichtet; MetaDataV1 besteht nur aus
    // Ganzzahlen/u8-Arrays (jedes Bitmuster gültig), Flash ist nur lesbar und lebt 'static.
    unsafe { &*core::ptr::with_exposed_provenance::<MetaDataV1>(STORAGE) }
}

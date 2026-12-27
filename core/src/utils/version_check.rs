pub use super::{HwVersion, MetaDataV1, SwVersion, SIZE_METADATA_V1};

use heapless::String;

#[derive(Clone)]
struct ImageInfo {
    file_name: String<12>,
    sw_version: SwVersion,
}

impl ImageInfo {
    pub const fn new() -> Self {
        ImageInfo {
            file_name: String::new(),
            sw_version: SwVersion {
                version: [0, 0, 0, 0],
            },
        }
    }

    pub fn file_name(&self) -> &String<12> {
        &self.file_name
    }

    pub fn set_file_name(&mut self, file_name: &str) {
        self.file_name = String::<12>::new();
        let _ = self.file_name.push_str(file_name);
    }

    pub fn sw_version(&self) -> SwVersion {
        self.sw_version
    }

    pub fn set_sw_version(&mut self, sw_version: SwVersion) {
        self.sw_version = sw_version;
    }
}

#[derive(Clone)]
pub struct VersionCheck {
    image_info: ImageInfo,
    hw_version: HwVersion,
}

impl VersionCheck {
    pub fn new(hw_version: HwVersion, sw_version: SwVersion) -> Self {
        let mut image_info = ImageInfo::new();
        image_info.set_sw_version(sw_version);
        VersionCheck {
            image_info,
            hw_version,
        }
    }

    pub fn new_image_name(&self) -> Option<&String<12>> {
        if self.image_info.file_name().is_empty() {
            None
        } else {
            Some(self.image_info.file_name())
        }
    }

    pub fn new_sw_version(&self) -> SwVersion {
        self.image_info.sw_version
    }

    pub fn analyse(&mut self, file_name: &str, meta_data: &[u8; SIZE_METADATA_V1]) {
        // we have to gnerate struct MetaDataV1 from binary stream, we check magic no so unsafe is ok
        // SAFETY: `meta_data` ist ein Array mit genau SIZE_METADATA_V1 Bytes, also passt die Größe.
        // `read_unaligned` verlangt keine Ausrichtung (das Byte-Array hat Ausrichtung 1,
        // MetaDataV1 braucht 8). Die Felder sind Ganzzahlen bzw. Strukturen daraus; die
        // Gültigkeit der Inhalte wird unten über Magic-Nummer und Versionen geprüft.
        let meta_data: MetaDataV1 =
            unsafe { core::ptr::read_unaligned(meta_data.as_ptr().cast::<MetaDataV1>()) };
        if meta_data.magic != 0x1c80_73ab_2085_3579 {
            return;
        }
        if meta_data.meta_version != 1 {
            return;
        }
        if !meta_data.hw_version.is_compatible(&self.hw_version) {
            return;
        }
        if meta_data.sw_version <= self.image_info.sw_version() {
            return;
        }
        self.image_info.set_file_name(file_name);
        self.image_info.set_sw_version(meta_data.sw_version);
    }
}

/// Kopiert ein Firmwarebild blockweise von der Speicherkarte in den Flash
///
/// `read` füllt den Puffer und liefert die Zahl der gelesenen Bytes (0 = Dateiende), `write`
/// schreibt an die Stelle relativ zum Bildanfang. Der Flash nimmt nur ganze Blöcke, der letzte wird
/// deshalb mit 0xff (gelöscht) aufgefüllt. Liefert die Bildgröße, None bei Lese- oder Schreibfehler.
pub fn copy_image(
    mut read: impl FnMut(&mut [u8]) -> Option<usize>,
    mut write: impl FnMut(u32, &[u8]) -> Option<()>,
) -> Option<u32> {
    let mut buffer = [0_u8; 512];
    let mut offset = 0_u32;
    loop {
        let len = read(&mut buffer)?;
        if len == 0 {
            return Some(offset);
        }
        buffer.get_mut(len..)?.fill(0xff);
        write(offset, &buffer)?;
        offset += len as u32;
    }
}

#[cfg(test)]
mod tests {
    use super::{HwVersion, MetaDataV1, SwVersion, VersionCheck};
    const HW_VERSION: HwVersion = HwVersion::from_bytes([1, 3, 1, 0]);
    const SW_VERSION: SwVersion = SwVersion {
        version: [0, 0, 0, 0],
    };

    #[test]
    fn check_magic() {
        let mut meta_data = MetaDataV1::default();
        meta_data.magic = 0;
        meta_data.hw_version = HW_VERSION;
        meta_data.sw_version = SwVersion::from_bytes([1, 0, 0, 1]);

        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name(), None);
    }

    #[test]
    fn check_meta_version() {
        let mut meta_data = MetaDataV1::default();
        meta_data.meta_version = 0;
        meta_data.hw_version = HW_VERSION;
        meta_data.sw_version = SwVersion::from_bytes([1, 0, 0, 1]);

        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name(), None);
    }

    #[test]
    fn check_hw_version() {
        let mut meta_data = MetaDataV1::default();

        meta_data.hw_version = HwVersion::from_bytes([1, 3, 2, 0]);
        meta_data.sw_version = SwVersion::from_bytes([1, 0, 0, 1]);
        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name(), None);

        meta_data.hw_version = HwVersion::from_bytes([1, 3, 1, 1]);
        meta_data.sw_version = SwVersion::from_bytes([1, 0, 0, 1]);
        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test1.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name().unwrap(), "test1.bin");

        meta_data.hw_version = HW_VERSION;
        meta_data.sw_version = SwVersion::from_bytes([1, 0, 0, 2]);
        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test2.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name().unwrap(), "test2.bin");
    }

    #[test]
    fn check_sw_version() {
        let mut meta_data = MetaDataV1::default();

        meta_data.hw_version = HW_VERSION;
        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name(), None);

        meta_data.hw_version = HW_VERSION;
        meta_data.sw_version = SwVersion::from_bytes([1, 0, 0, 1]);
        let mut ulc = VersionCheck::new(HW_VERSION, SW_VERSION);
        ulc.analyse("test1.bin", meta_data.to_bytes());
        assert_eq!(ulc.new_image_name().unwrap(), "test1.bin");
    }
}

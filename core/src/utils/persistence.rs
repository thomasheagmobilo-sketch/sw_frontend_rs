use eeprom::ADR_USER_PROFILE;
use heapless::spsc::{Consumer, Producer, Queue};
use num::clamp;

use crate::{eeprom::PAGE_SIZE, CoreError, PersistenceId, Variant};

#[cfg(feature = "eeprom_size_8192")]
pub mod eeprom {
    // size of eeprom
    pub const SIZE: u32 = 8192;
    // size of a page
    pub const PAGE_SIZE: u32 = 32;

    // Fixed Address Storage

    // address, where magic number is stored 8 bytes
    pub const ADR_IDENTIFICATION_BLOCK: u32 = 0;
    // address, where active user profile is stored
    pub const ADR_USER_PROFILE: u32 = 8;
    // address, where reset reason is stored
    pub const ADR_RESET_REASON: u32 = 9;
    //...

    // start adress of data allocation table
    pub const ADR_DAT: u32 = 32;
    // len of DAT in bytes
    pub const DAT_LEN: u32 = SIZE / 8 / 4;
    // start address of stored data
    pub const ADR_DATA_STORAGE: u32 = ADR_DAT + DAT_LEN;
    // maximum of possible items to store in eeprom
    pub const MAX_ITEM_COUNT: u32 = (SIZE - ADR_DATA_STORAGE) / 4;
    // magic number to identify, if eeprom is initialized
    pub const MAGIC: [u8; 8] = [0x1e, 0xf9, 0xb4, 0xaf, 0x22, 0xe1, 0xe5, 0xeb];
}

pub enum EepromTopic {
    ConfigValues,
}

pub const MAX_USER_VALUES: u32 = 256;

/// Anzahl der Versuche beim Schreiben/Löschen im EEPROM, bevor der Fehler verworfen wird
pub const EEPROM_TRIES: u8 = 3;

const MAX_PERSISTENCE_ITEMS: usize = 20;
pub type QPersistenceItems = Queue<PersistenceItem, MAX_PERSISTENCE_ITEMS>;
pub type PPersistenceItems = Producer<'static, PersistenceItem, MAX_PERSISTENCE_ITEMS>;
pub type CPersistenceItems = Consumer<'static, PersistenceItem, MAX_PERSISTENCE_ITEMS>;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct PersistenceItem {
    pub id: PersistenceId,
    pub data: [u8; 4],
}

impl PersistenceItem {
    pub fn do_not_store() -> Self {
        PersistenceItem {
            id: PersistenceId::DoNotStore,
            data: [0, 0, 0, 0],
        }
    }

    pub fn from_array_4u8(id: PersistenceId, data: [u8; 4]) -> Self {
        PersistenceItem { id, data }
    }

    pub fn from_bool(id: PersistenceId, value: bool) -> Self {
        let data: u32 = if value { 1 } else { 0 };
        PersistenceItem {
            id,
            data: data.to_le_bytes(),
        }
    }

    pub fn from_i8(id: PersistenceId, value: i8) -> Self {
        PersistenceItem {
            id,
            data: (value as i32).to_le_bytes(),
        }
    }

    pub fn from_i32(id: PersistenceId, value: i32) -> Self {
        PersistenceItem {
            id,
            data: value.to_le_bytes(),
        }
    }

    /// Endmarke nach dem Laden aller Einstellungen, siehe `IdleEvent::RestoreEepromItems`
    pub fn loaded(number: u8) -> Self {
        Self::from_u8(PersistenceId::LastItem, number)
    }

    pub fn from_u8(id: PersistenceId, value: u8) -> Self {
        PersistenceItem {
            id,
            data: (value as u32).to_le_bytes(),
        }
    }

    pub fn from_u16(id: PersistenceId, value: u16) -> Self {
        PersistenceItem {
            id,
            data: (value as u32).to_le_bytes(),
        }
    }

    pub fn from_u32(id: PersistenceId, value: u32) -> Self {
        PersistenceItem {
            id,
            data: value.to_le_bytes(),
        }
    }

    pub fn from_f32(id: PersistenceId, value: f32) -> Self {
        PersistenceItem {
            id,
            data: value.to_le_bytes(),
        }
    }

    pub fn from_variant(id: PersistenceId, variant: Variant) -> Self {
        match variant {
            Variant::Bool(bool) => Self::from_bool(id, bool),
            Variant::I8(i8) => Self::from_i8(id, i8),
            Variant::I32(i32) => Self::from_i32(id, i32),
            Variant::F32(f32) => Self::from_f32(id, f32),
            Variant::U8(u8) => Self::from_u8(id, u8),
            Variant::U32(u32) => Self::from_u32(id, u32),

            Variant::Date(date) => Self::from_array_4u8(id, date.as_array_4u8()),
            Variant::Mass(mass) => Self::from_f32(id, mass.to_kg()),
            Variant::Pressure(pressure) => Self::from_f32(id, pressure.to_hpa()),
            Variant::Speed(speed) => Self::from_f32(id, speed.to_m_s()),
        }
    }

    pub fn to_4u8(&self) -> [u8; 4] {
        self.data
    }

    pub fn to_bool(&self) -> bool {
        i32::from_le_bytes(self.data) == 1
    }

    pub fn to_i8(&self) -> i8 {
        i32::from_le_bytes(self.data) as i8
    }

    pub fn to_i32(&self) -> i32 {
        i32::from_le_bytes(self.data)
    }

    pub fn to_u8(&self) -> u8 {
        i32::from_le_bytes(self.data) as u8
    }

    pub fn to_u16(&self) -> u16 {
        i32::from_le_bytes(self.data) as u16
    }

    pub fn to_u32(&self) -> u32 {
        u32::from_le_bytes(self.data)
    }

    pub fn to_f32(&self) -> Result<f32, CoreError> {
        let result = f32::from_le_bytes(self.data);
        if result.is_normal() || result == 0.0 {
            Ok(result)
        } else {
            Err(CoreError::ConversionError)
        }
    }
}

pub trait EepromTrait {
    /// Write a single byte in an address.
    ///
    /// After writing a byte, the EEPROM enters an internally-timed write cycle
    /// to the nonvolatile memory.
    /// During this time all inputs are disabled and the EEPROM will not
    /// respond until the write is complete.
    fn write_byte(&mut self, address: u32, data: u8) -> Result<(), CoreError>;

    /// Write up to a page starting in an address.
    ///
    /// The maximum amount of data that can be written depends on the page
    /// size of the device and its overall capacity. If too much data is passed,
    /// the error `Error::TooMuchData` will be returned.
    ///
    /// After writing a byte, the EEPROM enters an internally-timed write cycle
    /// to the nonvolatile memory.
    /// During this time all inputs are disabled and the EEPROM will not
    /// respond until the write is complete.
    fn write_page(&mut self, address: u32, data: &[u8]) -> Result<(), CoreError>;

    /// Read a single byte from an address.
    fn read_byte(&mut self, address: u32) -> Result<u8, CoreError>;

    /// Read starting in an address as many bytes as necessary to fill the data array provided.
    fn read_data(&mut self, address: u32, data: &mut [u8]) -> Result<(), CoreError>;

    /// Wie `read_data`, aber bis zu `EEPROM_TRIES` Versuche
    fn read_data_retry(&mut self, address: u32, data: &mut [u8]) -> Result<(), CoreError> {
        let mut result = Ok(());
        for _ in 0..EEPROM_TRIES {
            result = self.read_data(address, data);
            if result.is_ok() {
                break;
            }
        }
        result
    }

    /// Wie `read_byte`, aber bis zu `EEPROM_TRIES` Versuche
    fn read_byte_retry(&mut self, address: u32) -> Result<u8, CoreError> {
        let mut data = [0_u8; 1];
        self.read_data_retry(address, &mut data)?;
        Ok(data[0])
    }

    /// Wie `write_page`, aber bis zu `EEPROM_TRIES` Versuche
    fn write_page_retry(&mut self, address: u32, data: &[u8]) -> Result<(), CoreError> {
        let mut result = Ok(());
        for _ in 0..EEPROM_TRIES {
            result = self.write_page(address, data);
            if result.is_ok() {
                break;
            }
        }
        result
    }

    /// Clears the dat (data allocation table) and other data
    fn clear_all_data(&mut self) -> Result<(), CoreError> {
        let mut address = eeprom::ADR_DAT;
        let data = [0_u8; 8];
        while address < (eeprom::ADR_DAT + eeprom::DAT_LEN) {
            self.write_page(address, &data)?;
            address += 8;
        }
        self.write_byte(ADR_USER_PROFILE, 0)
    }

    /// check magic number, if not ok, eeprom will be deleted
    fn check_magic(&mut self) -> Result<(), CoreError> {
        // Mehrfach lesen: Eine einzelne Störung auf der Leitung darf nicht alles löschen.
        let mut magic = [0_u8; 8];
        for _ in 0..EEPROM_TRIES {
            self.read_data(eeprom::ADR_IDENTIFICATION_BLOCK, &mut magic)?;
            if magic == eeprom::MAGIC {
                break;
            }
        }
        if magic != eeprom::MAGIC {
            // Erst löschen, dann die Kennung schreiben: Bricht der Vorgang ab (Stromausfall),
            // bleibt die Kennung ungültig und beim nächsten Start wird erneut gelöscht.
            self.clear_all_data()?;
            self.write_page(eeprom::ADR_IDENTIFICATION_BLOCK, &eeprom::MAGIC)?;
        }
        Ok(())
    }
}

pub struct Eeprom<S>
where
    S: EepromTrait,
{
    user_profile: u8,
    eeprom: S,
    is_unique: fn(PersistenceId) -> bool,
}

/// Store configuration data in an EEPROM
///
/// The storage of configuration and other data, which should bridge a power failure, is done in an
/// EEPROM, which is connected via an i2c interface.  Conceptually, the memory area is divided into
/// three areas:
///
/// - Identification of the initialization with a signature (Identification Block).
/// - Table of contents (data allocation table)
/// - Data storage
///
/// The data are divided into four-byte blocks in the data store. They are addressed with Ids,
/// where each Id addresses one such block. Each ID is assigned to a bit in the table of contents.
///
/// When a block is written, the block is written first and then the corresponding bit in the
/// table of contents (a power failure in between leaves the entry "not stored"). When reading,
/// it is first checked whether the corresponding ID is stored. If this is not the case, an error message is issued, otherwise
/// the block is returned.
///
/// Another function is the possibility to define topic areas and to assign them to Id areas.
/// An iterator makes it possible to search out all stored data of such a topic area. This can be
/// useful to load all initialization data, log eventc, etc..
///
/// Summarizing features of the solution:
/// - Individual data is stored one by one
/// - When changes are made, only these are written to the EEPROM
/// - The solution is extensible and version independent - new data points can always be added
///   without losing the old data
/// - The solution is independent of a specific EEPROM type.
/// - At the moment it is limited to data up to 4 bytes, but can be extended to data with more
///   blocks, if needed.
/// - The blocks of this structure are well suited to be transported via queues.
/// - The data to be stored must be defined individually
///
#[allow(dead_code)]
impl<S> Eeprom<S>
where
    S: EepromTrait,
{
    /// Create a Persistence Instance
    pub fn new(mut eeprom: S, is_unique: fn(PersistenceId) -> bool) -> Result<Self, CoreError> {
        eeprom.check_magic()?;

        let user_profile = eeprom.read_byte_retry(ADR_USER_PROFILE)?;
        let user_profile = num::clamp(user_profile, 0, 3);

        Ok(Eeprom {
            eeprom,
            user_profile,
            is_unique,
        })
    }

    /// Write a PersistentItem into the data store
    ///
    /// The data is stored at the desired location defined by the ID. An entry is made in the data
    /// allocation table (DAT), if desired (dat_bit in PersitentItem).
    pub fn write_item(&mut self, item: PersistenceItem) -> Result<(), CoreError> {
        match item.id {
            PersistenceId::DoNotStore => Ok(()),
            PersistenceId::DeleteAll => self.eeprom.clear_all_data(),
            PersistenceId::UserProfile => {
                self.user_profile = clamp(item.data[0], 0, 3);
                self.eeprom
                    .write_byte(eeprom::ADR_USER_PROFILE, self.user_profile)
            }
            _ => {
                // Erst die Daten, dann das Inhaltsbit: Bei Stromausfall dazwischen gilt der
                // Eintrag als nicht gespeichert, statt als gültig mit gelöschten Daten.
                let address = self.item_address(item.id);
                self.eeprom.write_page(address, &item.data)?;
                self.set_id(item.id)
            }
        }
    }

    /// Wie `write_item`, aber bis zu `EEPROM_TRIES` Versuche. Vor jedem Versuch wird `keep_alive`
    /// aufgerufen (Watchdog füttern). Bleibt der Fehler, wird er zurückgegeben und der Aufrufer
    /// verwirft ihn, statt das Gerät anzuhalten.
    pub fn write_item_retry(
        &mut self,
        item: PersistenceItem,
        keep_alive: &mut dyn FnMut(),
    ) -> Result<(), CoreError> {
        let mut result = Ok(());
        for _ in 0..EEPROM_TRIES {
            keep_alive();
            result = self.write_item(item);
            if result.is_ok() {
                break;
            }
        }
        result
    }

    /// Wie `delete_items_list`, aber je Eintrag bis zu `EEPROM_TRIES` Versuche. Ein Eintrag, der
    /// nicht gelöscht werden kann, stoppt die übrigen nicht. Rückgabe: der erste bleibende Fehler.
    pub fn delete_items_list_retry(
        &mut self,
        items_list: &[PersistenceId],
        keep_alive: &mut dyn FnMut(),
    ) -> Result<(), CoreError> {
        let mut first_error = Ok(());
        for item_id in items_list {
            let mut result = Ok(());
            for _ in 0..EEPROM_TRIES {
                keep_alive();
                result = self.clear_id(*item_id);
                if result.is_ok() {
                    break;
                }
            }
            if first_error.is_ok() {
                first_error = result;
            }
        }
        first_error
    }

    /// Read data from storage - do not check the DAT
    pub fn read_item_unchecked(&mut self, id: PersistenceId) -> Result<PersistenceItem, CoreError> {
        let address = self.item_address(id);
        let mut data = [0_u8; 4];
        self.eeprom
            .read_data_retry(address, &mut data)
            .map_err(|_| CoreError::EepromOrI2c1)?;
        Ok(PersistenceItem { id, data })
    }

    /// Read data from storage - return error if DAT bit is not set
    pub fn read_item(&mut self, id: PersistenceId) -> Result<PersistenceItem, CoreError> {
        if self.test_id(id) {
            self.read_item_unchecked(id)
        } else {
            Err(CoreError::NoItemAvailable)
        }
    }

    /// Returns an iterator to the desired topic area
    pub fn iter_over(&mut self, p_type: EepromTopic) -> PersistenceIterator<'_, S> {
        let _ = self.set_user_profile();
        let (start_id, end_id) = match p_type {
            EepromTopic::ConfigValues => (0, PersistenceId::LastItem as u16),
        };
        PersistenceIterator::new(start_id, end_id, self)
    }

    /// Delete all items of the given list
    pub fn delete_items_list(&mut self, items_list: &[PersistenceId]) -> Result<(), CoreError> {
        for item_id in items_list {
            self.clear_id(*item_id)?;
        }
        Ok(())
    }

    /// `keep_alive` wird vor jeder Seite aufgerufen (Wachhund): Mit Wiederholungen kann das Kopieren
    /// länger dauern als dessen Frist.
    pub fn restore_standard(&mut self, keep_alive: &mut dyn FnMut()) -> Result<(), CoreError> {
        if self.user_profile < 1 || self.user_profile > 3 {
            return Err(CoreError::OutOfRange);
        }

        // Erst das Inhaltsverzeichnis des Profils leeren, dann die Daten kopieren, zuletzt das
        // Verzeichnis: Bei Stromausfall gelten Standardwerte, nie Reste als gültige Einträge.
        let dat = eeprom::ADR_DAT + (self.user_profile as u32 * MAX_USER_VALUES) / 8;
        self.eeprom
            .write_page_retry(dat, &[0_u8; (MAX_USER_VALUES / 8) as usize])?;

        // copy Data
        let src = eeprom::ADR_DATA_STORAGE;
        let dst = eeprom::ADR_DATA_STORAGE + (self.user_profile as u32 * MAX_USER_VALUES) * 4;
        let len = MAX_USER_VALUES * 4;
        self.copy(src, dst, len, keep_alive)?;

        // copy DAT
        self.copy(eeprom::ADR_DAT, dat, MAX_USER_VALUES / 8, keep_alive)
    }

    fn copy(
        &mut self,
        src: u32,
        dst: u32,
        len: u32,
        keep_alive: &mut dyn FnMut(),
    ) -> Result<(), CoreError> {
        let mut data = [0_u8; PAGE_SIZE as usize];

        let mut chunk_size = PAGE_SIZE - dst % PAGE_SIZE;
        let mut idx = 0;

        while idx < len {
            keep_alive();
            if chunk_size > len - idx {
                chunk_size = len - idx
            }

            self.eeprom
                .read_data_retry(src + idx, &mut data[..chunk_size as usize])?;
            self.eeprom
                .write_page_retry(dst + idx, &data[..chunk_size as usize])?;

            idx += chunk_size;
            chunk_size = PAGE_SIZE;
        }
        Ok(())
    }

    fn set_user_profile(&mut self) -> Result<(), CoreError> {
        let user_profile = self.eeprom.read_byte_retry(ADR_USER_PROFILE)?;
        self.user_profile = num::clamp(user_profile, 0, 3);
        Ok(())
    }

    fn profile(&self, id: PersistenceId) -> u32 {
        if (self.is_unique)(id) {
            0
        } else {
            self.user_profile as u32
        }
    }

    /// returns the address of an item
    fn item_address(&mut self, id: PersistenceId) -> u32 {
        eeprom::ADR_DATA_STORAGE + (self.profile(id) * MAX_USER_VALUES + id as u32) * 4
    }

    /// returns address of the byte of id in DAT
    fn data_byte_adr_from_id(&mut self, id: PersistenceId) -> u32 {
        eeprom::ADR_DAT + (id as u32 + self.profile(id) * MAX_USER_VALUES) / 8
    }

    /// Returns a byte of the DAT
    fn read_bitfield_byte(&mut self, id: PersistenceId) -> Result<u8, CoreError> {
        if id as u32 >= PersistenceId::LastItem as u32 {
            return Err(CoreError::PersistenceIdNotInDat);
        }
        let byte_adr = self.data_byte_adr_from_id(id);
        self.eeprom.read_byte_retry(byte_adr)
    }

    /// Tests a id, if coresponing dat_bit is set
    fn test_id(&mut self, id: PersistenceId) -> bool {
        let byte_adr = self.data_byte_adr_from_id(id);
        let bit_pattern: u8 = 1 << ((id as u32) % 8);
        match self.eeprom.read_byte_retry(byte_adr) {
            Ok(found) => (found & bit_pattern) != 0,
            Err(_) => false,
        }
    }

    /// Set dat_bit in table of contentspub fn iter_over(&mut self, p_type: PersistType) -> PersistenceIterator
    fn set_id(&mut self, id: PersistenceId) -> Result<(), CoreError> {
        let byte_adr = self.data_byte_adr_from_id(id);
        let bit_pattern: u8 = 1 << ((id as u32) % 8);
        let found = self.eeprom.read_byte(byte_adr)?;
        let target = found | bit_pattern;
        if found != target {
            self.eeprom.write_byte(byte_adr, target)?;
        }
        Ok(())
    }

    /// Deletes the bit in DAT => deletes the item in store
    fn clear_id(&mut self, id: PersistenceId) -> Result<(), CoreError> {
        let byte_adr = self.data_byte_adr_from_id(id);
        let bit_pattern: u8 = !(1 << ((id as u32) % 8));
        let found = self.eeprom.read_byte(byte_adr)?;
        let target = found & bit_pattern;
        if found != target {
            self.eeprom.write_byte(byte_adr, target)?;
        }
        Ok(())
    }
}

/// Helper struct for Iteration
pub struct PersistenceIterator<'a, S>
where
    S: EepromTrait,
{
    cur_id: u16,
    end_id: u16,
    user_profile_sent: bool,
    persistence: &'a mut Eeprom<S>,
}

impl<'a, S> PersistenceIterator<'a, S>
where
    S: EepromTrait,
{
    /// Creates a iteration helper struct
    pub fn new(start_id: u16, end_id: u16, persistence: &'a mut Eeprom<S>) -> Self {
        PersistenceIterator {
            cur_id: start_id,
            end_id,
            user_profile_sent: false,
            persistence,
        }
    }
}

impl<S> Iterator for PersistenceIterator<'_, S>
where
    S: EepromTrait,
{
    type Item = PersistenceItem;
    fn next(&mut self) -> Option<Self::Item> {
        if self.user_profile_sent {
            while self.cur_id < self.end_id {
                // EEPROM-/I2C-Lesefehler: dieses Element überspringen statt abzustürzen
                let Ok(cur_byte) = self.persistence.read_bitfield_byte(self.cur_id.into()) else {
                    self.cur_id += 1;
                    continue;
                };
                let cur_bit = 0x01 << (self.cur_id % 8);
                let id_exists = (cur_bit & cur_byte) != 0;

                if id_exists {
                    let r = self.persistence.read_item_unchecked(self.cur_id.into());
                    self.cur_id += 1;
                    if let Ok(r) = r {
                        return Some(r);
                    }
                } else {
                    self.cur_id += 1;
                }
            }
            None
        } else {
            // iter_over hat das Profil gerade gelesen; die Werte kommen aus genau diesem Profil
            let value = self.persistence.user_profile;
            let item = PersistenceItem::from_u8(PersistenceId::UserProfile, value);
            self.user_profile_sent = true;
            Some(item)
        }
    }
}

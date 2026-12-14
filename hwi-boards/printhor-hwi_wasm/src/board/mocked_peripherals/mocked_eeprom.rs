//! A simulated EEPROM (24C32-like, 4KB).
//!
//! Erased (0xFF) on start, unless the host loads the content of a previous run before it
//! (`printhor_eeprom_load`): every write hands the content over to the host (`eeprom_store`), which
//! keeps it in the browser, so the settings saved with M500 survive a restart as on a real board.
#[cfg(feature = "with-eeprom")]
use hwa::traits::{AsyncEeprom, EepromError};
#[allow(unused)]
use printhor_hwa_common as hwa;
use std::sync::Mutex;

/// The content the host loaded, taken by the EEPROM when made
static LOADED: Mutex<Option<Vec<u8>>> = Mutex::new(None);

/// Keeps the content the host loaded for the EEPROM (before the start; a build without the EEPROM
/// ignores it)
pub fn eeprom_load(content: &[u8]) {
    *LOADED.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(content.to_vec());
}

#[cfg(feature = "with-eeprom")]
pub struct MockedEeprom {
    mem: Vec<u8>,
}

#[cfg(feature = "with-eeprom")]
impl MockedEeprom {
    pub const CAPACITY: usize = 4096;

    pub fn new() -> Self {
        let mut mem = std::vec![0xFFu8; Self::CAPACITY];
        if let Some(content) = LOADED.lock().unwrap_or_else(std::sync::PoisonError::into_inner).take() {
            let len = content.len().min(Self::CAPACITY);
            mem[..len].copy_from_slice(&content[..len]);
            hwa::info!("[MockedEeprom] Loaded {} bytes from the browser", len);
        }
        Self { mem }
    }
}

#[cfg(feature = "with-eeprom")]
impl AsyncEeprom for MockedEeprom {
    fn capacity(&self) -> usize {
        Self::CAPACITY
    }

    async fn read(&mut self, offset: usize, buffer: &mut [u8]) -> Result<(), EepromError> {
        let end = offset.checked_add(buffer.len()).ok_or(EepromError::OutOfBounds)?;
        buffer.copy_from_slice(self.mem.get(offset..end).ok_or(EepromError::OutOfBounds)?);
        Ok(())
    }

    async fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), EepromError> {
        let end = offset.checked_add(data.len()).ok_or(EepromError::OutOfBounds)?;
        self.mem.get_mut(offset..end).ok_or(EepromError::OutOfBounds)?.copy_from_slice(data);
        crate::host::eeprom_store(&self.mem);
        Ok(())
    }
}

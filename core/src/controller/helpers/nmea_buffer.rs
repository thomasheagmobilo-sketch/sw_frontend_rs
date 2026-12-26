use crate::{CoreError, PersistenceId};
use heapless::{Deque, Vec};
use tfmt::{uWrite, uwrite};

const HEX_TAB: &[u8; 16] = b"0123456789ABCDEF";

pub struct NmeaBuffer {
    pub rx: RxBuffer,
    pub tx: TxBuffer,
    pub to_send: Vec<u8, 10>,
    pub pers_id: Deque<PersistenceId, 16>,
}

impl Default for NmeaBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl NmeaBuffer {
    pub const fn new() -> Self {
        NmeaBuffer {
            rx: RxBuffer::new(),
            tx: TxBuffer::new(),
            to_send: Vec::new(),
            pers_id: Deque::new(),
        }
    }
}

enum RxState {
    WaitForStart,
    ReceiveData,
}

pub struct RxBuffer {
    buf: [u8; 82],
    idx: usize,
    chunk_idx: usize,
    state: RxState,
}

impl Default for RxBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl RxBuffer {
    pub const fn new() -> Self {
        RxBuffer {
            buf: [0; 82],
            idx: 0,
            chunk_idx: 0,
            state: RxState::WaitForStart,
        }
    }

    pub fn recv_u8(&mut self, b: u8) -> bool {
        // '$' beginnt immer einen neuen Satz, auch mitten in einem abgebrochenen
        if b == b'$' {
            self.state = RxState::ReceiveData;
            self.buf[0] = b;
            self.idx = 1;
            return false;
        }
        match self.state {
            RxState::WaitForStart => {
                if b == b'$' {
                    // nmea start sign detected
                    self.state = RxState::ReceiveData;
                    self.buf[0] = b;
                    self.idx = 1;
                }
            }
            RxState::ReceiveData => {
                if self.idx >= 82 {
                    // no valid nmea data received, data will be lost
                    self.state = RxState::WaitForStart;
                } else {
                    self.buf[self.idx] = b;
                    self.idx += 1;
                    if b == b'\r' {
                        // be ready for new data
                        self.state = RxState::WaitForStart;
                        // end of nmea string reached, parse data now
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn compare_chunk(&mut self, s: &[u8]) -> Result<(), CoreError> {
        let slice = self.next_chunk()?;
        if slice == s {
            Ok(())
        } else {
            Err(CoreError::ParseError)
        }
    }

    pub fn next_chunk(&mut self) -> Result<&[u8], CoreError> {
        let mut idx = self.chunk_idx;
        while idx < self.idx {
            let b = self.buf[idx];
            if b == b',' || b == b'*' {
                let r_idx = self.chunk_idx;
                self.chunk_idx = idx + 1;
                return Ok(&self.buf[r_idx..idx]);
            }
            idx += 1;
        }
        Err(CoreError::ParseError)
    }

    pub fn check(&mut self) -> Result<(), CoreError> {
        let mut cs = 0;
        let mut end_deteced = false;
        let mut idx = 1;
        while idx < self.idx && idx < 80 {
            let b = self.buf[idx];
            idx += 1;
            if b == b'*' {
                end_deteced = true;
                break;
            }
            cs ^= b;
        }
        if !end_deteced {
            // datagram isn't complete
            return Err(CoreError::ParseError);
        }
        // beide Prüfsummenziffern müssen empfangen sein und stimmen
        if idx + 1 >= self.idx
            || HEX_TAB[(cs & 0x0f) as usize] != self.buf[idx + 1]
            || HEX_TAB[(cs >> 4) as usize] != self.buf[idx]
        {
            // checksum is not correct
            return Err(CoreError::ParseError);
        }
        self.chunk_idx = 0;
        Ok(())
    }
}

/// Längster Satz, den der Kern ausgibt. GPGGA hat mit plausiblen Werten höchstens 79 Zeichen.
/// Die Sendepuffer der Geräte müssen mindestens so groß sein.
pub const NMEA_TX_LEN: usize = 82;

pub struct TxBuffer {
    buf: [u8; NMEA_TX_LEN],
    idx: usize,
    /// Etwas passte nicht mehr hinein: der Satz ist unbrauchbar
    overflow: bool,
}

impl Default for TxBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl TxBuffer {
    pub const fn new() -> Self {
        TxBuffer {
            buf: [0; NMEA_TX_LEN],
            idx: 0,
            overflow: false,
        }
    }

    pub fn reset(&mut self) {
        self.idx = 0;
        self.overflow = false;
    }

    pub fn finish(&mut self) -> &[u8] {
        let mut cs = 0_u8;
        for b in &self.buf[1..self.idx] {
            cs ^= b;
        }
        let _ = uwrite!(self, "*{:02X}\r\n", cs);
        self.sentence()
    }

    /// Der fertige Satz
    pub fn sentence(&self) -> &[u8] {
        &self.buf[..self.idx]
    }

    /// Der Satz passte nicht vollständig in den Puffer
    pub fn is_overflow(&self) -> bool {
        self.overflow
    }
}

impl uWrite for TxBuffer {
    type Error = ();

    fn write_str(&mut self, s: &str) -> Result<(), ()> {
        let bytes = s.as_bytes();
        let len = bytes.len();
        let start = self.idx;

        // No error here: nmea_next drops an incomplete sentence
        if let Some(buf) = self.buf.get_mut(start..start + len) {
            buf.copy_from_slice(bytes);
            self.idx += len;
        } else {
            self.overflow = true;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(rx: &mut RxBuffer, s: &[u8]) -> bool {
        let mut done = false;
        for b in s {
            done |= rx.recv_u8(*b);
        }
        done
    }

    #[test]
    fn checksum_korrekt_wird_akzeptiert() {
        let mut rx = RxBuffer::new();
        // XOR von "GPGGA" = 0x56 ... Prüfsumme hier selbst berechnet
        let body = b"PLARS,L,MC,1.5";
        let cs = body.iter().fold(0_u8, |a, b| a ^ b);
        let mut msg = heapless::Vec::<u8, 82>::new();
        msg.push(b'$').unwrap();
        msg.extend_from_slice(body).unwrap();
        msg.push(b'*').unwrap();
        msg.push(HEX_TAB[(cs >> 4) as usize]).unwrap();
        msg.push(HEX_TAB[(cs & 0x0f) as usize]).unwrap();
        msg.extend_from_slice(b"\r\n").unwrap();
        assert!(feed(&mut rx, &msg));
        assert!(rx.check().is_ok());
    }

    #[test]
    fn checksum_mit_einer_falschen_ziffer_wird_abgelehnt() {
        let body = b"PLARS,L,MC,1.5";
        let cs = body.iter().fold(0_u8, |a, b| a ^ b);
        // nur die zweite (niederwertige) Ziffer verfälschen
        let bad_low = HEX_TAB[((cs & 0x0f) as usize + 1) % 16];
        let mut msg = heapless::Vec::<u8, 82>::new();
        msg.push(b'$').unwrap();
        msg.extend_from_slice(body).unwrap();
        msg.push(b'*').unwrap();
        msg.push(HEX_TAB[(cs >> 4) as usize]).unwrap();
        msg.push(bad_low).unwrap();
        msg.extend_from_slice(b"\r\n").unwrap();
        let mut rx = RxBuffer::new();
        assert!(feed(&mut rx, &msg));
        assert!(
            rx.check().is_err(),
            "falsche Prüfsumme darf nicht akzeptiert werden"
        );
    }

    /// Zufallsbytes (deterministischer Generator) dürfen den Empfangspuffer nie zum Absturz bringen.
    #[test]
    fn zufallsdaten_paniken_nicht() {
        let mut seed: u32 = 0x1234_5678;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        let mut rx = RxBuffer::new();
        let runden = if cfg!(miri) { 2_000 } else { 2_000_000 };
        for _ in 0..runden {
            let r = next();
            // häufig '$', '*', ',', '\r' einstreuen, damit Zustände durchlaufen werden
            let b = match r % 8 {
                0 => b'$',
                1 => b'*',
                2 => b',',
                3 => b'\r',
                _ => (r >> 8) as u8,
            };
            if rx.recv_u8(b) && rx.check().is_ok() {
                while rx.next_chunk().is_ok() {}
            }
        }
    }
}

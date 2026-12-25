//! Transmit side of the sound link. The observed 00 00 00 40 4e 37
//! sequence programs an 8251-compatible USART. See Intel 8251A, read/write
//! control table, asynchronous mode, command and status formats.
//! Only the board's asynchronous 8N1 path is modelled. No loopback.

#[derive(Default, Debug, PartialEq, Eq)]
pub(super) struct Tx {
    mode: Option<u8>,
    enabled: bool,
    arming: bool,
    holding: Option<u8>,
    shifting: Option<u8>,
    /// The program has read the status since the ready pin rose.
    seen: bool,
}

impl Tx {
    pub fn status(&self) -> u8 {
        // DSR, bit 7: the sound board is there. Measured: Star Wars Trilogy
        // sends nothing without it; the other titles do not look at it.
        0x80 | u8::from(self.holding.is_none()) | (u8::from(self.shifting.is_none()) << 2)
    }

    // The ready pin is gated by TxEN. The buffer status bit is independent.
    pub fn ready(&self) -> bool {
        self.enabled && !self.arming && self.holding.is_none()
    }

    /// A status read by the program. It also ends the interrupt request.
    pub fn read_status(&mut self) -> u8 {
        self.seen |= self.ready();
        self.status()
    }

    /// The interrupt request on the later boards: from the rising edge of
    /// the ready pin until the program reads the status or writes a byte.
    /// Measured: Star Wars Trilogy's handler reads the status with nothing
    /// to send and expects no further interrupt.
    pub fn request(&self) -> bool {
        self.ready() && !self.seen
    }

    pub fn control(&mut self, byte: u8, next: &mut u64, now: u64, hz: u64) {
        if self.mode.is_none() {
            self.mode = Some(byte);
        } else if byte & 0x40 != 0 {
            *self = Self::default();
            *next = u64::MAX;
        } else {
            let enabling = !self.enabled && byte & 1 != 0;
            self.enabled = byte & 1 != 0;
            self.seen &= self.enabled;
            if enabling && *next == u64::MAX {
                self.arming = true;
                *next = now.saturating_add(hz / 31_250);
            } else if !self.enabled && self.arming {
                self.arming = false;
                if self.holding.is_none() {
                    *next = u64::MAX;
                }
            }
        }
    }

    pub fn data(&mut self, byte: u8, next: &mut u64, now: u64, hz: u64) {
        self.holding = Some(byte);
        self.seen = false;
        if self.enabled && self.shifting.is_none() {
            // TxRDY must stay low until the UART clocks the start bit.
            // Raising it on the next CPU instruction loses the edge during
            // interrupt acknowledgement.
            *next = now.saturating_add(hz / 31_250);
        }
    }

    // Step one scheduled edge. Return a byte only at the end of its
    // stop bit. A disable lets the already active transmission finish.
    pub fn edge(&mut self, next: &mut u64, hz: u64) -> Option<u8> {
        self.arming = false;
        let out = self.shifting.take();
        // A scheduled character was accepted while the transmitter was
        // enabled. A subsequent disable gates TxRDY, not that character.
        self.shifting = self.holding.take();
        *next = if self.shifting.is_some() {
            // 31,250 bits per second, ten bits per character.
            next.saturating_add(hz / 3125)
        } else {
            u64::MAX
        };
        out
    }

    pub fn save(&self) -> [u8; 4] {
        let flags = u8::from(self.mode.is_some())
            | (u8::from(self.enabled) << 1)
            | (u8::from(self.holding.is_some()) << 2)
            | (u8::from(self.shifting.is_some()) << 3)
            | (u8::from(self.arming) << 4)
            | (u8::from(self.seen) << 5);
        [
            flags,
            self.mode.unwrap_or(0),
            self.holding.unwrap_or(0),
            self.shifting.unwrap_or(0),
        ]
    }

    pub fn restore(bytes: &[u8], next: u64) -> Result<Self, String> {
        let [f, mode, holding, shifting] = *bytes else {
            return Err("Missing Model 3 UART state".into());
        };
        let tx = Self {
            mode: (f & 1 != 0).then_some(mode),
            enabled: f & 2 != 0,
            arming: f & 16 != 0,
            holding: (f & 4 != 0).then_some(holding),
            shifting: (f & 8 != 0).then_some(shifting),
            seen: f & 32 != 0,
        };
        if f > 63
            || (tx.seen && !tx.ready())
            || (tx.arming && (!tx.enabled || tx.shifting.is_some()))
            || (tx.mode.is_none() && tx.enabled)
            || ((tx.shifting.is_some() || tx.arming) != (next != u64::MAX) && tx.holding.is_none())
        {
            return Err("Invalid Model 3 UART state".into());
        }
        Ok(tx)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setup_and_ready_edges_are_distinct_from_transmitted_data() {
        let mut tx = Tx::default();
        let mut next = u64::MAX;
        for b in [0, 0, 0, 0x40, 0x4e, 0x37] {
            tx.control(b, &mut next, 0, 66_000_000);
        }
        assert_eq!(next, 2112);
        assert!(!tx.ready());
        let mut tx = Tx::restore(&tx.save(), next).unwrap();
        assert_eq!(tx.edge(&mut next, 66_000_000), None);
        assert!(tx.ready());
        tx.data(0x90, &mut next, 2145, 66_000_000);
        assert!(!tx.ready());
        assert_eq!(next, 4257);
        assert_eq!(tx.edge(&mut next, 66_000_000), None);
        assert!(tx.ready());
        assert_eq!(tx.status(), 0x81);
        tx.data(0x30, &mut next, 4400, 66_000_000);
        assert_eq!(tx.status(), 0x80);
        assert_eq!(next, 4257 + 21120);
        let mut tx = Tx::restore(&tx.save(), next).unwrap();
        assert_eq!(tx.edge(&mut next, 66_000_000), Some(0x90));
        tx.control(6, &mut next, 26300, 66_000_000);
        assert!(!tx.ready());
        assert_eq!(tx.edge(&mut next, 66_000_000), Some(0x30));
        assert_eq!(next, u64::MAX);
        assert_eq!(tx.status(), 0x85);
    }

    #[test]
    fn the_request_ends_with_a_status_read_and_returns_after_a_byte() {
        let mut tx = Tx::default();
        let mut next = u64::MAX;
        tx.control(0x4e, &mut next, 0, 66_000_000);
        tx.control(0x37, &mut next, 0, 66_000_000);
        assert!(!tx.request());
        tx.edge(&mut next, 66_000_000);
        assert!(tx.request());
        tx.read_status();
        assert!(tx.ready() && !tx.request());
        let tx2 = Tx::restore(&tx.save(), next).unwrap();
        assert!(!tx2.request());
        tx.data(0x90, &mut next, 0, 66_000_000);
        tx.edge(&mut next, 66_000_000);
        assert!(tx.request());
    }
}

//! Byte-wide asynchronous link, with the 8251-compatible status bits
//! from Intel's 8251A datasheet, figures 12 and 13. Pending bytes are
//! transferred to the attached peripheral by the board. No fabricated RX.
use serde::{Deserialize, Serialize};
#[derive(Default, Serialize, Deserialize)]
pub(crate) struct Serial {
    mode: Option<u8>,
    control: u8,
    tx: Option<u8>,
    rx: Option<u8>,
    overrun: bool,
    pub(crate) transmitted: u64,
}
impl Serial {
    pub(crate) fn read(&mut self, control: bool) -> u8 {
        if control {
            let tx_idle = self.tx.is_none();
            (if tx_idle { 5 } else { 0 })
                | (u8::from(self.rx.is_some()) << 1)
                | (u8::from(self.overrun) << 4)
        } else {
            self.rx.take().unwrap_or(0)
        }
    }
    pub(crate) fn write(&mut self, control: bool, data: u8) {
        if !control {
            self.tx = Some(data);
        } else if self.mode.is_none() {
            self.mode = Some(data);
        } else if data & 0x40 != 0 {
            *self = Self::default();
        } else {
            self.control = data;
            if data & 0x10 != 0 {
                self.overrun = false;
            }
        }
    }
    pub(crate) fn take_tx(&mut self) -> Option<u8> {
        let value = self.tx.take()?;
        self.transmitted = self.transmitted.wrapping_add(1);
        Some(value)
    }
    pub(crate) fn receive(&mut self, value: u8) {
        self.overrun |= self.rx.replace(value).is_some();
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn separate_directions_and_error_reset() {
        let mut s = Serial::default();
        s.write(true, 0x4e);
        s.write(true, 5);
        assert_eq!(s.read(true), 5);
        s.write(false, 0x88);
        assert_eq!(s.read(true), 0);
        assert_eq!(s.take_tx(), Some(0x88));
        assert_eq!(s.read(true), 5);
        s.receive(3);
        s.receive(9);
        assert_eq!(s.read(true), 0x17);
        assert_eq!(s.read(false), 9);
        s.write(true, 0x15);
        assert_eq!(s.read(true), 5);
    }
}

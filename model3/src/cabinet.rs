//! Active-low cabinet contacts and the sequential analog port.
//! Common port, measured in all games: bits 0 and 1 are the coin switches,
//! bit 2 the test button, bit 3 service, bits 4 and 5 the start buttons.
//! (Bits 6 and 7 are a second panel's service or test button, depending on
//! the game.) Button ordering and ADC wiring depend on the harness.
use crate::Inputs;

/// The player byte's direction pairs run the other way round: our Up,
/// Down, Left and Right bits reach the cabinet as Down, Up, Right and
/// Left. Measured in Virtua Fighter 3's character select (AES capture,
/// owner report "left/right and up/down both swapped, pairs reversed"):
/// pressing Left moved the cursor to the next column and Right moved it
/// to the previous one, and Up and Down both switched rows only because
/// the two-row grid wraps. Button 1 is bit 0 as before.
fn directions(pad: u32) -> u8 {
    let d = (pad & 0xf0) as u8;
    ((d & 0x50) << 1) | ((d & 0xa0) >> 1)
}

#[derive(Default)]
pub struct Cabinet {
    pub channel: u8,
    pub axes: [u8; 8],
    /// The cabinet has a force feedback lever (Star Wars Trilogy).
    pub lever: bool,
}

/// What the lever's controller answers on the second player's port when it
/// is ready. Measured: of all 256 values only this one ends the program's
/// "wait setup this feedback lever" and makes it send force commands.
const LEVER_READY: u8 = 0xcb;

impl Cabinet {
    pub fn sample(&mut self, players: &[Inputs; 2]) -> [u8; 3] {
        let [first, second] = players;
        let mut common = 0xff;
        let mut switches = [0xff; 3];
        for (i, pad) in players.iter().enumerate() {
            let pad = pad.digital;
            if pad & 1 != 0 {
                common &= !(1 << i);
            }
            if pad & 2 != 0 {
                common &= !(0x10 << i);
            }
            if pad & 4 != 0 {
                common &= !0x08;
            }
            if pad & 8 != 0 {
                common &= !0x04;
            }
            switches[i] = !(((pad >> 8) & 15) as u8 | directions(pad));
        }
        switches[2] = common;
        self.axes = [
            first.analog[0],
            first.analog[5],
            first.analog[4],
            first.analog[1],
            second.analog[0],
            second.analog[5],
            second.analog[4],
            second.analog[1],
        ];
        if self.lever {
            switches[1] = LEVER_READY;
            // Up and down come first. Measured with the aiming mark: channel 0
            // moves it from top to bottom, channel 1 from left to right.
            (self.axes[0], self.axes[1]) = (first.analog[1], first.analog[0]);
        }
        switches
    }
    pub fn read(&mut self) -> u8 {
        let sample = self.axes[(self.channel & 7) as usize];
        self.channel = self.channel.wrapping_add(1) & 7;
        sample
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn release_restores_switches_and_analog_wraps() {
        let mut cabinet = Cabinet::default();
        let mut players = [Inputs::default(); 2];
        players[0].digital = 2 | 0x80 | 0x100;
        players[0].analog = [149, 128, 128, 128, 22, 224, 0, 0];
        players[1].digital = 1;
        // Right (bit 7) is wired to the cabinet's Left contact (bit 6).
        assert_eq!(cabinet.sample(&players), [0xbe, 0xff, 0xed]);
        assert_eq!(
            [cabinet.read(), cabinet.read(), cabinet.read()],
            [149, 224, 22]
        );
        cabinet.channel = 7;
        assert_eq!([cabinet.read(), cabinet.read()], [0, 149]);
        assert_eq!(cabinet.sample(&[Inputs::default(); 2]), [255; 3]);
    }
    #[test]
    fn a_feedback_lever_answers_on_the_second_port() {
        let mut cabinet = Cabinet {
            lever: true,
            ..Cabinet::default()
        };
        let mut players = [Inputs::default(); 2];
        players[0].analog = [10, 200, 0, 0, 0, 0, 0, 0];
        assert_eq!(cabinet.sample(&players)[1], LEVER_READY);
        assert_eq!([cabinet.read(), cabinet.read()], [200, 10]);
    }
    #[test]
    fn direction_pairs_reach_the_cabinet_reversed() {
        let mut cabinet = Cabinet::default();
        for (bit, contact) in [
            (1u32 << 4, 0x20), // Up -> cabinet Down (bit 5)
            (1u32 << 5, 0x10), // Down -> cabinet Up (bit 4)
            (1u32 << 6, 0x80), // Left -> cabinet Right (bit 7)
            (1u32 << 7, 0x40), // Right -> cabinet Left (bit 6)
            (1u32 << 8, 0x01), // Button 1 -> bit 0
        ] {
            let mut players = [Inputs::default(); 2];
            players[0].digital = bit;
            let switches = cabinet.sample(&players);
            assert_eq!(switches[0], !contact, "bit {bit:#x}");
            assert_eq!(switches[1], 0xff);
            assert_eq!(switches[2], 0xff);
        }
    }
}

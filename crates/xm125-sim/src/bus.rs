//! [`fake_bus`] adapter for the [`Xm125Model`].

use core::cell::RefCell;

use fake_bus::I2cTarget;

use crate::Xm125Model;

/// A fake I²C bus with one XM125 model on it.
pub type FakeI2c<'a> = fake_bus::FakeI2c<&'a RefCell<Xm125Model>>;

impl I2cTarget for Xm125Model {
    fn address(&self) -> u8 {
        Xm125Model::address(self)
    }

    fn start(&mut self, is_read: bool) -> bool {
        self.i2c_start(is_read)
    }

    fn write(&mut self, byte: u8) -> bool {
        self.i2c_write(byte)
    }

    fn read(&mut self) -> u8 {
        self.i2c_read()
    }

    fn stop(&mut self) {
        self.i2c_stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::i2c::I2c;

    #[test]
    fn reads_application_id_over_the_bus() {
        let model = RefCell::new(Xm125Model::new());
        let mut bus = FakeI2c::new(&model);
        let mut buffer = [0; 4];

        bus.write_read(0x52, &[0xff, 0xff], &mut buffer).unwrap();
        assert_eq!(u32::from_be_bytes(buffer), 1);
        assert!(bus.write(0x10, &[0]).is_err());
    }
}

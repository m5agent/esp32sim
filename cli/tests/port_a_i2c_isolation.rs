//! Port A is a separate physical net from each board's internal I2C bus.
//! A Unit may reuse an internal address when the board routes its internal
//! peers to different pins, and must still not shadow them.
//!
//! The expected pairs come from M5Unified's `_pin_table_i2c_ex_in` In/EX
//! columns (`src/M5Unified.inl`): SCL/SDA for the internal bus and for the
//! Grove/Port A connector. The board models must expose exactly that split.
use esp_periph::i2c::{I2c, I2cDevice, INT_NACK};
use esp_periph::Device;
use std::sync::{Arc, Mutex};

type Pins = (u8, u8);

struct Marker {
    pins: Pins,
    value: u8,
    writes: Arc<Mutex<Vec<u8>>>,
}

impl I2cDevice for Marker {
    fn pins(&self) -> Option<Pins> { Some(self.pins) }
    fn write(&mut self, byte: u8) -> bool { self.writes.lock().unwrap().push(byte); true }
    fn read(&mut self) -> u8 { self.value }
}

fn marker(pins: Pins, value: u8) -> (Marker, Arc<Mutex<Vec<u8>>>) {
    let writes = Arc::new(Mutex::new(Vec::new()));
    (Marker { pins, value, writes: writes.clone() }, writes)
}

fn program<const N: usize>(i2c: &mut I2c<N>, bytes: &[u8], ops: &[(u32, u32)])
where
    I2c<N>: Device,
{
    i2c.write(0x24, u32::MAX);
    i2c.write(0x18, 3 << 12);
    for &byte in bytes { i2c.write(0x1c, u32::from(byte)); }
    for (index, &(op, count)) in ops.iter().enumerate() {
        i2c.write(0x58 + 4 * index as u32, (op << 11) | (1 << 8) | count);
    }
    i2c.write(4, 1 << 5);
    i2c.tick(1_000_000);
}

/// Register read on the classic ESP32 controller (RSTART 6, WRITE 1, READ 2, STOP 3).
fn classic_read(i2c: &mut I2c<16>, address: u8, register: u8) -> Option<u8> {
    program(i2c, &[address << 1, register, (address << 1) | 1],
            &[(6, 0), (1, 2), (6, 0), (1, 1), (2, 1), (3, 0)]);
    (i2c.int_raw & INT_NACK == 0).then(|| i2c.read(0x1c) as u8)
}

/// Register read on the modern (S3/C3/C6) controller (RSTART 6, WRITE 1, READ 3, STOP 2).
fn modern_read(i2c: &mut I2c<8>, address: u8, register: u8) -> Option<u8> {
    program(i2c, &[address << 1, register, (address << 1) | 1],
            &[(6, 0), (1, 2), (6, 0), (1, 1), (3, 1), (2, 0)]);
    (i2c.int_raw & INT_NACK == 0).then(|| i2c.read(0x1c) as u8)
}

fn classic_bus(name: &str) -> (I2c<16>, Vec<(u8, Option<Pins>)>) {
    let mut board = esp32::board::make_board(name).unwrap();
    let devices = board.i2c_devices();
    let mut i2c = I2c::new_classic();
    let mut peers = Vec::new();
    for (bus, address, device) in devices {
        if bus == 0 {
            peers.push((address, device.pins()));
            i2c.attach(address, device);
        }
    }
    (i2c, peers)
}

fn modern_bus(name: &str) -> (I2c<8>, Vec<(u8, Option<Pins>)>) {
    let mut board = esp32s3::board::make_board(name).unwrap();
    let devices = board.i2c_devices();
    let mut i2c = I2c::new();
    let mut peers = Vec::new();
    for (bus, address, device) in devices {
        if bus == 0 {
            peers.push((address, device.pins()));
            i2c.attach(address, device);
        }
    }
    (i2c, peers)
}

#[test]
fn classic_boards_route_internal_peers_to_their_own_net() {
    // (board, Port A SDA/SCL, internal peers' SDA/SCL)
    let separate = [
        ("m5stack-core2", (32, 33), (21, 22)),
        ("m5stack-tough", (32, 33), (21, 22)),
        ("m5stack-atom-matrix", (26, 32), (25, 21)),
        ("m5stack-atom-matrix-v11", (26, 32), (25, 21)),
        ("m5stack-stickc", (32, 33), (21, 22)),
        ("m5stack-stickc-plus", (32, 33), (21, 22)),
        ("m5stack-stickc-plus2", (32, 33), (21, 22)),
    ];
    for (name, port, internal) in separate {
        let (_, peers) = classic_bus(name);
        assert!(!peers.is_empty(), "{name} should model on-board peers");
        for (address, pins) in peers {
            assert_eq!(pins, Some(internal), "{name} 0x{address:02x} must sit on the internal net");
            assert_ne!(pins, Some(port), "{name} 0x{address:02x} shares the Port A net");
        }
    }
    // Atom Lite/Matrix share the ESP32 Grove pins but the Atom Lite has no
    // on-board peer; the AtomU and Atom Echo expose no internal I2C devices.
    for name in ["m5stack-atom-lite", "m5stack-atomu", "m5stack-atom-echo"] {
        let (_, peers) = classic_bus(name);
        assert!(peers.is_empty(), "{name} has no on-board I2C peer");
    }
    // StickC Plus SE omits the IMU but keeps the AXP192 and BM8563.
    let (_, peers) = classic_bus("m5stack-stickc-plus-se");
    assert_eq!(peers.iter().map(|(address, _)| *address).collect::<Vec<_>>(), [0x51, 0x34]);
}

#[test]
fn shared_grove_boards_keep_the_internal_peer_on_the_same_net() {
    // Basic v2.7, M5GO v2.6 and Fire v2.6 route Port A to GPIO21/22, the same
    // pair as the on-board IP5306 (0x75) and, on the last two, MPU6886 (0x68).
    for (name, has_imu) in [("m5stack-basic-v27", false), ("m5stack-m5go-v26", true),
                            ("m5stack-fire-v26", true)] {
        let (mut i2c, peers) = classic_bus(name);
        i2c.set_pins(Some((21, 22)));
        assert!(peers.iter().any(|(address, pins)| *address == 0x75 && *pins == Some((21, 22))));
        assert_eq!(has_imu, peers.iter().any(|(address, _)| *address == 0x68));
        // The Port A net is the same GPIO pair, so a Unit at that address
        // replaces the board peer; host admission must reserve it.
        let (unit, _) = marker((21, 22), 0x5a);
        i2c.attach(0x75, Box::new(unit));
        assert_eq!(classic_read(&mut i2c, 0x75, 0x00), Some(0x5a), "{name} same-net replacement");
    }
}

#[test]
fn s3_boards_route_internal_peers_to_their_own_net() {
    // (board, Port A SDA/SCL, internal peers' SDA/SCL)
    let boards = [
        ("m5stack-atoms3", (2, 1), (38, 39)),
        ("m5stack-atoms3r", (2, 1), (45, 0)),
        ("m5stack-atoms3r-gc9107", (2, 1), (45, 0)),
        ("m5stack-atoms3r-cam", (2, 1), (45, 0)),
        ("m5stack-atoms3r-m12", (2, 1), (45, 0)),
        ("m5stack-atom-echos3r", (2, 1), (45, 0)),
        ("m5stack-cardputer-adv", (2, 1), (8, 9)),
        ("m5stack-sticks3", (9, 10), (47, 48)),
        ("m5stack-cores3", (2, 1), (12, 11)),
    ];
    for (name, port, internal) in boards {
        let (_, peers) = modern_bus(name);
        assert!(!peers.is_empty(), "{name} should model on-board peers");
        for (address, pins) in peers {
            // The AtomS3R camera SCCB pair is a second internal net.
            assert!(pins == Some(internal) || pins == Some((12, 9)),
                    "{name} 0x{address:02x} on {pins:?}, expected {internal:?} or (12, 9)");
            assert_ne!(pins, Some(port), "{name} 0x{address:02x} shares the Port A net");
        }
    }
    for name in ["m5stack-atoms3-lite", "m5stack-atoms3u"] {
        let (_, peers) = modern_bus(name);
        assert!(peers.is_empty(), "{name} has no on-board I2C peer");
    }
}

#[test]
fn core2_port_a_unit_may_reuse_the_imu_address() {
    let (mut i2c, _) = classic_bus("m5stack-core2");
    i2c.set_pins(Some((21, 22)));
    assert_eq!(classic_read(&mut i2c, 0x68, 0x75), Some(0x19), "on-board MPU6886");
    i2c.set_pins(Some((32, 33)));
    assert_eq!(classic_read(&mut i2c, 0x68, 0x75), None, "no peer on Port A yet");
    let (unit, seen) = marker((32, 33), 0x5a);
    i2c.attach(0x68, Box::new(unit));
    assert_eq!(classic_read(&mut i2c, 0x68, 0x75), Some(0x5a), "Port A Unit");
    assert_eq!(*seen.lock().unwrap(), [0x75]);
    i2c.set_pins(Some((21, 22)));
    assert_eq!(classic_read(&mut i2c, 0x68, 0x75), Some(0x19), "IMU still its own peer");
    assert_eq!(*seen.lock().unwrap(), [0x75]);
}

#[test]
fn atoms3r_port_a_unit_may_reuse_the_bmi270_address() {
    let (mut i2c, _) = modern_bus("m5stack-atoms3r");
    i2c.set_pins(Some((45, 0)));
    // BMI270 CHIP_ID is 0x24 at register 0x00.
    assert_eq!(modern_read(&mut i2c, 0x68, 0x00), Some(0x24), "on-board BMI270");
    i2c.set_pins(Some((2, 1)));
    assert_eq!(modern_read(&mut i2c, 0x68, 0x00), None, "no peer on Port A yet");
    let (unit, seen) = marker((2, 1), 0x5a);
    i2c.attach(0x68, Box::new(unit));
    assert_eq!(modern_read(&mut i2c, 0x68, 0x00), Some(0x5a), "Port A Unit");
    i2c.set_pins(Some((45, 0)));
    assert_eq!(modern_read(&mut i2c, 0x68, 0x00), Some(0x24), "BMI270 still its own peer");
    assert_eq!(*seen.lock().unwrap(), [0x00]);
}

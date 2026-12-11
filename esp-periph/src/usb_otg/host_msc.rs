//! A USB Mass Storage Bulk-Only Transport target with read-only media.
use std::collections::VecDeque;
use std::sync::Arc;

const SECTOR: usize = 512;
const BLOCKS: usize = 128;
const STALL: u32 = 1 << 3;

#[derive(Default)]
pub(super) struct Msc {
    data: VecDeque<u8>,
    status: Option<[u8; 13]>,
    out_remaining: u32,
    sense: (u8, u8),
    image: Option<Arc<[u8]>>,
}

impl Msc {
    pub(super) fn new(image: Option<Arc<[u8]>>) -> Self { Self { image, ..Self::default() } }

    pub(super) fn reset(&mut self) {
        self.data.clear();
        self.status = None;
        self.out_remaining = 0;
        self.sense = (0, 0);
    }

    fn blocks(&self) -> usize { self.image.as_ref().map_or(BLOCKS, |image| image.len() / SECTOR) }

    pub(super) fn input(&mut self, len: usize) -> Result<Vec<u8>, u32> {
        if self.out_remaining != 0 { return Err(0); } // NAK until the data-out stage finishes
        if !self.data.is_empty() { return Ok(self.data.drain(..len.min(self.data.len())).collect()); }
        let status = self.status.ok_or(0u32)?;
        if len < status.len() { return Err(STALL); }
        self.status = None;
        Ok(status.to_vec())
    }
    pub(super) fn output(&mut self, cmd: &[u8]) -> Result<(), u32> {
        if self.out_remaining != 0 {
            let bytes = u32::try_from(cmd.len()).map_err(|_| STALL)?;
            self.out_remaining = self.out_remaining.checked_sub(bytes).ok_or(STALL)?;
            return Ok(());
        }
        // USB-IF Bulk-Only Transport 1.0 §§5.1–5.2: command/status wrappers.
        if self.status.is_some() || cmd.len() != 31 || &cmd[..4] != b"USBC" || cmd[13] != 0 || !(1..=16).contains(&cmd[14]) {
            return Err(STALL);
        }
        let want = u32::from_le_bytes([cmd[8], cmd[9], cmd[10], cmd[11]]);
        let input = cmd[12] & 0x80 != 0;
        let scsi = &cmd[15..];
        let mut fail = false;
        // SCSI SPC/SBC commands used to identify and mount a removable block device.
        let mut payload = match scsi[0] {
            0x00 | 0x1b | 0x1e => Vec::new(), // TEST UNIT READY, START STOP UNIT, PREVENT/ALLOW
            0x03 => {
                let mut data = vec![0; 18];
                let (key, asc) = std::mem::take(&mut self.sense);
                data[0] = 0x70; data[2] = key; data[7] = 10; data[12] = asc;
                data.truncate(scsi[4] as usize);
                data
            }
            0x12 => {
                let mut data = vec![0, 0x80, 4, 2, 31, 0, 0, 0];
                data.extend_from_slice(b"ESP32SIMVIRTUAL DISK    0001");
                data.truncate(scsi[4] as usize);
                data
            }
            0x1a => vec![3, 0, 0x80, 0], // MODE SENSE(6): write protected
            0x25 => [(self.blocks() as u32 - 1).to_be_bytes(), (SECTOR as u32).to_be_bytes()].concat(),
            0x0a | 0x2a if !input || want == 0 => {
                // BOT 1.0 §6.7.3: accept the OUT payload and discard it. No
                // bytes are processed, so the failed CSW retains full residue.
                self.out_remaining = want;
                self.sense = (7, 0x27); // DATA PROTECT / WRITE PROTECTED, ASCQ 00
                fail = true;
                Vec::new()
            }
            0x28 => {
                let lba = u32::from_be_bytes([scsi[2], scsi[3], scsi[4], scsi[5]]) as usize;
                let count = u16::from_be_bytes([scsi[7], scsi[8]]) as usize;
                if lba >= self.blocks() || lba.saturating_add(count) > self.blocks() {
                    self.sense = (5, 0x21);
                    fail = true;
                    Vec::new()
                } else if let Some(image) = &self.image {
                    let start = lba * SECTOR;
                    let bytes = (count * SECTOR).min(want as usize);
                    image[start..start + bytes].to_vec()
                } else { (lba..lba + count).flat_map(sector).collect() }
            }
            _ => { self.sense = (5, 0x20); fail = true; Vec::new() }
        };
        if !input && want != 0 && self.out_remaining == 0 { return Err(STALL); }
        payload.truncate(want as usize);
        let mut status = [0; 13];
        status[..4].copy_from_slice(b"USBS");
        status[4..8].copy_from_slice(&cmd[4..8]);
        status[8..12].copy_from_slice(&(want - payload.len() as u32).to_le_bytes());
        status[12] = u8::from(fail);
        self.status = Some(status);
        self.data = payload.into();
        Ok(())
    }
}

fn sector(lba: usize) -> [u8; SECTOR] {
    let mut data = [0; SECTOR];
    const HELLO: &[u8] = b"ESP32-P4 virtual USB mass storage\r\n";
    match lba {
        0 => {
            data[..11].copy_from_slice(b"\xeb\x3c\x90ESP32SIM");
            data[11..13].copy_from_slice(&(SECTOR as u16).to_le_bytes());
            data[13..17].copy_from_slice(&[1, 1, 0, 2]); // clusters, reserved sectors, FAT copies
            data[17..19].copy_from_slice(&16u16.to_le_bytes());
            data[19..21].copy_from_slice(&(BLOCKS as u16).to_le_bytes());
            data[21..28].copy_from_slice(&[0xf8, 1, 0, 1, 0, 1, 0]); // media, FAT size, geometry
            data[38] = 0x29;
            data[43..62].copy_from_slice(b"ESP32SIM   FAT12   ");
            data[510..].copy_from_slice(&[0x55, 0xaa]);
        }
        1 | 2 => data[..5].copy_from_slice(&[0xf8, 0xff, 0xff, 0xff, 0x0f]),
        3 => {
            data[..11].copy_from_slice(b"HELLO   TXT");
            data[11] = 0x20;
            data[26..28].copy_from_slice(&2u16.to_le_bytes());
            data[28..32].copy_from_slice(&(HELLO.len() as u32).to_le_bytes());
        }
        4 => data[..HELLO.len()].copy_from_slice(HELLO),
        _ => {}
    }
    data
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read10_returns_data_and_tagged_status() {
        let mut msc = Msc::default();
        let mut cbw = [0; 31];
        cbw[..8].copy_from_slice(b"USBCtag!");
        cbw[8..12].copy_from_slice(&512u32.to_le_bytes());
        cbw[12] = 0x80;
        cbw[14] = 10;
        cbw[15] = 0x28;
        cbw[20] = 4;
        cbw[23] = 1;
        msc.output(&cbw).unwrap();
        assert!(msc.input(512).unwrap().starts_with(b"ESP32-P4 virtual USB mass storage"));
        assert_eq!(msc.input(13).unwrap(), b"USBStag!\0\0\0\0\0");
    }

    #[test]
    fn write_protect_consumes_data_then_reports_csw_and_sense() {
        let image: Arc<[u8]> = vec![0x55; SECTOR].into();
        for (opcode, cdb_len) in [(0x0a, 6), (0x2a, 10)] {
            let mut msc = Msc::new(Some(image.clone()));
            let mut cbw = [0; 31];
            cbw[..8].copy_from_slice(b"USBCtag!");
            cbw[8..12].copy_from_slice(&512u32.to_le_bytes());
            cbw[14] = cdb_len;
            cbw[15] = opcode;
            cbw[if cdb_len == 6 { 19 } else { 23 }] = 1;
            assert_eq!(msc.output(&cbw), Ok(()));
            assert_eq!(msc.output(&[0xa5; 64]), Ok(()));
            assert_eq!(msc.input(13), Err(0)); // CSW remains gated on data-out
            assert_eq!(msc.output(&[0xa5; 448]), Ok(()));
            assert_eq!(msc.input(13).unwrap(), b"USBStag!\0\x02\0\0\x01");

            let mut sense = [0; 31];
            sense[..8].copy_from_slice(b"USBCsns!");
            sense[8] = 18;
            sense[12] = 0x80;
            sense[14] = 6;
            sense[15] = 0x03;
            sense[19] = 18;
            msc.output(&sense).unwrap();
            let data = msc.input(18).unwrap();
            assert_eq!((data[2], data[12], data[13]), (7, 0x27, 0));
            assert_eq!(msc.input(13).unwrap(), b"USBSsns!\0\0\0\0\0");

            cbw[12] = 0x80;
            cbw[14] = 10;
            cbw[15..].fill(0);
            cbw[15] = 0x28;
            cbw[23] = 1;
            msc.output(&cbw).unwrap();
            assert_eq!(msc.input(SECTOR).unwrap(), image.as_ref());
            assert_eq!(msc.input(13).unwrap(), b"USBStag!\0\0\0\0\0");
        }
    }

    #[test]
    fn reset_aborts_write_data_stage() {
        let mut cbw = [0; 31];
        cbw[..8].copy_from_slice(b"USBCtag!");
        cbw[8..12].copy_from_slice(&512u32.to_le_bytes());
        cbw[14] = 10;
        cbw[15] = 0x2a;
        let mut msc = Msc::default();
        msc.output(&cbw).unwrap();
        msc.reset();
        cbw[8..12].fill(0);
        cbw[15] = 0; // TEST UNIT READY
        msc.output(&cbw).unwrap();
        assert_eq!(msc.input(13).unwrap(), b"USBStag!\0\0\0\0\0");
    }
}

//! Digital endpoint of the ED047TC1/ET047TC1 source and gate driver.
//! M5GFX 28d47949 Panel_EPD.inl sends two bits per pixel, most significant first.
//! Legacy scans latch every row and publish at boost shutdown. Pipelined scans
//! latch the previous row before transferring the next, leaving the last row
//! driven through the inter-scan dwell. Optical changes publish at a board deadline or rail loss.
//! Reflectance and temperature dependence are outside this digital model.

const COLUMNS: usize = 960;
const ROWS: usize = 540;
const LINE_BYTES: usize = COLUMNS / 4;

// Quality and text signatures, chronological symbols packed MSB first. Trailing
// no-drive frames are trimmed before matching. Derived from M5GFX's v0.3.0 LUTs.
const GRAY_SIGNATURES: [[u64; 16]; 2] = [
    [0x1a555f5, 0x6955695, 0x6959e95, 0x6959a95, 0x6955ab5, 0x69566a5, 0x6955aa5, 0xa959aa5, 0x6966aa5, 0xa95aaa5, 0xa955aad, 0x6956aad, 0x1a555aa6, 0x1a559aa6, 0x1a55aaa6, 0x1a57aaa],
    [0xaa95d5, 0xaaaf55, 0xaaafd5, 0xaa95a5, 0xaa56a5, 0xaa96a5, 0xaa9569, 0xaa9d69, 0xaabd69, 0xaab5a9, 0xaa96a9, 0x2a555a, 0x2aad5a, 0x2aaf5a, 0x2aa56a, 0x556aea],
];

// FastEPD 59cd6135 u8M5Matrix, chronological symbols packed MSB first.
// A scalar pulse integral coalesces distinct four-bit waveforms. Preserve
// their calibrated levels when a pixel completes a matching eight-drive window.
const GRAY4_SIGNATURES: [u16; 16] = [
    0x5555, 0xa595, 0xa559, 0xa5a5, 0xaa59, 0xa569, 0xa596, 0xa996, 0xaa99, 0x555a, 0xa55a, 0x559a, 0xa59a, 0x969a, 0xa69a, 0xaaaa,
];

pub struct Et047tc1 {
    pub frame: Vec<u16>,
    committed: Vec<u16>,
    scan: Vec<u8>,
    line: Option<[u8; LINE_BYTES]>,
    wave: Vec<u64>,
    endpoint: Vec<u8>,
    legacy_wave_active: bool,
    scanning: bool,
    pipelined: bool,
    optical: Vec<u8>,
    pixel_wave: Vec<u16>,
    pixel_passes: Vec<u8>,
    applied_bytes: usize,
    burst_active: bool,
    draw_scans: usize,
    neutral_scans: u8,
    optional_fine_neutral: bool,
    drive_since_discharge: bool,
    last_discharge_erase: bool,
    pipeline_dirty: bool,
    candidate_pending: bool,
    discharge_id: u64,
    draw_has_preamble: bool,
    erase_like: bool,
    erase_signature: u8,
    erase_mask: Vec<u8>,
    pub scans: u64,
    pub latched_lines: u64,
    pub frames: u64,
    pub version: u64,
}

impl Default for Et047tc1 {
    fn default() -> Self {
        Self {
            frame: vec![0xffff; COLUMNS * ROWS], committed: vec![0xffff; COLUMNS * ROWS],
            scan: Vec::with_capacity(LINE_BYTES * ROWS), line: None,
            wave: vec![0; COLUMNS * ROWS], endpoint: vec![0; COLUMNS * ROWS], legacy_wave_active: false,
            pipelined: false, optical: vec![15; COLUMNS * ROWS],
            pixel_wave: vec![0; COLUMNS * ROWS], pixel_passes: vec![0; COLUMNS * ROWS],
            applied_bytes: 0, burst_active: false,
            draw_scans: 0, neutral_scans: 0, optional_fine_neutral: false,
            drive_since_discharge: false, last_discharge_erase: false,
            pipeline_dirty: false, candidate_pending: false, discharge_id: 0,
            draw_has_preamble: false, erase_like: true, erase_signature: 0,
            erase_mask: Vec::with_capacity(LINE_BYTES * ROWS),
            scanning: false, scans: 0, latched_lines: 0, frames: 0, version: 0,
        }
    }
}

impl Et047tc1 {
    pub const WIDTH: u32 = ROWS as u32;
    pub const HEIGHT: u32 = COLUMNS as u32;

    pub fn start_scan(&mut self) {
        self.finish_pipeline_scan();
        self.pipelined = false;
        self.applied_bytes = 0;
        self.scan.clear();
        self.line = None;
        self.scanning = true;
    }

    pub fn shift(&mut self, bytes: &[u8]) {
        self.line = bytes.first_chunk().copied().filter(|_| self.scanning);
    }

    pub fn latch(&mut self) {
        let Some(line) = self.line.take() else { return; };
        if self.pipelined {
            self.integrate_line(self.scan.len(), &line);
            self.applied_bytes = self.scan.len() + LINE_BYTES;
        }
        self.scan.extend_from_slice(&line);
        self.latched_lines += 1;
        if self.scan.len() == LINE_BYTES * ROWS {
            self.scanning = false;
            self.scans += 1;
            if self.pipelined || self.applied_bytes != 0 {
                self.record_pipeline_pass();
                return;
            }
            self.settle_pipeline_refresh();
            self.reset_pipeline_sequence();
            self.legacy_wave_active = true;
            for index in 0..self.scan.len() {
                let byte = self.scan[index];
                for offset in 0..4 {
                    let pixel = index * 4 + offset;
                    let symbol = (byte >> (6 - 2 * offset)) & 3;
                    if symbol == 0 {
                        self.finish_pixel(pixel);
                    } else if symbol != 3 || self.wave[pixel] != 0 {
                        self.wave[pixel] = (self.wave[pixel] << 2) | u64::from(symbol);
                        if symbol != 3 { self.endpoint[pixel] = symbol; }
                    }
                }
            }
        }
    }

    pub fn enable_pipelined_scan(&mut self) {
        if !self.scanning || self.pipelined { return; }
        self.pipelined = true;
        if self.applied_bytes == 0 && self.legacy_wave_active {
            self.flush_legacy_wave();
        }
        self.burst_active = true;
        // Qualification needs several DMA/latch pairs. Apply the rows that
        // arrived before the board had enough evidence.
        for offset in (self.applied_bytes..self.scan.len()).step_by(LINE_BYTES) {
            let mut line = [0; LINE_BYTES];
            line.copy_from_slice(&self.scan[offset..offset + LINE_BYTES]);
            self.integrate_line(offset, &line);
        }
        self.applied_bytes = self.scan.len();
    }

    pub fn has_pipeline_tail(&self) -> bool {
        self.pipelined && self.scanning && self.line.is_some() && self.scan.len() == LINE_BYTES * (ROWS - 1)
    }

    pub fn finish_pipeline_scan(&mut self) {
        if !self.has_pipeline_tail() { return; }
        let Some(line) = self.line.take() else { return; };
        self.integrate_line(self.scan.len(), &line);
        self.scan.extend_from_slice(&line);
        self.scanning = false;
        self.scans += 1;
        self.record_pipeline_pass();
    }

    fn integrate_line(&mut self, offset: usize, bytes: &[u8]) {
        self.burst_active = true;
        for (index, &byte) in bytes.iter().enumerate() {
            for lane in 0..4 {
                let pixel = (offset + index) * 4 + lane;
                let symbol = (byte >> (6 - 2 * lane)) & 3;
                match symbol {
                    1 | 2 => {
                        self.pipeline_dirty = true;
                        self.drive_since_discharge = true;
                        self.pixel_wave[pixel] = (self.pixel_wave[pixel] << 2) | u16::from(symbol);
                        self.pixel_passes[pixel] = (self.pixel_passes[pixel] + 1).min(8);
                        let level = &mut self.optical[pixel];
                        *level = if symbol == 1 {
                            level.saturating_sub(5)
                        } else {
                            level.saturating_add(5).min(15)
                        };
                    }
                    _ if self.pixel_passes[pixel] != 0 => self.finish_pixel_matrix(pixel),
                    _ => {}
                }
            }
        }
    }

    fn finish_pixel_matrix(&mut self, pixel: usize) {
        if std::mem::take(&mut self.pixel_passes[pixel]) == 8 {
            if let Some(shade) = GRAY4_SIGNATURES.iter().position(|&signature| signature == self.pixel_wave[pixel]) {
                self.optical[pixel] = shade as u8;
            }
        }
        self.pixel_wave[pixel] = 0;
    }

    fn active_mask(byte: u8) -> u8 { (byte ^ (byte >> 1)) & 0x55 }

    fn record_pipeline_pass(&mut self) {
        if self.scan.iter().all(|&byte| byte == 0) {
            if self.drive_since_discharge {
                self.record_pipeline_discharge();
            } else if !std::mem::take(&mut self.optional_fine_neutral) {
                self.neutral_scans = self.neutral_scans.saturating_add(1);
            }
            return;
        }
        if self.neutral_scans != 0 || self.draw_scans == 0 {
            self.draw_has_preamble = self.neutral_scans >= 2
                || (self.draw_scans == 0 && self.neutral_scans != 0)
                || self.last_discharge_erase;
            self.draw_scans = 0;
            self.erase_like = true;
            self.erase_signature = 0;
        }
        self.neutral_scans = 0;
        self.optional_fine_neutral = false;
        // Code 3 is optically neutral, but its presence distinguishes
        // a binary skip draw from the all-zero discharge.
        self.pipeline_dirty = true;
        self.drive_since_discharge = true;
        self.track_erase_pass();
        self.draw_scans += 1;
    }

    fn track_erase_pass(&mut self) {
        if !self.erase_like { return; }
        if self.draw_scans == 0 {
            self.erase_mask.clear();
            self.erase_mask.extend(self.scan.iter().copied().map(Self::active_mask));
        }
        let mut polarity = 0;
        for (&byte, &mask) in self.scan.iter().zip(&self.erase_mask) {
            if Self::active_mask(byte) != mask {
                self.erase_like = false;
                return;
            }
            polarity |= u8::from(byte & mask != 0) | (u8::from((byte >> 1) & mask != 0) << 1);
        }
        // The pinned clear schedules keep the same driven region and hold
        // one polarity for each block of eight passes.
        if !matches!(polarity, 1 | 2) || self.draw_scans >= 32 {
            self.erase_like = false;
        } else if self.draw_scans.is_multiple_of(8) {
            self.erase_signature = (self.erase_signature << 2) | polarity;
        } else {
            self.erase_like = self.erase_signature & 3 == polarity;
        }
    }

    fn record_pipeline_discharge(&mut self) {
        self.last_discharge_erase = self.erase_like && match (self.draw_scans, self.erase_signature) {
            (8, 1 | 2) => !self.draw_has_preamble,
            (16, 0x06) | (32, 0x66) => true,
            _ => false,
        };
        // In the two-bit differential schedule, five coarse passes can
        // be followed by an all-zero fine pass and an all-zero discharge.
        // The second zero is part of that update, not the next preamble.
        self.optional_fine_neutral = self.draw_scans == 5 && !self.draw_has_preamble;
        self.neutral_scans = 1;
        self.drive_since_discharge = false;
        self.discharge_id = self.discharge_id.wrapping_add(1);
        if !self.last_discharge_erase {
            self.commit_optical_frame();
        }
        self.pipeline_dirty = false;
    }

    pub fn pipeline_discharge_id(&self) -> u64 { self.discharge_id }

    pub fn pipeline_terminal_candidate(&self) -> bool {
        !self.last_discharge_erase && self.draw_has_preamble && matches!(self.draw_scans, 5 | 6)
    }

    pub fn pipeline_has_activity(&self) -> bool { self.burst_active }

    pub fn pipeline_candidate_pending(&self) -> bool { self.candidate_pending }

    fn commit_optical_frame(&mut self) {
        for (pixel, &level) in self.optical.iter().enumerate() {
            let shade = if self.pixel_passes[pixel] == 8 {
                GRAY4_SIGNATURES.iter().position(|&signature| signature == self.pixel_wave[pixel])
                    .map_or(level, |shade| shade as u8)
            } else {
                level
            };
            self.committed[Self::portrait(pixel)] = Self::rgb(u16::from(shade));
        }
        self.candidate_pending = self.committed != self.frame;
    }

    pub fn publish_pipeline_candidate(&mut self) {
        if self.candidate_pending {
            self.publish();
            self.candidate_pending = false;
        }
    }

    // Idle and rail loss expose the optical state, including an erase
    // that never received a following draw.
    pub fn settle_pipeline_refresh(&mut self) {
        if self.pipeline_dirty || self.last_discharge_erase {
            self.commit_optical_frame();
            self.pipeline_dirty = false;
        }
        self.publish_pipeline_candidate();
    }

    fn reset_pipeline_sequence(&mut self) {
        for pixel in 0..self.optical.len() {
            if self.pixel_passes[pixel] != 0 { self.finish_pixel_matrix(pixel); }
        }
        self.burst_active = false;
        self.draw_scans = 0;
        self.neutral_scans = 0;
        self.optional_fine_neutral = false;
        self.drive_since_discharge = false;
        self.draw_has_preamble = false;
        self.last_discharge_erase = false;
        self.erase_like = true;
        self.erase_signature = 0;
        self.erase_mask.clear();
    }

    fn rgb(level: u16) -> u16 {
        let gray = level * 17;
        (gray >> 3) << 11 | (gray >> 2) << 5 | (gray >> 3)
    }

    fn portrait(pixel: usize) -> usize {
        (pixel % COLUMNS) * ROWS + ROWS - 1 - pixel / COLUMNS
    }

    fn finish_pixel(&mut self, pixel: usize) {
        let mut signature = std::mem::take(&mut self.wave[pixel]);
        let endpoint = std::mem::take(&mut self.endpoint[pixel]);
        if endpoint == 0 { return; }
        while signature & 3 == 3 { signature >>= 2; }
        let level = GRAY_SIGNATURES.iter().find_map(|mode| {
            mode.iter().position(|&pattern| pattern == signature)
        }).unwrap_or(if endpoint == 1 { 0 } else { 15 });
        let gray = (level * 17) as u16;
        let portrait = Self::portrait(pixel);
        self.optical[pixel] = level as u8;
        self.committed[portrait] = (gray >> 3) << 11 | (gray >> 2) << 5 | (gray >> 3);
    }

    fn flush_legacy_wave(&mut self) {
        self.legacy_wave_active = false;
        for pixel in 0..self.wave.len() { self.finish_pixel(pixel); }
    }

    pub fn power_off(&mut self) {
        self.finish_pipeline_scan();
        let held_erase = self.last_discharge_erase && !self.drive_since_discharge;
        self.settle_pipeline_refresh();
        self.reset_pipeline_sequence();
        // The erase has already changed the optical plane. A rail edge
        // ends row transfer, but does not replace its completed preamble.
        self.last_discharge_erase = held_erase;
        self.scanning = false;
        self.line = None;
        self.flush_legacy_wave();
        self.publish();
    }

    fn publish(&mut self) {
        if self.committed != self.frame {
            self.frame.copy_from_slice(&self.committed);
            self.version += 1;
            self.frames += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn complete_scan_is_invisible_until_rail_off() {
        let mut panel = Et047tc1::default();
        panel.start_scan();
        panel.shift(&[0x55; LINE_BYTES]);
        assert_eq!(panel.latched_lines, 0);
        panel.latch();
        assert_eq!(panel.latched_lines, 1);
        panel.power_off();
        assert_eq!(panel.version, 0, "incomplete gate scan is discarded");
        panel.start_scan();
        for _ in 0..ROWS {
            panel.shift(&[0x55; LINE_BYTES]);
            panel.latch();
        }
        assert_eq!(panel.frame[0], 0xffff);
        panel.power_off();
        assert_eq!(panel.version, 1);
        assert_eq!(panel.frame[0], 0);
    }
    #[test]
    fn gray_signature_survives_sixteen_trailing_idle_scans() {
        let mut panel = Et047tc1::default();
        let signature = GRAY_SIGNATURES[0][11];
        panel.wave[0] = (signature << 32) | u64::from(u32::MAX);
        panel.endpoint[0] = 1;
        panel.power_off();
        assert_eq!(panel.frame[539], 0xbdd7);
    }

}

#[cfg(test)]
#[path = "et047tc1/review/audit.rs"]
mod review_audit;

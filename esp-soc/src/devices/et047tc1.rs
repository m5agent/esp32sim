//! Digital endpoint of the ED047TC1/ET047TC1 source and gate driver.
//! M5GFX 28d47949 Panel_EPD.inl sends two bits per pixel, most significant first.
//! Legacy scans latch every row and publish at boost shutdown. Pipelined scans
//! latch the previous row before transferring the next, leaving the last row
//! driven through the inter-scan dwell. A neutral scan ends the refresh.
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

// FastEPD 59cd6135 FastEPD.inl, bbep2BppPartial: old shades index rows,
// drives (five coarse scans and one fine scan) index pairs in each row.
const SHADE_RGB565: [u16; 4] = [0, 0x52aa, 0xad55, 0xffff];
const TRANSITIONS: [[(u8, u8); 4]; 4] = [
    [(0, 0), (0, 2), (2, 1), (2, 0)],
    [(1, 0), (0, 0), (0, 2), (2, 0)],
    [(1, 0), (0, 1), (0, 0), (2, 2)],
    [(1, 0), (1, 2), (0, 1), (0, 0)],
];

pub struct Et047tc1 {
    pub frame: Vec<u16>,
    pending: Vec<u16>,
    scan: Vec<u8>,
    line: Option<[u8; LINE_BYTES]>,
    wave: Vec<u64>,
    endpoint: Vec<u8>,
    scanning: bool,
    pipelined_scans: usize,
    neutral_prefix: usize,
    erase_candidate: bool,
    full_preamble: bool,
    ambiguous_discharge: bool,
    pipelined: bool,
    pipelined_wave: Vec<u16>,
    pipelined_base: Vec<u8>,
    pub scans: u64,
    pub latched_lines: u64,
    pub frames: u64,
    pub version: u64,
}

impl Default for Et047tc1 {
    fn default() -> Self {
        Self {
            frame: vec![0xffff; COLUMNS * ROWS], pending: vec![0xffff; COLUMNS * ROWS],
            scan: Vec::with_capacity(LINE_BYTES * ROWS), line: None,
            wave: vec![0; COLUMNS * ROWS], endpoint: vec![0; COLUMNS * ROWS],
            pipelined_scans: 0, neutral_prefix: 0, erase_candidate: true,
            full_preamble: false, ambiguous_discharge: false, pipelined: false, pipelined_wave: vec![0; COLUMNS * ROWS],
            pipelined_base: vec![3; COLUMNS * ROWS],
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
        self.scan.clear();
        self.line = None;
        self.scanning = true;
    }

    pub fn shift(&mut self, bytes: &[u8]) {
        self.line = bytes.first_chunk().copied().filter(|_| self.scanning);
    }

    pub fn latch(&mut self) {
        let Some(line) = self.line.take() else { return; };
        self.scan.extend_from_slice(&line);
        self.latched_lines += 1;
        if self.scan.len() == LINE_BYTES * ROWS {
            self.scanning = false;
            self.scans += 1;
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
        self.pipelined = self.scanning;
    }

    pub fn disable_pipelined_scan(&mut self) {
        self.pipelined = false;
    }

    pub fn has_pipeline_tail(&self) -> bool {
        self.pipelined && self.scanning && self.line.is_some() && self.scan.len() == LINE_BYTES * (ROWS - 1)
    }

    pub fn finish_pipeline_scan(&mut self) {
        if !self.has_pipeline_tail() { return; }
        let Some(line) = self.line.take() else { return; };
        self.scan.extend_from_slice(&line);
        self.scanning = false;
        self.scans += 1;

        self.record_pipeline_pass();
    }

    // Call at the end of the wire burst, not at an ordinary inter-pass SPV.
    // Five active passes plus one neutral scan is either a binary update or
    // the prefix of a four-shade differential update with a neutral fine slot.
    pub fn settle_pipeline_refresh(&mut self) {
        if std::mem::take(&mut self.ambiguous_discharge) {
            self.finish_pipeline_refresh();
        }
    }

    fn record_pipeline_pass(&mut self) {
        let neutral = self.scan.iter().all(|&byte| byte == 0);
        if std::mem::take(&mut self.ambiguous_discharge) {
            if neutral {
                for history in &mut self.pipelined_wave {
                    *history = (*history << 2) & 0xfff;
                }
                self.pipelined_scans = 6;
                self.finish_pipeline_refresh();
                return;
            }
            self.finish_pipeline_refresh();
        }
        if neutral {
            if self.pipelined_scans == 0 {
                // CLEAR_NONE starts with neutral, and the 2bpp coarse
                // passes can all be neutral. Keep their temporal slots.
                self.neutral_prefix = (self.neutral_prefix + 1).min(5);
            } else if self.neutral_prefix == 5 && self.pipelined_scans == 1 {
                // Exactly one active pass after the neutral coarse train
                // identifies the fine pass. A second active pass instead
                // starts a new train after a preceding no-op refresh.
                self.pipelined_scans = 6;
                self.finish_pipeline_refresh();
            } else if self.erase_candidate && matches!(self.pipelined_scans, 8 | 13 | 16 | 32) {
                // Full-update erase train followed by its pre-draw discharge.
                // Keep the conditioned shade internally for the fine drives.
                self.decode_pipeline();
                self.neutral_prefix = 1;
            } else if self.pipelined_scans == 5 && !self.full_preamble {
                self.ambiguous_discharge = true;
            } else {
                self.finish_pipeline_refresh();
            }
            return;
        }

        if self.pipelined_scans == 0 {
            self.full_preamble = self.neutral_prefix == 1;
        } else {
            self.neutral_prefix = 0;
        }
        let mut polarity = 0;
        for (index, &byte) in self.scan.iter().enumerate() {
            for offset in 0..4 {
                let pixel = index * 4 + offset;
                let symbol = (byte >> (6 - 2 * offset)) & 3;
                polarity |= symbol;
                let history = &mut self.pipelined_wave[pixel];
                // Fold older erase/conditioning passes into the starting shade.
                let expired = (*history >> 10) & 3;
                if expired == 1 || expired == 2 {
                    let shade = if expired == 1 { 0 } else { 3 };
                    self.pipelined_base[pixel] = shade | 4;
                }
                *history = ((*history << 2) | u16::from(symbol)) & 0xfff;
            }
        }
        self.erase_candidate &= matches!(polarity, 1 | 2);
        self.pipelined_scans += 1;
    }

    fn finish_pipeline_refresh(&mut self) {
        self.decode_pipeline();
        for (pixel, &shade) in self.pipelined_base.iter().enumerate() {
            if shade & 4 != 0 {
                self.pending[Self::portrait(pixel)] = SHADE_RGB565[usize::from(shade & 3)];
            }
        }
        for shade in &mut self.pipelined_base { *shade &= 3; }
        self.publish();
    }

    fn decode_pipeline(&mut self) {
        if self.pipelined_scans == 0 { return; }
        for pixel in 0..self.pipelined_wave.len() {
            let history = std::mem::take(&mut self.pipelined_wave[pixel]);
            if history == 0 { continue; }
            let base = &mut self.pipelined_base[pixel];
            let fine = (history & 3) as u8;
            let coarse = ((history >> 2) & 3) as u8;
            let repeated = (history >> 2) == u16::from(coarse) * 0x155;
            let shade = if self.pipelined_scans >= 6 && repeated {
                match (coarse, fine) {
                    // Full refresh drives both endpoints directly.
                    (1, 1) => 0,
                    (1, 2) => 1,
                    (2, 1) => 2,
                    (2, 2) => 3,
                    pair => TRANSITIONS[usize::from(*base & 3)].iter()
                        .position(|&transition| transition == pair).map_or(*base & 3, |shade| shade as u8),
                }
            } else {
                (0..6).find_map(|slot| match (history >> (2 * slot)) & 3 {
                    1 => Some(0),
                    2 => Some(3),
                    _ => None,
                }).unwrap_or(*base & 3)
            };
            *base = shade | 4;
        }
        self.pipelined_scans = 0;
        self.neutral_prefix = 0;
        self.erase_candidate = true;
        self.full_preamble = false;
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
        self.pipelined_base[pixel] = ((level + 2) / 5) as u8;
        self.pending[portrait] = (gray >> 3) << 11 | (gray >> 2) << 5 | (gray >> 3);
    }

    pub fn power_off(&mut self) {
        self.finish_pipeline_scan();
        self.settle_pipeline_refresh();
        // Unfinished coarse/fine drives physically disturb the pigment, but
        // the partial optical state cannot be reconstructed on rail loss.
        // Retain the last completed frame and discard the unfinished drives.
        self.pipelined_scans = 0;
        self.neutral_prefix = 0;
        self.erase_candidate = true;
        self.full_preamble = false;
        self.pipelined_wave.fill(0);
        for pixel in 0..self.pipelined_base.len() {
            if self.pipelined_base[pixel] & 4 != 0 {
                let red = (self.pending[Self::portrait(pixel)] >> 11) as u8;
                self.pipelined_base[pixel] = (red + 5) / 10;
            }
        }
        self.scanning = false;
        self.line = None;
        for pixel in 0..self.wave.len() { self.finish_pixel(pixel); }
        self.publish();
    }

    fn publish(&mut self) {
        if self.pending != self.frame {
            self.frame.copy_from_slice(&self.pending);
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

    fn pipeline_scan(panel: &mut Et047tc1, pixel_codes: u8) {
        panel.start_scan();
        panel.enable_pipelined_scan();
        for row in 0..ROWS {
            if row != 0 { panel.latch(); }
            let mut line = [0; LINE_BYTES];
            if row == ROWS - 1 { line[0] = pixel_codes; }
            panel.shift(&line);
        }
        assert!(panel.has_pipeline_tail());
        panel.finish_pipeline_scan();
    }

    #[test]
    fn two_bit_full_and_partial_publish_after_neutral_without_rail_drop() {
        let mut panel = Et047tc1::default();
        for _ in 0..5 { pipeline_scan(&mut panel, 0x5a); }
        pipeline_scan(&mut panel, 0x66);
        assert_eq!(panel.version, 0);
        pipeline_scan(&mut panel, 0);
        let pixels = |panel: &Et047tc1| std::array::from_fn::<_, 4, _>(|i| panel.frame[i * ROWS]);
        assert_eq!(pixels(&panel), [0, 0x52aa, 0xad55, 0xffff]);
        // Black -> dark gray, dark gray unchanged, light gray -> black,
        // white -> light gray. The fine-only transitions have neutral coarse drives.
        for _ in 0..5 { pipeline_scan(&mut panel, 0x04); }
        pipeline_scan(&mut panel, 0x81);
        assert_eq!(panel.version, 1);
        pipeline_scan(&mut panel, 0);
        assert_eq!(pixels(&panel), [0x52aa, 0x52aa, 0, 0xad55]);
        assert_eq!(panel.version, 2);
    }

    #[test]
    fn one_bit_partial_preserves_unaddressed_pixels() {
        let mut panel = Et047tc1::default();
        for _ in 0..3 { pipeline_scan(&mut panel, 0x50); }
        pipeline_scan(&mut panel, 0);
        assert_eq!(panel.frame[0], 0);
        assert_eq!(panel.frame[ROWS], 0);
        for _ in 0..3 { pipeline_scan(&mut panel, 0x80); }
        pipeline_scan(&mut panel, 0);
        panel.power_off();
        assert_eq!(panel.frame[0], 0xffff);
        assert_eq!(panel.frame[ROWS], 0);
    }

    #[test]
    fn clear_white_preamble_is_internal_and_neutral_coarse_slots_are_counted() {
        let mut panel = Et047tc1::default();
        pipeline_scan(&mut panel, 0); // CLEAR_NONE pre-draw discharge
        for _ in 0..5 { pipeline_scan(&mut panel, 0x55); }
        pipeline_scan(&mut panel, 0);
        assert_eq!(panel.frame[0], 0);
        let version = panel.version;

        for _ in 0..8 { pipeline_scan(&mut panel, 0xaa); }
        pipeline_scan(&mut panel, 0); // pre-draw discharge
        assert_eq!(panel.version, version);
        assert_eq!(panel.frame[0], 0);

        for _ in 0..5 { pipeline_scan(&mut panel, 0); }
        pipeline_scan(&mut panel, 0x6a); // light gray and white, from white
        assert_eq!(panel.version, version);
        pipeline_scan(&mut panel, 0); // terminal discharge
        assert_eq!(panel.version, version + 1);
        assert_eq!(panel.frame[0], 0xad55);
        assert_eq!(panel.frame[ROWS], 0xffff);
    }

    #[test]
    fn differential_update_with_five_all_neutral_coarse_slots() {
        let mut panel = Et047tc1::default();
        for _ in 0..5 { pipeline_scan(&mut panel, 0); }
        pipeline_scan(&mut panel, 0x40); // white -> light gray
        assert_eq!(panel.version, 0);
        pipeline_scan(&mut panel, 0);
        assert_eq!(panel.frame[0], 0xad55);
        assert_eq!(panel.frame[ROWS], 0xffff);
    }

    #[test]
    fn interrupted_drives_retain_last_completed_frame_until_discharge() {
        for completed_scans in 5..=7 {
            let mut panel = Et047tc1::default();
            for _ in 0..5 { pipeline_scan(&mut panel, 0x40); }
            if completed_scans >= 6 { pipeline_scan(&mut panel, 0x80); }
            if completed_scans == 7 { pipeline_scan(&mut panel, 0); }
            panel.power_off();
            let expected = if completed_scans == 7 { 0x52aa } else { 0xffff };
            assert_eq!(panel.frame[0], expected, "interrupted after {completed_scans} scans");
        }
    }

    #[test]
    fn neutral_fine_slot_waits_for_the_next_scan_while_the_rail_stays_up() {
        for discharges in 1..=2 {
            let mut panel = Et047tc1::default();
            for _ in 0..5 { pipeline_scan(&mut panel, 0x40); }
            for _ in 0..discharges { pipeline_scan(&mut panel, 0); }
            assert_eq!(panel.frame[0], if discharges == 2 { 0 } else { 0xffff });
        }
    }

    #[test]
    fn noop_refresh_does_not_supply_coarse_slots_to_following_active_train() {
        let mut panel = Et047tc1::default();
        for _ in 0..7 { pipeline_scan(&mut panel, 0); }
        for _ in 0..5 { pipeline_scan(&mut panel, 0x40); }
        pipeline_scan(&mut panel, 0); // neutral fine slot
        assert_eq!(panel.version, 0);
        pipeline_scan(&mut panel, 0); // terminal discharge
        assert_eq!(panel.frame[0], 0);
        assert_eq!(panel.version, 1);
    }

    #[test]
    fn noop_keeps_binary_full_updates_one_frame_behind() {
        fn scan(panel: &mut Et047tc1, byte: u8) {
            panel.start_scan();
            panel.enable_pipelined_scan();
            for row in 0..ROWS {
                if row != 0 { panel.latch(); }
                panel.shift(&[byte; LINE_BYTES]);
            }
            panel.finish_pipeline_scan();
        }
        let mut panel = Et047tc1::default();
        for _ in 0..14 { scan(&mut panel, 0); }
        assert_eq!(panel.version, 0);
        let mut actual = Vec::new();
        for code in [0x55, 0xaa, 0x55] {
            scan(&mut panel, 0);
            for _ in 0..5 { scan(&mut panel, code); }
            scan(&mut panel, 0);
            // The board observes this boundary through its idle deadline.
            panel.settle_pipeline_refresh();
            actual.push((panel.version, panel.frame[0]));
        }
        assert_eq!(actual, [(1, 0), (2, 0xffff), (3, 0)]);

        let mut panel = Et047tc1::default();
        for _ in 0..15 { scan(&mut panel, 0); }
        for _ in 0..5 { scan(&mut panel, 0x55); }
        scan(&mut panel, 0);
        panel.power_off();
        assert_eq!((panel.version, panel.frame[0]), (1, 0));
    }

    #[test]
    fn seeded_fast_epd_schedule_matches_each_completed_update() {
        // The pinned driver indexes its differential LUT by new*4+old.
        const COARSE: [u8; 16] = [0, 1, 1, 1, 0, 0, 0, 1, 2, 0, 0, 0, 2, 2, 2, 0];
        const FINE: [u8; 16] = [0, 0, 0, 0, 2, 0, 1, 2, 1, 2, 0, 1, 0, 0, 2, 0];
        const RGB: [u16; 4] = [0, 0x52aa, 0xad55, 0xffff];
        let mut seed = 0x6a09_e667u32;
        let mut random = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        let mut panel = Et047tc1::default();
        // One packed byte is enough to test all four lanes of the pass
        // decoder. The board regressions exercise full-size DMA scans.
        let pixels = std::array::from_fn::<_, 4, _>(Et047tc1::portrait);
        panel.frame.truncate(pixels[3] + 1);
        panel.pending.truncate(pixels[3] + 1);
        panel.pipelined_wave.truncate(4);
        panel.pipelined_base.truncate(4);
        let emit = |panel: &mut Et047tc1, symbols: [u8; 4]| {
            panel.scan.clear();
            panel.scan.push(symbols.into_iter().fold(0, |byte, symbol| byte << 2 | symbol));
            panel.record_pipeline_pass();
        };
        let mut sequence_counts = [0; 5];
        for sequence in 0..4096 {
            panel.frame.fill(0xffff);
            panel.pending.fill(0xffff);
            panel.pipelined_wave.fill(0);
            panel.pipelined_base.fill(3);
            panel.neutral_prefix = 0;
            panel.version = 0;
            let mut old = [3usize; 4];
            for step in 0..8 {
                let full = random() & 1 == 0;
                let binary = random() & 1 == 0 && (full || old.iter().all(|&shade| shade % 3 == 0));
                let noop = !full && random() % 3 == 0;
                let target = if noop { old } else { std::array::from_fn(|_| {
                    let value = random() as usize;
                    if binary { value % 2 * 3 } else { value % 4 }
                }) };
                let white_erase = full && random() & 1 == 0;
                if white_erase {
                    for _ in 0..8 { emit(&mut panel, [2; 4]); }
                }
                if full { emit(&mut panel, [0; 4]); }
                let coarse = std::array::from_fn(|i| match (binary, full) {
                    (true, true) | (false, true) => {
                        if target[i] < 2 { 1 } else if white_erase { if binary { 3 } else { 0 } } else { 2 }
                    }
                    (true, false) => {
                        if old[i] == target[i] { 3 } else if target[i] == 0 { 1 } else { 2 }
                    }
                    (false, false) => COARSE[target[i] * 4 + old[i]],
                });
                for _ in 0..if binary && !full { 4 } else { 5 } { emit(&mut panel, coarse); }
                if !binary {
                    emit(&mut panel, std::array::from_fn(|i| {
                        if full { [1, 2, 1, 2][target[i]] } else { FINE[target[i] * 4 + old[i]] }
                    }));
                }
                emit(&mut panel, [0; 4]);
                panel.settle_pipeline_refresh();
                let actual = pixels.map(|index| panel.frame[index]);
                assert_eq!(actual, target.map(|shade| RGB[shade]), "sequence {sequence}, step {step}, binary={binary}, full={full}, erase={white_erase}, old={old:?}");
                sequence_counts[usize::from(full) * 2 + usize::from(binary)] += 1;
                sequence_counts[4] += usize::from(noop);
                old = target;
            }
        }
        assert!(sequence_counts.iter().all(|&count| count > 1000));
        assert_eq!(sequence_counts[..4].iter().sum::<usize>(), 32_768);
    }

}

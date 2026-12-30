//! GDMA transfer engines and descriptor access.
use super::*;
use std::collections::HashSet;

pub(super) const SPI2_DMA_DESCRIPTOR_STEP_BUDGET: usize = 1024;
use esp_periph::gdma::GDMA_DESCRIPTOR_STEP_BUDGET;
// 4096 RGB pixels plus the RMT end marker.
const RMT_DMA_SYMBOL_LIMIT: usize = 24 * 4096 + 1;

/// Which end of a memory-to-memory copy faulted.
pub(super) enum M2mFault { Source, Destination }

pub use esp_periph::gdma::{DmaDescriptorFault, DmaDescriptorWord};
use esp_periph::gdma::DescriptorWalk;

// ESP32-S3 TRM §3.4.4: GDMA TX L1/L2/L3 FIFO depths.
const GDMA_TX_FIFO_CAPACITY: usize = 24 + 128 + 16;
// ESP-IDF v5.5.4 soc/esp32s3/register/soc/gdma_reg.h:
// 581: `OUT_EOF_ON_POP` (`GDMA_OUT_EOF_MODE_CH0` in ESP-IDF)
// 668: `OUT_EOF` (`GDMA_OUT_EOF_CH0_INT_RAW` in ESP-IDF)
// 653: `OUT_TOTAL_EOF` (`GDMA_OUT_TOTAL_EOF_CH0_INT_RAW` in ESP-IDF)
// The simulator publishes these events at SPI data-phase boundaries.
const OUT_EOF_ON_POP: u32 = 1 << 3;
const OUT_EOF: u32 = 1 << 1;
const OUT_TOTAL_EOF: u32 = 1 << 3;

/// Bytes prefetched beyond a GP-SPI data phase, with the events for its last byte.
#[derive(Clone, Default)]
pub(super) struct SpiTxFifo {
    bytes: Vec<u8>,
    ends_at_eof: bool,
    pop_interrupts: u32,
}

/// One GP-SPI data phase collected from GDMA (SPI2 or SPI3).
pub(super) struct Spi2DmaCompletion {
    /// The GP-SPI host, 2 or 3.
    host: u8,
    pub(super) channel: usize,
    desc: u32,
    buf_pos: u32,
    running: bool,
    eof_desc: Option<u32>,
    raised_interrupts: u32,
    fifo: SpiTxFifo,
    descriptor_writebacks: Vec<(u32, u32)>,
    payload: Vec<u8>,
}


impl SocBus {
    /// IDF v5.5.4 lcd_cam_reg.h: LCD_USER START starts a finite I80 transfer
    /// when LCD_RGB_MODE_EN is clear. The data phase consumes GDMA trigger 5.
    /// Command/dummy-only starts still complete for the IDF ISR's priming transfer.
    #[cold]
    pub(super) fn start_lcd_i80(&mut self) {
        let lcd = &self.periph.lcd_cam;
        if !lcd.lcd_i80_started() { return; }
        let user = lcd.lcd_user;
        if user & (1 << 24) != 0 {
            let Some(channel) = self.periph.gdma.out_channel_for(5) else { return; };
            let wide = user & (1 << 23) != 0;
            let expected = (((user & 0x1fff) + 1) * if wide { 2 } else { 1 }) as usize;
            let limit = if user & (1 << 13) != 0 { 1 << 20 } else { expected };
            let mut data = Vec::new();
            let result = esp_periph::gdma::gather_out(&mut LcdDmaOut { bus: self, channel }, limit + 1, &mut data);
            let valid = !data.is_empty() && data.len() <= limit
                && (user & (1 << 13) != 0 || data.len() == expected)
                && (!wide || data.len().is_multiple_of(2));
            match result {
                Ok(next) if valid => {
                    let out = &mut self.periph.gdma.out[channel];
                    out.desc = next;
                    out.running = false;
                    out.buf_pos = 0;
                    if next == 0 { out.int_raw |= 1 << 3; }
                }
                _ => { self.fail_dma_out(channel); self.irq_dirty = true; return; }
            }
            if user & (1 << if wide { 22 } else { 19 }) != 0 {
                for pair in data.as_chunks_mut::<2>().0 { pair.swap(0, 1); }
            }
            if user & (1 << 21) != 0 {
                for byte in &mut data { *byte = byte.reverse_bits(); }
                if wide { for pair in data.as_chunks_mut::<2>().0 { pair.swap(0, 1); } }
            }
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            // ESP-IDF v5.5.4 gpio_sig_map.h LCD_CS/WR and LCD_DATA_OUT0..15.
            let mask = |signal| routes.output_pins(signal).fold(0, |mask, pin| mask | (1 << pin));
            let pins = esp_soc::board::LcdI80Pins {
                data: std::array::from_fn(|index| mask(133 + index as u32)),
                write: mask(154), select: mask(132), dc: mask(153), width: if wide { 16 } else { 8 },
            };
            self.board.lcd_i80_data(pins, &data);
        }
        self.periph.lcd_cam.lcd_user &= !(1 << 27);
        self.periph.lcd_cam.int_raw |= 1 << 1; // LCD_TRANS_DONE
        self.irq_dirty = true;
    }

    /// IDF v5.5.4 components/soc/esp32s3/include/soc/gdma_channel.h:21: trigger 9.
    /// Error bit: register/soc/rmt_reg.h:1650-1656. GDMA writeback/owner:
    /// register/soc/gdma_reg.h:585-618; OUT interrupts:649-678.
    /// Descriptor fields: components/hal/include/hal/dma_types.h:23-32.
    /// Stage a finite RMT DMA transaction on register writes. No idle tick pump.
    /// Descriptor reads reuse the existing bounded walker and unpriced bus access.
    /// With CH3 DMA_ACCESS_EN set, CH3 CONF0 and writes to a running trigger-9 GDMA OUT
    /// channel stage the transaction.
    #[cold]
    #[inline(never)]
    pub(super) fn rmt_dma_write(&mut self, a: u32, v: u32) {
        let stage = match a >> 12 {
            0x60016 => a & 0xfff == 0x2c,
            0x6003f => {
                let channel = ((a & 0xfff) / crate::periph::GDMA_CH_STRIDE) as usize;
                let Some(c) = self.periph.gdma.out.get(channel) else { return; };
                let off = (a & 0xfff) % crate::periph::GDMA_CH_STRIDE;
                // IDF v5.5.4 soc/esp32s3/register/soc/gdma_reg.h:
                // OUT_RST (OUT_CONF0 bit 0), OUTLINK_START bit 21, RESTART bit 22.
                // Reset self-clears in GDMA, so inspect the written value. A fresh
                // START owns its new link; only continuation keeps the saved node.
                if c.peri_sel == 9 && ((off == 0x60 && v & 1 != 0) || (off == 0x80 && v & (1 << 21) != 0)) {
                    self.periph.rmt.clear_dma_resume();
                }
                c.running && c.peri_sel == 9
            }
            _ => false,
        };
        if stage { self.stage_rmt_dma(); }
    }
    /// Stage TX3 symbols through the shared OUT gather, one SUC_EOF node at a time.
    /// IDF v5.5.5 components/esp_driver_rmt/src/rmt_tx.c:79-95,693-701 and 1105-1132 feed long
    /// frames through a two-node ring (SUC_EOF on both nodes) refilled from the OUT_EOF callback
    /// and continued with gdma_append (OUT_LINK RESTART). Staging is instantaneous, so it reaches
    /// a node the callback has not refilled yet, where real hardware is still held back by the
    /// RMT FIFO: such a CPU-owned node waits for the next append instead of faulting, and
    /// RESTART resumes after the last staged node.
    fn stage_rmt_dma(&mut self) {
        let Some(ch) = self.periph.gdma.out_channel_for(9) else { return; };
        let resume = self.periph.rmt.dma_resume();
        if resume != 0 { self.periph.gdma.out[ch].desc = resume; }
        let limit = RMT_DMA_SYMBOL_LIMIT.saturating_sub(self.periph.rmt.dma_fifo_len()) * 4;
        // Ask for one byte more than fits: `RmtDmaOut` accepts whole symbols only, so a chain
        // longer than the queue's room fails as a misaligned length instead of being cut.
        let mut bytes = Vec::new();
        match esp_periph::gdma::gather_out(&mut RmtDmaOut { bus: self, channel: ch }, limit + 1, &mut bytes) {
            Ok(next) => {
                self.periph.rmt.dma_fifo().extend(bytes.as_chunks::<4>().0.iter().map(|&word| u32::from_le_bytes(word)));
                self.periph.rmt.set_dma_resume(next);
                let c = &mut self.periph.gdma.out[ch];
                c.desc = next;
                if next == 0 { c.running = false; c.int_raw |= 1 << 3; }   // OUT_TOTAL_EOF
            }
            Err(DmaDescriptorFault::NotOwned { descriptor }) if resume != 0 && descriptor == resume && bytes.is_empty() => {}
            _ => {
                self.fail_dma_out(ch);
                self.periph.rmt.int_raw |= 1 << 28;
                self.periph.rmt.clear_dma_fifo();
            }
        }
        self.irq_dirty = true;
    }

    pub(super) fn complete_spi2_dma(&mut self) {
        if let Some((deadline, _)) = &self.spi2_scheduled {
            if self.cycles < *deadline { return; }
            let (_, completion) = self.spi2_scheduled.take().unwrap();
            self.commit_spi2_dma(completion);
            return;
        }
        if self.periph.spi2.dma_tx_pending.is_some() { self.complete_gpspi_dma(2); }
    }

    /// SPI3's DMA data phase, through the GDMA OUT channel of trigger 1
    /// (SOC_GDMA_TRIG_PERIPH_SPI3). Always committed at once: the experimental wire timing
    /// (`spi2_timing`) is SPI2's only.
    #[inline(always)]
    pub(super) fn complete_spi3_dma(&mut self) { if self.periph.spi3.dma_tx_pending.is_some() { self.complete_gpspi_dma(3); } }

    #[inline(never)]
    fn complete_gpspi_dma(&mut self, host: u8) {
        if self.periph.gpspi(host).dma_tx_pending.is_none() {
            return;
        }
        let peri = u32::from(host - 2);                                 // GDMA trigger: SPI2 0, SPI3 1
        let channel = self.periph.gdma.out.iter().zip(&self.spi_tx_fifo).position(|(ch, fifo)| {
            ch.peri_sel == peri && (ch.running || !fifo.bytes.is_empty())
        });
        if channel.is_none() && !self.periph.gdma.out.iter().any(|c| c.peri_sel == peri && c.desc != 0) {
            let spi = self.periph.gpspi(host);
            let duplex_rx = spi.read(0x10) & ((1 << 28) | 1) == ((1 << 28) | 1)
                && spi.read(0x30) & (1 << 27) != 0
                && self.periph.gdma.in_channel_for(peri).is_some_and(|i| self.periph.gdma.inp[i].desc != 0);
            let spi = self.periph.gpspi_mut(host);
            if duplex_rx {
                // ESP-IDF v5.4.2 spi_master.c enables both lines for a full-duplex
                // receive, but starts only the GDMA IN link. DMA_TX_ENA may
                // remain set from the preceding write. The command, address
                // and receive clocks still run with no outgoing data buffer.
                spi.complete_dma_tx(&[]);
            } else {
                // Abort DMA without a bound link. A stopped link with a
                // descriptor remains bound and can be restarted.
                spi.fail_dma_tx();
            }
            self.irq_dirty = true;
            return;
        }
        match self.spi2_dma_completion(host, channel) {
            Ok(Some(completion)) => {
                if host == 2 && self.spi2_timing {
                    // Rough wire-time floor, assuming the normal 80 MHz SPI source.
                    // Payload is snapshotted at submission; no progressive SRAM reads yet.
                    let cycles = self.periph.spi2.wire_source_cycles() * (crate::periph::CPU_HZ / 80_000_000);
                    self.spi2_scheduled = Some((self.cycles.saturating_add(cycles), completion));
                    // Collection reads descriptor words through the bus, and one may be another
                    // device's register (mmio-s1 compares only SPI2/GDMA sources; review blocker).
                    self.irq_dirty = true;
                } else {
                    self.commit_spi2_dma(completion);
                }
            }
            Ok(None) => {}
            Err(fault) => {
                if let Some(channel) = channel {
                    self.fail_spi2_dma(host, channel, fault);
                }
            }
        }
    }

    fn commit_spi2_dma(&mut self, completion: Spi2DmaCompletion) {
        for (descriptor, control) in completion.descriptor_writebacks {
            if let Err(fault) = self.write32_unpriced(descriptor, control) {
                self.fail_spi2_dma(completion.host, completion.channel, DmaDescriptorFault::Writeback { descriptor, fault });
                return;
            }
        }
        self.spi_tx_fifo[completion.channel] = completion.fifo;
        // Publish only this transfer's effects, not a stale copy of writable registers
        // or interrupt status that software may have cleared while it was on the wire.
        let channel = &mut self.periph.gdma.out[completion.channel];
        channel.desc = completion.desc;
        channel.buf_pos = completion.buf_pos;
        // Descriptor progress publishes as captured, but an OUT_LINK STOP during the
        // wire delay must keep the channel stopped: completion never resurrects it.
        channel.running = channel.running && completion.running;
        if let Some(descriptor) = completion.eof_desc { channel.eof_desc = descriptor; }
        channel.int_raw |= completion.raised_interrupts;
        self.periph.gpspi_mut(completion.host).complete_dma_tx(&completion.payload);
        self.irq_dirty = true;
    }

    fn fail_spi2_dma(&mut self, host: u8, channel: usize, fault: DmaDescriptorFault) {
        if self.periph.gpspi(host).log { eprintln!("[spi{host}] DMA descriptor fault: {fault:?}"); }
        if host == 2 { self.spi2_dma_fault = Some(fault); } else { self.spi3_dma_fault = Some(fault); }
        self.spi_tx_fifo[channel] = SpiTxFifo::default();
        let gdma = &mut self.periph.gdma.out[channel];
        gdma.running = false;
        gdma.int_raw |= 1 << 2;                                         // OUT_DSCR_ERR
        self.periph.gpspi_mut(host).fail_dma_tx();
        self.irq_dirty = true;
    }

    // EX255: every device flush and register write services both GP-SPI hosts, almost always
    // with nothing queued. Test that inline; the out-of-line body keeps its own checks.
    #[inline(always)]
    pub(super) fn deliver_spi2_transfer(&mut self) { if self.periph.spi2.has_pending_transfer() { self.deliver_gpspi_transfer(2); } }
    /// The same for SPI3 (the board's `host` 3).
    #[inline(always)]
    pub(super) fn deliver_spi3_transfer(&mut self) { if self.periph.spi3.has_pending_transfer() { self.deliver_gpspi_transfer(3); } }

    #[inline(never)]
    fn deliver_gpspi_transfer(&mut self, host: u8) {
        if self.periph.gpspi(host).dma_tx_pending.is_some() {
            return;
        }
        let Some(transfer) = self.periph.gpspi_mut(host).take_transfer() else { return };
        // Chip select and command/data lines are GPIOs. The board must see their preceding edges
        // before it receives the transaction.
        if !self.periph.gpio.changes.is_empty() {
            let changes = &self.periph.gpio.changes;
            if let Some(events) = &mut self.gpio_events {
                for &(pin, level) in changes {
                    events.push((self.cycles, pin, level));
                }
            }
            self.board.gpio_output_at(self.cycles, changes, self.periph.gpio.enable, self.periph.gpio.out);
            self.periph.gpio.changes.clear();
        }
        let pins = if host == 2 { self.spi2_pins.take() } else { self.spi3_pins.take() };
        let rx = if let Some(pins) = pins {
            self.board.spi_transfer_pins(host, pins, &transfer.tx, transfer.rx_len)
        } else {
            self.board.spi_transfer(host, &transfer.tx, transfer.rx_len)
        };
        let spi = self.periph.gpspi_mut(host);
        spi.finish_transfer(transfer, &rx);
        // IDF v5.5.4 esp32s3 soc/spi_reg.h (DMA_RX_ENA) and gdma_channel.h
        // (SPI2/3 triggers 0/1). Finish at the SPI data-phase length even when
        // the last descriptor is larger than the transfer.
        if let Some(data) = spi.dma_rx.take() {
            if let Some(channel) = self.periph.gdma.in_channel_for(u32::from(host - 2)) {
                let _ = self.scatter_dma_in(channel, &data, Some(data.len() as u32), false);
            }
        }
    }

    /// Collect one GP-SPI data phase (`host` 2 or 3) and its GDMA
    /// completion without partially committing a malformed descriptor chain.
    fn spi2_dma_completion(&mut self, host: u8, channel_index: Option<usize>) -> Result<Option<Spi2DmaCompletion>, DmaDescriptorFault> {
        let Some(bits) = self.periph.gpspi(host).dma_tx_pending else { return Ok(None) };
        let Some(channel_index) = channel_index else { return Ok(None) };
        let wanted = (bits as usize).div_ceil(8);
        let mut payload = Vec::with_capacity(wanted);
        let mut visited = HashSet::new();
        let mut channel = self.periph.gdma.out[channel_index];
        channel.int_raw = 0; // Accumulate only new completion events.
        let mut descriptor_writebacks = Vec::new();
        let mut walk = DescriptorWalk::new(SPI2_DMA_DESCRIPTOR_STEP_BUDGET);
        let mut fifo = self.spi_tx_fifo[channel_index].clone();
        payload.extend(fifo.bytes.drain(..wanted.min(fifo.bytes.len())));
        let reached_eof = fifo.bytes.is_empty() && fifo.ends_at_eof;
        if fifo.bytes.is_empty() {
            channel.int_raw |= fifo.pop_interrupts;
            fifo = SpiTxFifo::default();
        }
        let mut eof_desc = None;
        while !reached_eof && payload.len() < wanted {
            let current = channel;
            if !current.running || current.desc == 0 {
                break;
            }
            let (control, descriptor) = walk.read(self, current.desc)?;
            if !visited.insert(current.desc) {
                return Err(DmaDescriptorFault::Cycle { descriptor: current.desc });
            }
            let length = descriptor.length;
            if !descriptor.owner_dma {
                return Err(DmaDescriptorFault::NotOwned { descriptor: current.desc });
            }
            let (buffer, next, eof) = (descriptor.buf, descriptor.next, descriptor.eof);
            let remaining = length.saturating_sub(current.buf_pos) as usize;
            if remaining != 0 {
                let count = remaining.min(wanted - payload.len());
                let address = buffer.wrapping_add(current.buf_pos);
                self.append_mapped_bytes(address, count, &mut payload).map_err(|(address, fault)| DmaDescriptorFault::BufferRead {
                    descriptor: current.desc,
                    address,
                    fault,
                })?;
                channel.buf_pos += count as u32;
                if count < remaining {
                    // Keep the guest-visible cursor and DMA ownership of non-EOF nodes
                    // until the next data phase consumes them. An EOF node can retire
                    // early only when its remaining bytes fit in the TX FIFO.
                    if !eof { break; }
                    // Collapse the three FIFO levels into one queue at the data-phase boundary.
                    // Read ahead only from mapped memory; an invalid tail is reported if requested.
                    let take = (remaining - count).min(GDMA_TX_FIFO_CAPACITY);
                    let tail = buffer.wrapping_add(channel.buf_pos);
                    if let Some(entry) = self.lookup(tail).filter(|entry| take <= (entry.hi - tail) as usize) {
                        let offset = entry.off as usize + (tail - entry.lo) as usize;
                        if let Some(bytes) = self.buf(entry.src as u8).get(offset..offset + take) {
                            fifo.bytes.extend_from_slice(bytes);
                            channel.buf_pos += take as u32;
                        }
                    }
                    if channel.buf_pos < length {
                        break;
                    }
                }
            }
            if channel.conf0 & (1 << 2) != 0 {
                let writable = current.desc.checked_add(4).is_some_and(|end| {
                    self.lookup(current.desc).is_some_and(|entry| entry.writable != 0 && end <= entry.hi)
                });
                if !writable {
                    return Err(DmaDescriptorFault::Writeback { descriptor: current.desc, fault: Fault::Prohibited });
                }
                descriptor_writebacks.push((current.desc, control & !(1 << 31)));
            }
            channel.int_raw |= 1 << 0;
            let mut end_interrupts = 0;
            if eof {
                end_interrupts |= OUT_EOF;
                eof_desc = Some(current.desc);
            }
            if next == 0 {
                channel.running = false;
                channel.desc = 0;
                end_interrupts |= OUT_TOTAL_EOF;
            } else {
                channel.desc = next;
                channel.buf_pos = 0;
            }
            fifo.ends_at_eof = eof && !fifo.bytes.is_empty();
            if !fifo.bytes.is_empty() && channel.conf0 & OUT_EOF_ON_POP != 0 {
                fifo.pop_interrupts = end_interrupts;
            } else {
                channel.int_raw |= end_interrupts;
            }
            if eof {
                break;
            }
            if payload.len() == wanted {
                break;
            }
        }
        if payload.len() != wanted {
            return Err(DmaDescriptorFault::PayloadTooShort { expected: wanted, actual: payload.len() });
        }
        Ok(Some(Spi2DmaCompletion {
            host, channel: channel_index, desc: channel.desc, buf_pos: channel.buf_pos,
            running: channel.running,
            eof_desc,
            raised_interrupts: channel.int_raw, fifo, descriptor_writebacks, payload,
        }))
    }

    /// Append a memory range a mapping at a time. Peripheral and unmapped addresses use the
    /// ordinary byte read so their access semantics and first-fault bookkeeping stay unchanged.
    fn append_mapped_bytes(&mut self, mut address: u32, mut count: usize, out: &mut Vec<u8>) -> Result<(), (u32, Fault)> {
        while count != 0 {
            if !Self::is_periph(address) {
                if let Some(entry) = self.lookup(address) {
                    let take = count.min(entry.hi.wrapping_sub(address) as usize);
                    if take != 0 {
                        let offset = entry.off as usize + address.wrapping_sub(entry.lo) as usize;
                        if let Some(bytes) = self.buf(entry.src as u8).get(offset..offset + take) {
                            out.extend_from_slice(bytes);
                            address = address.wrapping_add(take as u32);
                            count -= take;
                            continue;
                        }
                    }
                }
            }
            match self.read8_unpriced(address) {
                Ok(byte) => out.push(byte),
                Err(fault) => return Err((address, fault)),
            }
            address = address.wrapping_add(1);
            count -= 1;
        }
        Ok(())
    }

    // ESP-IDF v5.4.2 gpio_sig_map.h: I2S0 BCK/WS TX 22/24 and RX 26/27;
    // I2S1 TX 28/29 and RX 31/32. The master supplies both clocks in duplex mode.
    fn i2s_clock_signals(port: usize, rx_master: bool) -> [usize; 2] {
        match (port, rx_master) { (0, false) => [22, 24], (0, true) => [26, 27],
                                 (_, false) => [28, 29], (_, true) => [31, 32] }
    }

    fn dma_i2s_rx(&mut self, cycles: u64, port: u32) {
        let Some(ch) = self.periph.gdma.in_channel_for(3 + port) else { return };
        let mut signals = esp_periph::i2s::RxSignals { data: if port == 0 { 25 } else { 30 }, clock: Self::i2s_clock_signals(port as usize, true), input_select_bit: 7, output_mask: 0x3ff };
        let lanes = self.board.i2s_codecs().filter(|c| [c.mic_port, c.port].contains(&(port as usize))).map_or([true; 2], |c| {
            let i2s = if port == 0 { &self.periph.i2s0 } else { &self.periph.i2s1 };
            signals.clock = Self::i2s_clock_signals(port as usize, !i2s.rx_slave());
            let [bck, ws] = signals.clock;
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            if routes.matrix_output(c.bck as usize, bck as u32)
                && routes.matrix_output(c.ws as usize, ws as u32)
                && routes.matrix_input(signals.data) == Some(c.din)
                && c.mck.is_none_or(|pin| routes.matrix_output(pin as usize, if port == 0 { 23 } else { 21 })) {
                c.mic_lanes
            } else { [false; 2] }
        });
        let lanes = self.board.pdm_mic().map_or(lanes, |(clock, data)| {
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            let active = port == 0 && self.periph.i2s0.rx_pdm() && !self.periph.i2s0.rx_slave()
                && routes.matrix_output(clock as usize, signals.clock[1] as u32)
                && routes.matrix_input(signals.data) == Some(data);
            [active; 2]
        });
        let mut bank = self.periph.i2s0.take_pcm_bank();
        let i2s = if port == 0 { &mut self.periph.i2s0 } else { &mut self.periph.i2s1 };
        let bytes = i2s.receive_with_lanes((cycles, self.cycles), port == 0, &self.periph.gpio, signals, bank.as_deref_mut(), lanes);
        let eof = i2s.read(0x64);
        self.periph.i2s0.restore_pcm_bank(bank);
        let _ = self.scatter_dma_in(ch, &bytes, Some(eof), false);
        let i2s = if port == 0 { &mut self.periph.i2s0 } else { &mut self.periph.i2s1 };
        i2s.recycle_rx_buffer(bytes);
    }

    /// Move I2S TX data out of, and RX data into, DMA descriptors at the sample rate. One cached
    /// flag per controller gates both directions, so an idle controller costs what TX alone did.
    pub(super) fn dma_i2s_step(&mut self, cycles: u64) {
        if self.periph.i2s0.poll_active() { self.dma_i2s_port(cycles, 0); }
        if self.periph.i2s1.poll_active() { self.dma_i2s_port(cycles, 1); }
    }

    #[inline(never)]
    fn dma_i2s_port(&mut self, cycles: u64, which: usize) {
        self.dma_i2s_one(cycles, which);
        let i2s = if which == 0 { &self.periph.i2s0 } else { &self.periph.i2s1 };
        if i2s.rx_running() { self.dma_i2s_rx(cycles, which as u32); }
    }

    /// Move I2S TX data for controller `which` (0 = I2S0 on GDMA trigger 3, 1 = I2S1 on trigger 4).
    fn dma_i2s_one(&mut self, cycles: u64, which: usize) {
        let (frames, bpf, sample_bytes) = { let i2s = if which == 0 { &mut self.periph.i2s0 } else { &mut self.periph.i2s1 }; (i2s.frames_due(cycles), i2s.bytes_per_frame as usize, i2s.sample_bytes()) };
        if frames == 0 || bpf == 0 { return; }
        let Some(ch) = self.periph.gdma.out_channel_for(if which == 0 { 3 } else { 4 }) else { return };
        let buzzer = self.board.i2s_buzzer_pin().filter(|_| self.board.i2s_buzzer_packed_stereo() && sample_bytes == 2 && bpf == 4);
        let buzzer_routed = buzzer.is_some_and(|pin|
            esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux)
                .matrix_output(pin as usize, if which == 0 { 25 } else { 30 }));
        let rate = if which == 0 { self.periph.i2s0.sample_rate } else { self.periph.i2s1.sample_rate };
        let mut need = frames as usize * bpf;
        let mut samples: Vec<i16> = Vec::new();
        let mut walk = DescriptorWalk::new(GDMA_DESCRIPTOR_STEP_BUDGET);
        'transfer: while need > 0 {
            let c = self.periph.gdma.out[ch];
            if !c.running || c.desc == 0 { break; }
            let Ok((_, d)) = walk.read(self, c.desc) else { self.fail_dma_out(ch); break };
            let remaining = d.length.saturating_sub(c.buf_pos) as usize;
            if remaining == 0 {
                // descriptor complete: hand back to software, raise EOF/DONE, advance
                let ch_ref = &mut self.periph.gdma.out[ch];
                if ch_ref.conf0 & (1 << 2) != 0 { let dw0 = self.read32_unpriced(d.addr).unwrap_or(0) & !(1 << 31); let _ = self.write32_unpriced(d.addr, dw0); }   // AUTO_WRBACK: owner -> cpu
                let ch_ref = &mut self.periph.gdma.out[ch];
                self.irq_dirty = true;
                ch_ref.int_raw |= 1 << 0;                                                     // OUT_DONE
                if d.eof { ch_ref.int_raw |= 1 << 1; ch_ref.eof_desc = d.addr; }             // OUT_EOF
                if d.next == 0 { ch_ref.running = false; ch_ref.desc = 0; ch_ref.int_raw |= 1 << 3; break; }   // OUT_TOTAL_EOF
                ch_ref.desc = d.next; ch_ref.buf_pos = 0;
                continue;
            }
            let take = remaining.min(need);
            let start = d.buf.wrapping_add(c.buf_pos);
            // PCM capture selects the first slot. The single-bit route uses both
            // 16-bit slots of each I2S frame as one 32-bit delta-sigma sample.
            let mut i = 0usize;
            while i + bpf <= take {
                let addr = start.wrapping_add(i as u32);
                let sample = if buzzer_routed {
                    self.read32_unpriced(addr).map(|word| {
                        let voltage = (word.count_ones() as f32 - 16.0) * 2048.0;
                        let gain = std::f32::consts::TAU * 200.0 / (rate as f32 + std::f32::consts::TAU * 200.0);
                        let out = voltage - self.periph.buzzer_dc;
                        self.periph.buzzer_dc += gain * out;
                        out.round() as i16
                    })
                } else if buzzer.is_some() {
                    Ok(0)
                } else if sample_bytes == 1 {
                    self.read8_unpriced(addr).map(|v| (v as i8 as i16) << 8)
                } else {
                    self.read16_unpriced(addr.wrapping_add((sample_bytes - 2) as u32)).map(|v| v as i16)
                };
                let Ok(sample) = sample else { self.fail_dma_out(ch); break 'transfer };
                samples.push(sample);
                i += bpf;
            }
            self.periph.gdma.out[ch].buf_pos += take as u32;
            need -= take;
        }
        if samples.is_empty() { return; }
        if let Some(codecs) = self.board.i2s_codecs() {
            if which != codecs.port { return; }
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            let i2s = if which == 0 { &self.periph.i2s0 } else { &self.periph.i2s1 };
            let [bck, ws] = Self::i2s_clock_signals(which, i2s.tx_slave());
            let gain = if routes.matrix_output(codecs.bck as usize, bck as u32)
                && routes.matrix_output(codecs.ws as usize, ws as u32)
                && routes.matrix_output(codecs.dout as usize, if which == 0 { 25 } else { 30 }) { codecs.speaker_gain } else { 0.0 };
            if gain == 0.0 { samples.fill(0); }
            else if gain != 1.0 { for sample in &mut samples { *sample = (f32::from(*sample) * gain).round() as i16; } }
        }
        if let Some(pin) = self.board.i2s_buzzer_pin().filter(|_| !self.board.i2s_buzzer_packed_stereo()) {
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            if !routes.matrix_output(pin as usize, if which == 0 { 25 } else { 30 }) { return; }
            let rate = if which == 0 { self.periph.i2s0.sample_rate } else { self.periph.i2s1.sample_rate };
            self.board.i2s_buzzer_audio(rate, &mut samples);
        }
        let i2s = if which == 0 { &mut self.periph.i2s0 } else { &mut self.periph.i2s1 };
        i2s.frames_out += samples.len() as u64;
        i2s.pcm.extend_from_slice(&samples);
    }

    fn fail_dma_out(&mut self, ch: usize) {
        self.periph.gdma.out[ch].running = false;
        self.periph.gdma.out[ch].int_raw |= 1 << 2; // OUT_DSCR_ERR
        self.irq_dirty = true;
    }

    /// Copy `n` guest bytes for the memory-to-memory engine, a word at a time where both ends are aligned.
    pub(super) fn dma_copy(&mut self, src: u32, dst: u32, n: u32) -> Result<(), M2mFault> {
        // EX170: whole mapping runs with one memmove while both ends are plain host-backed memory.
        // Anything else (MMIO, unmapped, read-only destination, forward-overlapping ranges) leaves
        // the rest to the word loop below, which continues from `i` with its own fault position.
        let mut i = self.dma_copy_runs(src, dst, n);
        if i == n { return Ok(()); }
        if (src | dst) & 3 == 0 {
            while i + 4 <= n {
                let v = self.read32_unpriced(src.wrapping_add(i)).map_err(|_| M2mFault::Source)?;
                self.write32_unpriced(dst.wrapping_add(i), v).map_err(|_| M2mFault::Destination)?;
                i += 4;
            }
        }
        while i < n {
            let v = self.read8_unpriced(src.wrapping_add(i)).map_err(|_| M2mFault::Source)?;
            self.write8_unpriced(dst.wrapping_add(i), v).map_err(|_| M2mFault::Destination)?;
            i += 1;
        }
        Ok(())
    }

    /// The plain per-word copy that `dma_copy` must stay indistinguishable from.
    #[cfg(test)]
    pub(super) fn dma_copy_reference(&mut self, src: u32, dst: u32, n: u32) -> Result<(), M2mFault> {
        let mut i = 0u32;
        if (src | dst) & 3 == 0 {
            while i + 4 <= n {
                let v = self.read32_unpriced(src.wrapping_add(i)).map_err(|_| M2mFault::Source)?;
                self.write32_unpriced(dst.wrapping_add(i), v).map_err(|_| M2mFault::Destination)?;
                i += 4;
            }
        }
        while i < n {
            let v = self.read8_unpriced(src.wrapping_add(i)).map_err(|_| M2mFault::Source)?;
            self.write8_unpriced(dst.wrapping_add(i), v).map_err(|_| M2mFault::Destination)?;
            i += 1;
        }
        Ok(())
    }

    /// Copy the leading part of an M2M span a mapping run at a time and return how many bytes were
    /// done. A run is taken only when the word loop would have produced the same bytes: both ends
    /// inside one mapping each, destination writable, and the host ranges either disjoint or with
    /// the destination below the source (where a forward copy equals memmove). Page versions get
    /// exactly the bumps the per-word (aligned) or per-byte writes would have made.
    fn dma_copy_runs(&mut self, src: u32, dst: u32, n: u32) -> u32 {
        let words = (src | dst) & 3 == 0;
        let mut i = 0u32;
        while i < n {
            let (s, d) = (src.wrapping_add(i), dst.wrapping_add(i));
            if Self::is_periph(s) || Self::is_periph(d) { break; }
            let Some(se) = self.lookup(s) else { break };
            let Some(de) = self.lookup(d) else { break };
            if de.writable == 0 { break; }
            let mut take = (n - i).min(se.hi - s).min(de.hi - d);
            // The word loop hands the unaligned tail to byte writes, which bump differently: keep
            // runs word-sized here and let the last 1..3 bytes go through the byte loop below.
            if words { take &= !3; }
            if take == 0 { break; }
            let (so, dof) = (se.off as usize + (s - se.lo) as usize, de.off as usize + (d - de.lo) as usize);
            let len = take as usize;
            if so + len > self.buf(se.src as u8).len() || dof + len > self.buf(de.src as u8).len() { break; }
            if se.src == de.src && dof > so && dof < so + len { break; }      // forward copy would re-read its own output
            let sp = self.buf(se.src as u8).as_ptr();
            let dp = self.buf_mut(de.src as u8).as_mut_ptr();
            // SAFETY: both ranges were bounds-checked against their buffers above; `copy` is memmove.
            unsafe { std::ptr::copy(sp.add(so), dp.add(dof), len); }
            // EX110: the per-word reference path bumps through `write*_access`, which skips a
            // destination no decoded code depends on; the run copy must skip exactly the same.
            if de.code != 0 { self.bump_run(de.vbase, (d - de.lo) as usize, len, words); }
            i += take;
        }
        i
    }

    /// The page-version bumps of `len` bytes written at `off` as aligned words or as single bytes:
    /// one per write on the write's page, and one on the previous page for each write that starts
    /// in the first three bytes of a page (see `bump`).
    fn bump_run(&mut self, vbase: u32, off: usize, len: usize, words: bool) {
        const SHIFT: usize = xtensa_lx7::bus::VPAGE_SHIFT as usize;
        const SIZE: usize = 1 << SHIFT;
        let (mut at, end) = (off, off + len);
        while at < end {
            let page_end = ((at >> SHIFT) + 1) << SHIFT;
            let stop = end.min(page_end);
            let p = vbase as usize + (at >> SHIFT);
            let in_page = at & (SIZE - 1);
            let (writes, early) = if words { ((stop - at) / 4, usize::from(in_page == 0)) }
                                  else { (stop - at, (emu_core::bus::PREV_PAGE_BYTES as usize).saturating_sub(in_page).min(stop - at)) };
            self.page_ver[p] = self.page_ver[p].wrapping_add(writes as u32);
            if early != 0 && p > 0 { self.page_ver[p - 1] = self.page_ver[p - 1].wrapping_add(early as u32); }
            self.touched(p.saturating_sub(1), p);
            at = stop;
        }
    }

    /// Memory-to-memory GDMA: a channel pair whose IN side has MEM_TRANS_EN set copies its OUT
    /// descriptor chain into its IN chain — the transaction-based `esp_async_memcpy` of IDF v5.4,
    /// which starts both channels for each copy. The copy lands in one scheduling round, no
    /// transfer timing, and the descriptors are written back the way the engine does it: the IN
    /// side gets each buffer's length, owner back to the CPU and SUC_EOF where the OUT chain's
    /// EOF fell, so the driver's EOF callback finds its transaction through IN_SUC_EOF_DES_ADDR.
    ///
    /// A descriptor the CPU still owns parks that side with its DSCR_ERR raised until software
    /// hands it over, and the copy resumes where it stopped. A fault reading a descriptor,
    /// copying or writing back stops that side with DSCR_ERR and writes nothing more back; so
    /// does an unproductive walk longer than `GDMA_DESCRIPTOR_STEP_BUDGET`. Productive copies
    /// yield at the budget and resume from their descriptor positions on the next pump.
    /// Interrupt inputs are marked for re-evaluation only when a channel's state changed.
    pub(super) fn dma_m2m_step(&mut self) {
        use crate::periph::{GdmaInCh, GdmaOutCh};
        const OUT_DONE: u32 = 1 << 0;
        const OUT_EOF: u32 = 1 << 1;
        const OUT_DSCR_ERR: u32 = 1 << 2;
        const OUT_TOTAL_EOF: u32 = 1 << 3;
        const IN_DSCR_ERR: u32 = 1 << 3;
        const IN_DSCR_EMPTY: u32 = 1 << 4;
        const AUTO_WRBACK: u32 = 1 << 2;
        const MEM_TRANS_EN: u32 = 1 << 4;
        let out_state = |c: &GdmaOutCh| (c.int_raw, c.desc, c.buf_pos, c.running, c.eof_desc);
        let in_state = |c: &GdmaInCh| (c.int_raw, c.desc, c.buf_pos, c.running, c.eof_desc);
        for ch in 0..crate::periph::GDMA_CHANNELS {
            let (mut r, mut o) = (self.periph.gdma.inp[ch], self.periph.gdma.out[ch]);
            if !(r.running && o.running && r.conf0 & MEM_TRANS_EN != 0 && r.desc != 0 && o.desc != 0) { continue; }
            let (in_before, out_before) = (in_state(&r), out_state(&o));
            let mut copied = false;
            let mut walk = DescriptorWalk::new(GDMA_DESCRIPTOR_STEP_BUDGET);
            loop {
                // Resume a legal long copy on the next pump instead of faulting at the work budget.
                if walk.remaining < 2 {
                    if !copied { o.int_raw |= OUT_DSCR_ERR; o.running = false; }
                    break;
                }
                let Ok((out_dw0, od)) = walk.read(self, o.desc) else { o.int_raw |= OUT_DSCR_ERR; o.running = false; break };
                if !od.owner_dma { o.int_raw |= OUT_DSCR_ERR; break; }                 // parked until software hands it over
                let remaining = od.length.saturating_sub(o.buf_pos);
                if remaining > 0 || (od.eof && r.desc != 0) {
                    if r.desc == 0 { r.int_raw |= IN_DSCR_EMPTY; break; }
                    let Ok((in_dw0, id)) = walk.read(self, r.desc) else { r.int_raw |= IN_DSCR_ERR; r.running = false; break };
                    if !id.owner_dma || (remaining > 0 && id.size <= r.buf_pos) { r.int_raw |= IN_DSCR_ERR; break; }
                    let n = remaining.min(id.size.saturating_sub(r.buf_pos));
                    if n > 0 {
                        match self.dma_copy(od.buf.wrapping_add(o.buf_pos), id.buf.wrapping_add(r.buf_pos), n) {
                            Ok(()) => {}
                            Err(M2mFault::Source) => { o.int_raw |= OUT_DSCR_ERR; o.running = false; break; }
                            Err(M2mFault::Destination) => { r.int_raw |= IN_DSCR_ERR; r.running = false; break; }
                        }
                        copied = true;
                        o.buf_pos += n;
                        r.buf_pos += n;
                    }
                    let eof_now = o.buf_pos == od.length && od.eof;
                    if (r.buf_pos == id.size || eof_now) && !r.close(self, in_dw0, id.next, eof_now) {
                        r.int_raw |= IN_DSCR_ERR; r.running = false; break;
                    }
                    if o.buf_pos < od.length { continue; }                                 // the IN buffer filled first
                }
                if o.conf0 & AUTO_WRBACK != 0 && self.write32_unpriced(od.addr, out_dw0 & !(1 << 31)).is_err() {
                    o.int_raw |= OUT_DSCR_ERR; o.running = false; break;
                }
                o.int_raw |= OUT_DONE;
                if od.eof { o.int_raw |= OUT_EOF; o.eof_desc = od.addr; }
                if od.next == 0 { o.int_raw |= OUT_TOTAL_EOF; o.running = false; o.desc = 0; o.buf_pos = 0; break; }
                o.desc = od.next;
                o.buf_pos = 0;
            }
            if r.desc == 0 { r.running = false; }
            let changed = in_state(&r) != in_before || out_state(&o) != out_before;
            self.periph.gdma.inp[ch] = r;
            self.periph.gdma.out[ch] = o;
            self.irq_dirty |= changed;
        }
    }

    /// Sample a fixed DVP connection at the frame boundary. Signal indices and GPIO
    /// matrix select bit follow ESP-IDF v5.4 esp32s3 gpio_sig_map.h and gpio_reg.h.
    fn camera_is_routed(&self) -> bool {
        let Some(pins) = self.board.camera_dvp_pins() else { return true; };
        // esp32-camera v2.1.4 target/esp32s3/ll_cam.c drives XCLK from CAM_CLK_IDX.
        if let Some(pin) = self.board.camera_xclk_pin() {
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            let routed = routes.matrix_output(pin as usize, 149) ||
                self.periph.ledc.output(&self.periph.gpio, pin).is_some_and(|(hz, duty)|
                    (6_000_000. ..= 27_000_000.).contains(&hz) && (1..65535).contains(&duty));
            if !routed { return false; }
        }
        let signals = [133, 134, 135, 136, 137, 138, 139, 140, 149, 150, 152];
        // The ESP32-S3 esp32-camera driver can invert VSYNC during capture setup.
        pins.into_iter().zip(signals).all(|(pin, signal)| {
            let mask = if signal == 152 { 0xbf } else { 0xff };
            self.periph.gpio.func_in_sel[signal] & mask == 0x80 | u32::from(pin)
        })
    }

    /// Sensor VSYNC precedes capture, allowing the driver to arm GDMA during blanking.
    /// CAM_VSYNC_INT bit 2, CAM_START bit 29 and CAM_VS_EOF_EN bit 8:
    /// ESP-IDF v5.5.4 components/soc/esp32s3/register/soc/lcd_cam_reg.h,
    /// unchanged in v4.4.8 components/soc/esp32s3/include/soc/lcd_cam_reg.h.
    pub(super) fn dma_cam_step(&mut self, cycles: u64) {
        if !self.periph.lcd_cam.cam_clock_active() { return; }
        let before = self.periph.lcd_cam.acc;
        if self.periph.lcd_cam.frame_due(cycles) {
            if self.periph.lcd_cam.cam_ctrl() & (1 << 8) != 0 {
                if let Some(ch) = self.periph.gdma.in_channel_for(5) {
                    self.camera_dma_in(ch, &[], None, true);
                }
            }
            let frame = if self.periph.lcd_cam.cam_active() && self.camera_is_routed() { self.board.camera_frame().map(|(_, _, frame)| frame) } else { None };
            let cam = &mut self.periph.lcd_cam;
            cam.set_cam_frame(frame);
            cam.frame_dropped = false;
            if cam.cam_frame().is_some() {
                cam.int_raw |= 1 << 2;
                cam.frames += 1;
                self.irq_dirty = true;
            }
            return;
        }
        let cam = &mut self.periph.lcd_cam;
        if !cam.running() { return; }
        let Some(frame) = cam.cam_frame().cloned() else { return };
        // Approximate DVP: 5% blanking, then half a period of active pixels.
        let position = |phase: u64| ((phase.saturating_sub(cam.frame_start.saturating_add(cam.frame_cycles / 20)) as u128 * frame.len() as u128 * 2) / cam.frame_cycles.max(1) as u128).min(frame.len() as u128) as usize;
        let end = position(cam.acc);
        // Belt-and-braces: u128 progress is monotonic, so start already cannot exceed end.
        let start = position(before).min(end);
        if start == end { return; }
        // IDF v5.5.4 soc/lcd_cam_reg.h: BIT_ORDER bit 6, 2BYTE_EN bit 24,
        // VH_DE_MODE_EN bit 28, REC_DATA_BYTELEN bits 0..15 (encoded length - 1).
        // These bits also match IDF v4.4.8 soc/lcd_cam_reg.h.
        let ch = self.periph.gdma.in_channel_for(5);
        if cam.cam_ctrl1 & ((1 << 24) | (1 << 28)) != 0 || ch.is_none() {
            if !cam.frame_dropped { cam.dropped += 1; cam.frame_dropped = true; }
            return;
        }
        let eof = (cam.cam_ctrl() & (1 << 8) == 0).then_some((cam.cam_ctrl1 & 0xffff) + 1);
        let reversed;
        let bytes = if cam.cam_ctrl() & (1 << 6) != 0 {
            reversed = frame[start..end].iter().map(|b| b.reverse_bits()).collect::<Vec<_>>();
            &reversed[..]
        } else { &frame[start..end] };
        self.camera_dma_in(ch.unwrap(), bytes, eof, false);
    }

    fn camera_dma_in(&mut self, ch: usize, bytes: &[u8], eof: Option<u32>, finish: bool) {
        let mut channel = self.periph.gdma.inp[ch];
        if !channel.scatter(self, bytes, eof, finish, Self::is_periph) {
            if channel.desc != 0 { channel.fail_receive(&mut self.irq_dirty); }
            channel.running = false;
        }
        self.periph.gdma.inp[ch] = channel;
        self.irq_dirty = true;
    }

    /// Clock the S3 RGB scanout in the same deferred CPU-cycle domain as RMT.
    /// Blanking advances the beam without popping GDMA bytes (TRM v1.8 §29.4.1).
    #[cold]
    pub(super) fn dma_lcd_step(&mut self, cycles: u64) {
        let lcd = &mut self.periph.lcd_cam;
        if !lcd.lcd_running() { return; }
        let phase = lcd.rgb.phase;
        let pclk = lcd.rgb.active.pclk_hz;
        let credit = phase + cycles * pclk;
        let dots = credit / CPU_HZ;
        lcd.rgb.phase = credit % CPU_HZ;
        if dots == 0 { return; }

        let tick_start = self.cycles.saturating_sub(cycles);
        let cycle_at = |elapsed: u64| tick_start + (elapsed * CPU_HZ).saturating_sub(phase).div_ceil(pclk);
        let mut elapsed = 0;
        while elapsed < dots {
            let rgb = &self.periph.lcd_cam.rgb;
            let t = rgb.active;
            let (x, y) = (rgb.x, rgb.y);
            let end = x + u32::try_from((dots - elapsed).min(u64::from(t.next_dot(y, x) - x))).unwrap();
            self.lcd_rgb_levels_at(cycle_at(elapsed), t.signals(y, x));
            let active = t.active_line(y) && (t.hb..t.data_end()).contains(&x);
            if active && t.dout() {
                self.lcd_rgb_pixels((end - x) as usize * t.bytes_per_sample());
            }
            elapsed += u64::from(end - x);
            if active && end == t.data_end() {
                self.finish_lcd_rgb_line(cycle_at(elapsed));
            }
            let rgb = &mut self.periph.lcd_cam.rgb;
            rgb.x = end;
            if end == t.ht {
                rgb.x = 0;
                rgb.y += 1;
                if rgb.y == t.vt {
                    self.finish_lcd_rgb_frame(cycle_at(elapsed));
                    // Timing/clock updates take effect on a frame boundary.
                    // Any fractional credit from a changed clock belongs to the old frame.
                    if !self.periph.lcd_cam.lcd_running() || self.periph.lcd_cam.rgb.active.pclk_hz != pclk { break; }
                }
            }
        }
        let lcd = &self.periph.lcd_cam;
        if lcd.lcd_running() {
            let rgb = &lcd.rgb;
            self.lcd_rgb_levels_at(cycle_at(elapsed), rgb.active.signals(rgb.y, rgb.x));
        }
    }

    fn lcd_rgb_pins(&mut self) -> esp_soc::board::LcdRgbPins {
        *self.periph.lcd_cam.rgb.pins.get_or_insert_with(|| {
            // IDF v5.5.2 soc/esp32s3/include/soc/gpio_sig_map.h.
            let routes = esp_soc::pins::ChipPins::S3.routes(&self.periph.gpio, &self.periph.io_mux);
            let mask = |signal| routes.output_pins(signal).fold(0, |mask, pin| mask | (1 << pin));
            esp_soc::board::LcdRgbPins {
                data: std::array::from_fn(|bit| mask(133 + bit as u32)),
                de: mask(150), hsync: mask(151), vsync: mask(152), pclk: mask(154),
            }
        })
    }

    fn lcd_rgb_levels_at(&mut self, cycle: u64, levels: esp_soc::board::LcdRgbLevels) {
        if self.periph.lcd_cam.rgb.last_levels == Some(levels) { return; }
        self.periph.lcd_cam.rgb.last_levels = Some(levels);
        if self.board.uses_lcd_rgb_pins() {
            let pins = self.lcd_rgb_pins();
            self.board.lcd_rgb_levels(cycle, &pins, levels);
        }
    }

    fn finish_lcd_rgb_line(&mut self, cycle: u64) {
        let rgb = &mut self.periph.lcd_cam.rgb;
        let t = rgb.active;
        let mut line = std::mem::take(&mut rgb.line);
        let complete = rgb.line_valid && line.len() == t.width as usize * t.bytes_per_sample();
        rgb.frame_valid &= complete;
        rgb.line_valid = true;
        if complete {
            let wide = t.bytes_per_sample() == 2;
            if t.user & (1 << if wide { 22 } else { 19 }) != 0 {
                for pair in line.as_chunks_mut::<2>().0 { pair.swap(0, 1); }
            }
            if t.user & (1 << 21) != 0 {
                for byte in &mut line { *byte = byte.reverse_bits(); }
                if wide { for pair in line.as_chunks_mut::<2>().0 { pair.swap(0, 1); } }
            }
            if wide { rgb.frame.extend_from_slice(&line); }
        }
        if self.board.uses_lcd_rgb_pins() {
            let pins = self.lcd_rgb_pins();
            let symbols = if complete { &line[..] } else { &[] };
            self.board.lcd_rgb_line(cycle, &pins, (8 * t.bytes_per_sample()) as u8, symbols);
        }
        line.clear();
        self.periph.lcd_cam.rgb.line = line;
    }

    fn finish_lcd_rgb_frame(&mut self, cycle: u64) {
        let lcd = &mut self.periph.lcd_cam;
        let rgb = &mut lcd.rgb;
        let t = rgb.active;
        if t.vb + t.height <= t.vt && t.hb + t.width <= t.ht && t.dout() && rgb.frame_valid {
            if t.bytes_per_sample() == 2 { self.board.lcd_frame(t.width, t.height, &rgb.frame); }
            lcd.lcd_frames += 1;
        }
        // LCD_LL_EVENT_VSYNC_END marks the completed RGB frame. A streaming
        // producer can restart/reconfigure its DMA at this boundary (IDF
        // v5.5.2 esp_lcd_panel_rgb.c). TRANS_DONE terminates finite output.
        lcd.int_raw |= 1;
        let repeat = lcd.ram.read(0x18) & (1 << 25) != 0;
        if !repeat {
            lcd.int_raw |= 1 << 1;
            lcd.lcd_user &= !(1 << 27);
        }
        rgb.next_frame();
        if rgb.active.pclk_hz != t.pclk_hz { rgb.phase = 0; }
        self.irq_dirty = true;
        if !repeat { self.lcd_rgb_levels_at(cycle, t.idle); }
    }

    fn lcd_rgb_pixels(&mut self, want: usize) {
        // Preserve the hardware FIFO lookahead across an RGB GDMA link restart.
        // IDF v5.5.2 esp_lcd_panel_rgb.c: LCD_FIFO_PRESERVE_SIZE_PX (17 halfwords).
        const FIFO_BYTES: usize = 17 * 2;
        self.fill_lcd_rgb_fifo(want + FIFO_BYTES);
        let rgb = &mut self.periph.lcd_cam.rgb;
        let available = want.min(rgb.fifo.len());
        rgb.line_valid &= available == want;
        rgb.line.extend(rgb.fifo.drain(..available));
    }

    fn fill_lcd_rgb_fifo(&mut self, target: usize) {
        let Some(ch) = self.periph.gdma.out_channel_for(5) else { return; };
        let mut want = target.saturating_sub(self.periph.lcd_cam.rgb.fifo.len());
        if want == 0 { return; }
        let mut bytes = std::mem::take(&mut self.periph.lcd_cam.rgb.dma_bytes);
        let mut walk = DescriptorWalk::new(GDMA_DESCRIPTOR_STEP_BUDGET);
        while want > 0 {
            let c = self.periph.gdma.out[ch];
            if c.desc == 0 { break; }
            let Ok((_, d)) = walk.read(self, c.desc) else { self.fail_dma_out(ch); break };
            if c.conf1 & (1 << 12) != 0 && !d.owner_dma {
                self.fail_dma_out(ch);
                break;
            }
            let take = (d.length.saturating_sub(c.buf_pos) as usize).min(want);
            let before = bytes.len();
            if take != 0 && self.append_mapped_bytes(d.buf.wrapping_add(c.buf_pos), take, &mut bytes).is_err() {
                bytes.truncate(before);
                self.fail_dma_out(ch);
                break;
            }
            let out = &mut self.periph.gdma.out[ch];
            out.buf_pos += take as u32;
            want -= take;
            if out.buf_pos == d.length {
                self.irq_dirty = true;
                out.int_raw |= 1;
                if d.eof { out.int_raw |= 1 << 1; out.eof_desc = c.desc; }
                out.desc = d.next;
                out.buf_pos = 0;
                if out.desc == 0 { out.running = false; out.int_raw |= 1 << 3; break; }
            }
        }
        let rgb = &mut self.periph.lcd_cam.rgb;
        rgb.fifo.extend(bytes.drain(..));
        rgb.dma_bytes = bytes;
    }

    fn scatter_dma_in(&mut self, ch: usize, data: &[u8], eof_bytes: Option<u32>, finish: bool) -> Result<(), ()> {
        let mut channel = self.periph.gdma.inp[ch];
        let mut irq_changed = false;
        let result = channel.receive(self, data, eof_bytes, finish, Self::is_periph, &mut irq_changed);
        self.irq_dirty |= irq_changed;
        self.periph.gdma.inp[ch] = channel;
        result.then_some(()).ok_or(())
    }

    /// Feed SHA from its GDMA out channel (peripheral 7). Main's shape, so the step stays
    /// inlined in `tick_impl` without growing its frame; only the gather is shared.
    pub(super) fn sha_dma_step(&mut self) {
        self.periph.sha.dma_pending = false;
        let want = (self.periph.sha.block_num as usize).saturating_mul(self.periph.sha.block_bytes());
        let Some(ch) = self.periph.gdma.out_channel_for(7) else { self.periph.sha.busy = false; return };
        // Direct users can set block_num as well as firmware. Reject oversized work before allocating.
        if want > GDMA_DESCRIPTOR_STEP_BUDGET * 4095 {
            self.fail_dma_out(ch); self.periph.sha.busy = false; return;
        }
        let mut input = Vec::new();
        if esp_periph::gdma::gather_out(&mut CryptoDmaOut { bus: self, channel: ch }, want, &mut input).is_err() || input.len() != want {
            self.fail_dma_out(ch); self.periph.sha.busy = false; return;
        }
        self.periph.sha.hash_dma_input(&input);
        self.periph.sha.busy = false;
        self.irq_dirty = true;
    }

    pub(super) fn aes_dma_step(&mut self) {
        self.periph.aes.dma_pending = false;
        let (Some(out_ch), Some(in_ch)) = (self.periph.gdma.out_channel_for(6), self.periph.gdma.in_channel_for(6)) else {
            self.periph.aes.state = 2; self.periph.aes.int_raw |= 1; self.irq_dirty = true; return;
        };
        let mut input = Vec::new();
        if esp_periph::gdma::gather_out(&mut CryptoDmaOut { bus: self, channel: out_ch }, usize::MAX, &mut input).is_err() {
            self.fail_dma_out(out_ch); self.periph.aes.state = 0; return;
        }
        if self.debug.has("aes") {
            eprintln!("[aes] dma block_mode={} num_blocks={} mode={} bytes={}", self.periph.aes.block_mode, self.periph.aes.num_blocks, self.periph.aes.mode, input.len());
        }
        let output = self.periph.aes.transform_blocks(&input);
        if self.scatter_dma_in(in_ch, &output, Some(output.len() as u32), false).is_err() {
            self.periph.aes.state = 0; return;
        }
        self.periph.aes.state = 2;                                              // DONE
        self.periph.aes.int_raw |= 1;
        self.irq_dirty = true;
    }

}

/// The S3 bus as crypto DMA memory: main's unpriced bus accesses, so descriptors and write-backs
/// that land on registers keep their side effects. Descriptor words feed `DescriptorWalk::read_with`.
struct CryptoDmaOut<'a> { bus: &'a mut SocBus, channel: usize }
impl esp_periph::gdma::OutMemory for CryptoDmaOut<'_> {
    fn out_channel(&mut self) -> &mut esp_periph::GdmaOutCh { &mut self.bus.periph.gdma.out[self.channel] }
    fn word(&mut self, address: u32) -> Result<u32, Fault> { self.bus.read32_unpriced(address) }
    fn append(&mut self, address: u32, count: usize, out: &mut Vec<u8>) -> Result<(), (u32, Fault)> { self.bus.append_mapped_bytes(address, count, out) }
    fn writeback(&mut self, address: u32, value: u32) -> Result<(), Fault> { self.bus.write32_unpriced(address, value) }
}

/// RMT DMA memory: symbol buffers are word arrays in RAM. Descriptors in MMIO and misaligned
/// buffers or lengths are rejected; everything else is the crypto adapter's bus access.
struct RmtDmaOut<'a> { bus: &'a mut SocBus, channel: usize }
impl esp_periph::gdma::OutMemory for RmtDmaOut<'_> {
    fn out_channel(&mut self) -> &mut esp_periph::GdmaOutCh { &mut self.bus.periph.gdma.out[self.channel] }
    fn word(&mut self, address: u32) -> Result<u32, Fault> {
        if SocBus::is_periph(address) { return Err(Fault::Prohibited); }
        self.bus.read32_unpriced(address)
    }
    fn append(&mut self, address: u32, count: usize, out: &mut Vec<u8>) -> Result<(), (u32, Fault)> {
        if address & 3 != 0 || count & 3 != 0 { return Err((address, Fault::Misaligned)); }
        self.bus.append_mapped_bytes(address, count, out)
    }
    fn writeback(&mut self, address: u32, value: u32) -> Result<(), Fault> { self.bus.write32_unpriced(address, value) }
}

/// LCD_CAM DMA follows the common descriptor contract and excludes MMIO descriptors.
struct LcdDmaOut<'a> { bus: &'a mut SocBus, channel: usize }
impl esp_periph::gdma::OutMemory for LcdDmaOut<'_> {
    fn out_channel(&mut self) -> &mut esp_periph::GdmaOutCh { &mut self.bus.periph.gdma.out[self.channel] }
    fn word(&mut self, address: u32) -> Result<u32, Fault> {
        if SocBus::is_periph(address) { return Err(Fault::Prohibited); }
        self.bus.read32_unpriced(address)
    }
    fn append(&mut self, address: u32, count: usize, out: &mut Vec<u8>) -> Result<(), (u32, Fault)> {
        self.bus.append_mapped_bytes(address, count, out)
    }
    fn writeback(&mut self, address: u32, value: u32) -> Result<(), Fault> {
        if SocBus::is_periph(address) { return Err(Fault::Prohibited); }
        self.bus.write32_unpriced(address, value)
    }
}

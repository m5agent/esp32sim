//! CoreS3 M-Bus ES8388 and control expander for the three original Audio Module examples.
use esp_periph::i2c::Reg8Device;
use esp_soc::board::I2sCodecs;
use esp_soc::json::Json;

pub(super) const DAC_ADDRESS: u8 = 0x10;
pub(super) const EXPANDER_ADDRESS: u8 = 0x33;

pub(super) struct AudioModule {
    pub codec: Reg8Device,
    pub expander: Reg8Device,
}

impl Default for AudioModule {
    fn default() -> Self {
        Self {
            // ES8388 rev. 5.0 power and mute resets. UIFlow2 programs both
            // paths through the same codec before starting I2S0.
            codec: Reg8Device::new("es8388", &[(2, 0xc3), (3, 0xfc), (4, 0xc0), (25, 4)]),
            expander: Reg8Device::new("audio-module-expander", &[(0x00, 1), (0x30, 100), (0xff, EXPANDER_ADDRESS)]),
        }
    }
}

impl AudioModule {
    pub fn i2s(&self) -> I2sCodecs {
        let reg = &self.codec.regs;
        let speaker = reg[2] & 0x55 == 0
            && reg[4] & 0xc0 == 0 && reg[4] & 0x3c != 0 && reg[25] & 4 == 0;
        let microphone = self.expander.regs[0] == 1 && reg[2] & 0xaa == 0 && reg[3] & 0xc0 == 0;
        I2sCodecs {
            port: 0, mic_port: 0, bck: 7, ws: 6, mck: Some(0), dout: 13, din: 14,
            speaker_gain: if speaker { 1.0 } else { 0.0 }, mic_lanes: [microphone; 2],
        }
    }

    pub fn state(&self) -> Json {
        let io = self.i2s();
        Json::object([
            ("dac-enabled", Json::Bool(io.speaker_gain > 0.0)),
            ("adc-enabled", Json::Bool(io.mic_lanes[0])),
            ("chip-power", Json::Int(self.codec.regs[2].into())),
            ("adc-power", Json::Int(self.codec.regs[3].into())),
            ("dac-power", Json::Int(self.codec.regs[4].into())),
            ("control-mic", Json::Int(self.expander.regs[0].into())),
            ("headphone-mode", Json::Int(self.expander.regs[0x10].into())),
        ])
    }
}

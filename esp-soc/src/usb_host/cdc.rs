//! CDC-ACM on a configured USB device, shared by the scripted and live host.
use super::{setup_packet, EndpointInfo, UsbError, UsbHost};

pub struct Cdc {
    pub input: EndpointInfo,
    pub output: Option<EndpointInfo>,
}

impl Cdc {
    pub fn open(host: &mut UsbHost<'_>) -> Result<Self, UsbError> {
        let config = host.config.as_ref().ok_or_else(|| UsbError::Protocol("no configured USB device".into()))?;
        let interface = config.interfaces.iter().find(|f| f.class == 0x02 && f.subclass == 0x02)
            .ok_or_else(|| UsbError::Protocol("no CDC-ACM interface".into()))?.number;
        let endpoint = |direction| config.interfaces.iter().filter(|f| f.class == 0x0a)
            .flat_map(|f| &f.endpoints).find(|e| e.address & 0x80 == direction && e.attributes & 3 == 2 && e.mps != 0)
            .copied();
        let input = endpoint(0x80).ok_or_else(|| UsbError::Protocol("missing CDC bulk IN endpoint".into()))?;
        let cdc = Self { input, output: endpoint(0) };
        // CDC PSTN 1.2 §6.3.10 and §6.3.12: 115200 8N1, DTR and RTS asserted.
        let mut coding = 115_200u32.to_le_bytes().to_vec();
        coding.extend([0, 0, 8]);
        host.control(setup_packet(0x21, 0x20, 0, interface.into(), 7), coding)?;
        host.control(setup_packet(0x21, 0x22, 3, interface.into(), 0), Vec::new())?;
        host.say(format_args!("CDC-ACM interface {interface}: DTR+RTS up, reading endpoint {:02x}", cdc.input.address));
        Ok(cdc)
    }

    pub fn write(&self, host: &mut UsbHost<'_>, bytes: Vec<u8>) -> Result<(), UsbError> {
        let output = self.output.ok_or_else(|| UsbError::Protocol("missing CDC bulk OUT endpoint".into()))?;
        host.bulk_out(output.address, output.mps, bytes, 1_000_000_000)
    }

    pub fn read(&self, host: &mut UsbHost<'_>, duration_ns: u64, limit: usize, mut receive: impl FnMut(&[u8])) -> Result<usize, UsbError> {
        let end = host.now_ns().saturating_add(duration_ns);
        let packet_size = usize::from(self.input.mps);
        let mut bytes = 0;
        // Complete each IN request after one packet. A NAK on the next packet
        // must not discard data that the device has already sent and we ACKed.
        // Leave the next packet on the device if the limit cannot fit it whole.
        while limit - bytes >= packet_size && host.now_ns() < end {
            match host.bulk_in(self.input.address, self.input.mps, packet_size, 2_000_000) {
                Ok(data) => { bytes += data.len(); receive(&data); }
                Err(UsbError::Timeout) => {}
                Err(error) => return Err(error),
            }
        }
        Ok(bytes)
    }
}

pub enum ServiceRequest {
    Open,
    Transfer { duration_ns: u64, bytes: Vec<u8> },
    Close,
}

impl ServiceRequest {
    pub fn parse(args: &[&str]) -> Option<Self> {
        match args {
            ["open"] => Some(Self::Open),
            ["close"] => Some(Self::Close),
            ["transfer", millis, hex] if hex.len() <= 512 => {
                let millis = millis.parse::<u64>().ok().filter(|value| (1..=500).contains(value))?;
                let bytes = if *hex == "-" { Vec::new() } else { crate::web::hex_decode(hex)? };
                Some(Self::Transfer { duration_ns: millis * 1_000_000, bytes })
            }
            _ => None,
        }
    }
}

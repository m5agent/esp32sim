//! Private length-prefixed Ethernet stream for an inherited fixture socket.
use crate::soc::SocBus;
use std::io::{self, Read, Write};
use std::os::unix::net::UnixStream;

const MAX_FRAME: usize = 1518;
const MAX_BATCH: usize = 64;
const MAX_PENDING: usize = (MAX_FRAME + 4) * MAX_BATCH;

pub struct FixtureLink {
    stream: UnixStream,
    input: Vec<u8>,
    output: Vec<u8>,
}

impl FixtureLink {
    pub fn new(stream: UnixStream) -> io::Result<Self> {
        stream.peer_addr()?;
        stream.set_nonblocking(true)?;
        Ok(Self { stream, input: Vec::new(), output: Vec::new() })
    }

    pub fn poll(&mut self, bus: &mut impl SocBus) -> io::Result<()> {
        for frame in bus.take_ethernet_frames() {
            if self.output.len() + 4 + frame.len() > MAX_PENDING {
                return Err(io::Error::other("fixture send queue full"));
            }
            self.output.extend_from_slice(&(frame.len() as u32).to_be_bytes());
            self.output.extend_from_slice(&frame);
        }
        if !self.output.is_empty() {
            match self.stream.write(&self.output) {
                Ok(n) => { self.output.drain(..n); }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
                Err(e) => return Err(e),
            }
        }

        let mut data = [0; 4096];
        match self.stream.read(&mut data) {
            Ok(0) => return Err(io::ErrorKind::UnexpectedEof.into()),
            Ok(n) => self.input.extend_from_slice(&data[..n]),
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
            Err(e) => return Err(e),
        }
        let mut at = 0;
        for _ in 0..MAX_BATCH {
            let Some(header) = self.input.get(at..at + 4) else { break };
            let size = u32::from_be_bytes(header.try_into().unwrap()) as usize;
            if !(14..=MAX_FRAME).contains(&size) {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid fixture Ethernet frame size"));
            }
            let end = at + 4 + size;
            let Some(frame) = self.input.get(at + 4..end) else { break };
            // The MAC can reject packets while its relay queue is full or its
            // link is down, just as on the other Ethernet relay transports.
            let _ = bus.receive_ethernet_frame(frame);
            at = end;
        }
        self.input.drain(..at);
        if self.input.len() > MAX_PENDING {
            return Err(io::Error::other("fixture receive queue full"));
        }
        Ok(())
    }
}

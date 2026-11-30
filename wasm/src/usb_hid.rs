//! A local USB host for the original CoreS3 HID device examples.
use esp_periph::usb_otg::UsbLink;
use esp_soc::usb_host::{UsbError, UsbHost, UsbPort};
use super::{Emu, json_escape, machine::MachineApi};

pub(super) struct HidEndpoint { address: u8, max_packet: u16 }

struct Port<'a>(&'a mut dyn MachineApi);

impl UsbPort for Port<'_> {
    fn link(&mut self) -> Option<&mut UsbLink> { self.0.bus().usb_link() }

    fn run_until(&mut self, ns: u64) -> Result<(), String> {
        let target = (u128::from(ns) * self.0.cpu_hz() as u128).div_ceil(1_000_000_000);
        let remaining = target.saturating_sub(self.0.cycles() as u128);
        let cycles = u32::try_from(remaining).map_err(|_| "USB fixture time slice overflow")?;
        if cycles == 0 || self.0.run_slice(cycles) == 0 { Ok(()) }
        else { Err("guest stopped during USB transfer".into()) }
    }

    fn console(&mut self, _text: &str) {}
}

fn enumerate(e: &mut Emu) -> Result<String, String> {
    if e.usb_hid.is_some() { return Err("a USB HID host is already attached".into()); }
    if e.m.bus().usb_link().is_none() { e.m.bus().attach_usb_host(Default::default())?; }
    let mut port = Port(&mut *e.m);
    let mut host = UsbHost::new(&mut port);
    host.enumerate(600_000_000).map_err(|error| error.to_string())?;
    let config = host.config.as_ref().ok_or("no USB configuration")?;
    let endpoint = config.interfaces.iter().filter(|interface| interface.class == 3)
        .flat_map(|interface| &interface.endpoints)
        .find(|endpoint| endpoint.address & 0x80 != 0 && endpoint.attributes & 3 == 3
            && (1..=64).contains(&endpoint.mps))
        .ok_or("no interrupt IN endpoint in the HID interface")?;
    e.usb_hid = Some(HidEndpoint { address: endpoint.address, max_packet: endpoint.mps });
    Ok(format!(r#""endpoint":{},"maxPacket":{}"#, endpoint.address, endpoint.mps))
}

fn poll(e: &mut Emu) -> Result<String, String> {
    let endpoint = e.usb_hid.as_ref().ok_or("no USB HID host attached")?;
    let mut port = Port(&mut *e.m);
    let mut host = UsbHost::new(&mut port);
    let data = match host.bulk_in(endpoint.address, endpoint.max_packet, usize::from(endpoint.max_packet), 30_000_000) {
        Ok(data) => data,
        Err(UsbError::Timeout) => Vec::new(),
        Err(error) => return Err(error.to_string()),
    };
    let report: String = data.iter().map(|byte| format!("{byte:02x}")).collect();
    Ok(format!(r#""reportHex":"{report}""#))
}

fn unplug(e: &mut Emu) -> Result<String, String> {
    let mut port = Port(&mut *e.m);
    let mut host = UsbHost::new(&mut port);
    host.power_off().map_err(|error| error.to_string())?;
    e.usb_hid = None;
    Ok(r#""detached":true"#.into())
}

/// Run a bounded USB host transaction between guest run slices.
///
/// # Safety
/// `e` must be a live emulator with exclusive access during the operation.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_usb_hid_host(e: *mut Emu, action: u32) {
    let e = unsafe { &mut *e };
    let result = if e.booted && e.m.chip() == "esp32s3" && e.m.board_name() == "m5stack-cores3" {
        match action {
            0 => enumerate(e),
            1 => poll(e),
            2 => unplug(e),
            _ => Err("unknown USB HID host action".into()),
        }
    } else {
        Err("USB HID host fixture requires a running CoreS3".into())
    };
    let message = match result {
        Ok(fields) => format!(r#"{{"t":"usb-hid-host","ok":true,{fields}}}"#),
        Err(error) => format!(r#"{{"t":"usb-hid-host","ok":false,"error":"{}"}}"#, json_escape(&error)),
    };
    if let Some(web) = e.m.web() { web.send_text(&message); }
}

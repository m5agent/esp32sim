//! Browser input validation and publication of machine state.
use super::*;
use crate::web::{frame, json_escape};

/// `[[r,g,b],…]` for the web protocol.
fn leds_json(leds: &[[u8; 3]]) -> String {
    leds.iter().map(|c| format!("[{},{},{}]", c[0], c[1], c[2])).collect::<Vec<_>>().join(",")
}

fn display_message(width: u32, height: u32, pixels: &[u16]) -> Vec<u8> {
    let mut message = Vec::with_capacity(5 + pixels.len() * 2);
    message.extend_from_slice(&[1, width as u8, (width >> 8) as u8, height as u8, (height >> 8) as u8]);
    message.extend(pixels.iter().flat_map(|pixel| pixel.to_le_bytes()));
    message
}

fn camera_message(rgb: &[u8]) -> Vec<u8> {
    let mut message = Vec::with_capacity(5 + rgb.len());
    message.extend_from_slice(&[4, 64, 1, 240, 0]); // 320 by 240 preview, little-endian u16
    message.extend_from_slice(rgb);
    message
}

impl<S: Soc> Machine<S> {
    // ------------------------------------------------------------------ web UI
    /// Send display / audio / ring updates to the browser (called ~50x per emulated second).
    pub(super) fn web_push(&mut self) {
        if self.rt.log {
            let now = std::time::Instant::now();
            let (i0, i1) = (self.cores[0].insn_count(), self.cores.get(1).map_or(0, |c| c.insn_count()));
            if let Some(last) = self.rt.log_last {
                let dt = now.duration_since(last).as_secs_f64() * 1e3;
                if dt > 40.0 {
                    let (p0, p1) = (self.cores[0].pc(), self.cores.get(1).map_or(0, |c| c.pc()));
                    eprintln!("[rt] t={:.2}s window took {:.0} ms: core0 {} insns (pc {:08x} {}), core1 {} insns (pc {:08x} {})", self.seconds(), dt,
                              i0 - self.rt.log_insns.0, p0, self.sym(p0), i1 - self.rt.log_insns.1, p1, self.sym(p1));
                }
            }
            self.rt.log_last = Some(now); self.rt.log_insns = (i0, i1);
        }
        let Some(w) = self.web.clone() else { return };
        self.drain_console();
        let board = self.bus.board_ref();
        let ver = board.display_version();
        // Prefer one quiet push interval for pixel streams, but never defer a changed frame
        // twice: continuous drawing must remain visible. This is a UI snapshot, not scanout.
        let changed = ver != self.ws.px_sent;
        let due = changed && (!board.display_quiet_push() || ver == self.ws.px_pending || self.ws.px_deferred);
        self.ws.px_pending = ver;
        self.ws.px_deferred = changed && !due;
        if due && !w.service {
            if let Some((w_, h_, px, _)) = board.display() {
                self.ws.px_sent = ver;
                w.send_binary(&display_message(w_, h_, &px));
            }
        }
        let board = self.bus.board_ref();
        if !w.service && (self.ws.cam_pushed != self.bus.camera_frames() / 20 || !self.ws.cam_sent) {
            if let Some(rgb) = board.camera_preview(320, 240) {
                w.send_binary(&camera_message(&rgb)); self.ws.cam_sent = true;
            }
            self.ws.cam_pushed = self.bus.camera_frames() / 20;
        }
        let stereo = if w.service { self.bus.service_stereo_audio() } else { None };
        let (pcm, rate) = stereo.unwrap_or_else(|| self.bus.audio());
        if pcm.len() > self.ws.audio_sent {
            let chunk = &pcm[self.ws.audio_sent..];
            let mut b = vec![if stereo.is_some() { 8u8 } else { 2u8 }];
            b.extend_from_slice(&rate.to_le_bytes());
            for s in chunk { b.extend_from_slice(&s.to_le_bytes()); }
            w.send_binary(&b);
            self.ws.audio_sent = pcm.len();
        }
        if let Some(tap) = &self.net_tap {
            let live = tap.lock().unwrap().take_live();
            // nobody to show them to: a page that connects later sees the frames from then on
            if w.needs_hello() && w.clients() == 0 { drop(live); } else { for m in live { w.send_binary(&m); } }
        }
        let board = self.bus.board_ref();
        let grids: Vec<(&'static str, Vec<[u8; 3]>, u64)> =
            board.led_grids().into_iter().map(|(id, leds, updates)| (id, leds.to_vec(), updates)).collect();
        self.ws.grid_updates.resize(grids.len(), u64::MAX);
        for (i, (id, leds, updates)) in grids.iter().enumerate() {
            if self.ws.grid_updates[i] == *updates { continue; }
            self.ws.grid_updates[i] = *updates;
            w.send_text(&format!("{{\"t\":\"grid\",\"id\":\"{}\",\"leds\":[{}]}}", id, leds_json(leds)));
        }
        let board = self.bus.board_ref();
        if let Some((leds, updates)) = board.leds() { if updates != self.ws.ring_updates {
            self.ws.ring_updates = updates;
            w.send_text(&format!("{{\"t\":\"ring\",\"leds\":[{}]}}", leds_json(leds)));
        } }
        // snapshot for late-joining clients: backlog, frame, ring
        if w.needs_hello() {
            let mut hello: Vec<Vec<u8>> = Vec::new();
            hello.push(frame(1, format!("{{\"t\":\"serial\",\"src\":\"uart0\",\"data\":\"{}\"}}", json_escape(&String::from_utf8_lossy(&self.console.uart0))).as_bytes()));
            hello.push(frame(1, format!("{{\"t\":\"serial\",\"src\":\"usb\",\"data\":\"{}\"}}", json_escape(&String::from_utf8_lossy(&self.console.usb))).as_bytes()));
            hello.push(frame(1, format!("{{\"t\":\"board\",\"name\":\"{}\",\"chip\":\"{}\"}}", board.name(), S::NAME).as_bytes()));
            if self.net_tap.as_ref().is_some_and(|t| t.lock().unwrap().live_enabled()) { hello.push(frame(1, b"{\"t\":\"netmon\",\"linktype\":1}")); }
            if let Some((w_, h_, px, _)) = board.display() { hello.push(frame(2, &display_message(w_, h_, &px))); }
            if let Some(rgb) = board.camera_preview(320, 240) { hello.push(frame(2, &camera_message(&rgb))); }
            if let Some((leds, _)) = board.leds() { hello.push(frame(1, format!("{{\"t\":\"ring\",\"leds\":[{}]}}", leds_json(leds)).as_bytes())); }
            for (id, leds, _) in board.led_grids() { hello.push(frame(1, format!("{{\"t\":\"grid\",\"id\":\"{}\",\"leds\":[{}]}}", id, leds_json(leds)).as_bytes())); }
            w.set_hello(hello);
        }
        if let Some(([yaw, pitch], packets)) = board.servo_observation() {
            w.send_text(&format!(r#"{{"t":"servo","yaw":{yaw:.4},"pitch":{pitch:.4},"packets":{packets}}}"#));
        }
        w.send_text(&format!("{{\"t\":\"stat\",\"time\":{:.2},\"insns\":{},\"frames\":{},\"display_rotation\":{},\"behind\":{:.2},\"resyncs\":{},\"speed\":{},\"cam\":{},\"gpio_in\":\"{:x}\"}}", self.seconds(), self.insns(), board.display_frames(), board.display_rotation(), self.rt.behind, self.rt.resyncs, self.rt.speed.map_or_else(|| "null".to_string(), |s| format!("{:.3}", s)), self.bus.camera_frames(), self.bus.gpio_input()));
    }

    pub(super) fn poll_camera_input(&mut self) {
        if let Some(input) = &self.camera_input {
            let picture = input.lock().unwrap().take();
            if let Some(picture) = picture {
                if let Err(error) = self.bus.board().set_camera_picture(picture) { eprintln!("[camera] {error}"); }
            }
        }
    }

    // Host input is accepted at run boundaries without advancing device time. The periodic
    // poll remains necessary for native callers that run continuously rather than in slices.
    pub(super) fn web_poll_input(&mut self) {
        self.poll_camera_input();
        let Some(w) = self.web.clone() else { return };
        use crate::json::{parse_json, Json};
        for b in w.poll_incoming_bin() {
            // Type 6 carries a bounded PCM16 WAV into the modeled board's I2S receiver.
            if let Some(wav) = b.strip_prefix(&[6]) {
                let result = (|| {
                    if wav.len() > 2 << 20 { return Err("WAV exceeds 2 MiB".into()); }
                    let codecs = self.bus.board_ref().i2s_codecs().ok_or("board has no modeled microphone")?;
                    let port = self.bus.i2s_input(codecs.mic_port).ok_or("I2S receiver unavailable")?;
                    let (rate, frames) = esp_periph::i2s::parse_wav(wav)?;
                    port.play(frames, rate).map_err(String::from)
                })();
                w.send_text(&match result {
                    Ok(()) => r#"{"t":"mic-input","ok":true}"#.into(),
                    Err(message) => format!(r#"{{"t":"mic-input","ok":false,"message":"{}"}}"#, json_escape(&message)),
                });
                continue;
            }
            // type 7: live microphone audio — [7][I2S controller][channels 1|2][rate u32 le][int16le samples], mono to both lanes
            if let [7, port, channels @ (1 | 2), r0, r1, r2, r3, pcm @ ..] = b.as_slice() {
                if pcm.is_empty() || !pcm.len().is_multiple_of(2 * *channels as usize) { continue; }
                let word = |at: &[u8]| i16::from_le_bytes([at[0], at[1]]);
                let frames: Vec<[i16; 2]> = pcm.chunks_exact(2 * *channels as usize).map(|f| [word(f), word(&f[f.len() - 2..])]).collect();
                if let Some(input) = self.bus.i2s_input(*port as usize) { let _ = input.stream(&frames, u32::from_le_bytes([*r0, *r1, *r2, *r3])); }
            }
            // type 3: camera picture from the browser — [3][w u16 le][h u16 le][RGBA...]
            if b.len() >= 5 && b[0] == 3 {
                let wd = u16::from_le_bytes([b[1], b[2]]) as u32;
                let ht = u16::from_le_bytes([b[3], b[4]]) as u32;
                if let Some(picture) = crate::picture::Picture::from_rgba(wd, ht, &b[5..]) {
                    if let Err(error) = self.bus.board().set_camera_picture(picture) {
                        w.send_text(&format!("{{\"t\":\"camera-error\",\"message\":\"{error}\"}}"));
                    }
                }
            }
        }
        for m in w.poll_incoming() {
            let Ok(message) = parse_json(&m) else { continue };
            let field = |key: &str| message.get(key).and_then(Json::scalar_text);
            let t = field("t").unwrap_or_default();
            match t.as_str() {
                "module-llm" if self.bus.board_ref().accepts_command("module-llm") => {
                    let action = field("action").unwrap_or_default();
                    let fixture = field("fixture").unwrap_or_default();
                    let args: &[_] = if action == "utterance" { &[&action[..], &fixture[..]] } else { &[&action[..]] };
                    let ok = self.bus.board_command("module-llm", args);
                    w.send_text(&format!(r#"{{"t":"module-llm","ok":{ok}}}"#));
                }
                "ir-envelope" if self.bus.board_ref().name() == "m5stack-cardputer-adv" => {
                    self.bus.flush_ticks();
                    if let Some((_, capture)) = self.bus.board_ref().service_state().into_iter().find(|(key, _)| *key == "ir-envelope") {
                        w.send_text(&format!(r#"{{"t":"ir-envelope","value":{}}}"#, capture.encode()));
                    }
                }
                "service" if w.service => {
                    if !self.service_state_command(&w, &field) {
                        self.service_command(&w, &field);
                    }
                    if self.max_cycles == 0 { return; }
                }
                "btn" => { let pin: u8 = field("pin").and_then(|x| x.parse().ok()).unwrap_or(0); let v = field("v").unwrap_or_default() == "1";
                           self.bus.gpio_set_input(pin, !v); *self.bus.irq_dirty() = true; }
                "matrix-key" if self.bus.board_ref().accepts_command("key-edge") => {
                    if let (Some(key), Some(down)) = (field("key"), field("down")) {
                        self.bus.board_command("key-edge", &[&key, &down]);
                    }
                }
                "chain-input" if self.bus.board_ref().accepts_command("chain-input") => {
                    let Some(accessory) = field("accessory") else { continue };
                    let (index, names): (&str, &[&str]) = match accessory.as_str() {
                        "encoder" => ("1", &["count", "delta", "button"]),
                        "joystick" => ("2", &["x", "y", "button"]),
                        "key" => ("3", &["button"]),
                        "angle" => ("4", &["value"]),
                        "tof" => ("5", &["mm"]),
                        _ => continue,
                    };
                    if let Some(values) = names.iter().map(|name| field(name)).collect::<Option<Vec<_>>>() {
                        let mut args = vec![index, accessory.as_str()];
                        args.extend(values.iter().map(String::as_str));
                        self.bus.board_command("chain-input", &args);
                    }
                }
                "plc-key" if self.bus.board_ref().accepts_command("plc-key-edge") => {
                    if let (Some(key), Some(down)) = (field("key"), field("down")) {
                        self.bus.board_command("plc-key-edge", &[&key, &down]);
                    }
                }
                "head-touch" if self.bus.board_ref().accepts_command("head-touch") => {
                    if let (Some(zone), Some(level)) = (field("zone"), field("level")) {
                        self.bus.board_command("head-touch", &[&zone, &level]);
                    }
                }
                "ultrasonic-distance" if self.bus.board_ref().accepts_command("ultrasonic-distance") => {
                    if let Some(distance) = field("millimeters") {
                        let ok = self.bus.board_command("ultrasonic-distance", &[&distance]);
                        w.send_text(&format!(r#"{{"t":"ultrasonic-distance","ok":{ok}}}"#));
                    }
                }
                "mini-scales-adc" if self.bus.board_ref().accepts_command("mini-scales-adc") => {
                    let ok = field("adc").is_some_and(|adc| self.bus.board_command("mini-scales-adc", &[&adc]));
                    w.send_text(&format!(r#"{{"t":"mini-scales-adc","ok":{ok}}}"#));
                }
                "qrcode-module-result" if self.bus.board_ref().accepts_command("qrcode-module-result") => {
                    let ok = field("payload").is_some_and(|payload| self.bus.board_command("qrcode-module-result", &[&payload]));
                    w.send_text(&format!(r#"{{"t":"qrcode-module-result","ok":{ok}}}"#));
                }
                "env-sample" if self.bus.board_ref().accepts_command("env-sample") => {
                    let ok = match (field("temperature"), field("humidity")) {
                        (Some(temperature), Some(humidity)) => self.bus.board_command("env-sample", &[&temperature, &humidity]),
                        _ => false,
                    };
                    w.send_text(&format!(r#"{{"t":"env-sample","ok":{ok}}}"#));
                }
                "faces-input" if self.bus.board_ref().accepts_command("faces-input") => {
                    let ok = match (field("action").as_deref(), field("value").as_deref(), field("state").as_deref()) {
                        (Some("key"), Some(key), None) => self.bus.board_command("faces-input", &["key", key]),
                        (Some("button"), Some(button), Some(state)) => self.bus.board_command("faces-input", &["button", button, state]),
                        _ => false,
                    };
                    w.send_text(&format!(r#"{{"t":"faces-input","ok":{ok}}}"#));
                }
                "rtu-peer" if self.bus.board_ref().accepts_command("rtu-peer") => {
                    let ok = field("action").is_some_and(|action| self.bus.board_command("rtu-peer", &[&action]));
                    w.send_text(&format!(r#"{{"t":"rtu-peer","ok":{ok}}}"#));
                }
                "cap-gps" => {
                    let ok = field("sentence").is_some_and(|sentence| sentence.bytes().all(|b| b.is_ascii_graphic()) &&
                        self.bus.board_ref().accepts_command("cap-gps") && self.bus.board_command("cap-gps", &[&sentence]));
                    w.send_text(&format!(r#"{{"t":"cap-gps","ok":{ok}}}"#));
                }
                "cap-radio-state" if self.bus.board_ref().accepts_command("cap-radio-state") => {
                    if let Some((_, state)) = self.bus.board_ref().service_state().into_iter()
                        .find(|(name, _)| *name == "cap-radio") {
                        w.send_text(&format!(r#"{{"t":"cap-radio-state","value":{}}}"#, state.encode()));
                    }
                }
                "cap-radio-frame" if self.bus.board_ref().accepts_command("cap-radio-frame") => {
                    if let Some(packet) = field("frameHex") {
                        let ok = self.bus.board_command("cap-radio-frame", &[&packet]);
                        w.send_text(&format!(r#"{{"t":"cap-radio-frame","ok":{ok}}}"#));
                    }
                }
                "finger-input" => {
                    let ok = self.bus.board_ref().accepts_command("finger-input")
                        && field("action").is_some_and(|action| self.bus.board_command("finger-input", &[&action]));
                    w.send_text(&format!(r#"{{"t":"finger-input","ok":{ok}}}"#));
                }
                "fingerprint2-input" if self.bus.board_ref().accepts_command("fingerprint2-input") => {
                    let ok = field("action").is_some_and(|action| self.bus.board_command("fingerprint2-input", &[&action]));
                    w.send_text(&format!(r#"{{"t":"fingerprint2-input","ok":{ok}}}"#));
                }
                "cardkb-key" if self.bus.board_ref().accepts_command("cardkb-key") => {
                    let ok = field("key").is_some_and(|key| self.bus.board_command("cardkb-key", &[&key]));
                    w.send_text(&format!(r#"{{"t":"cardkb-key","ok":{ok}}}"#));
                }
                "hall-magnet" => {
                    let ok = field("action").is_some_and(|action| self.bus.board_ref().accepts_command("hall-magnet")
                        && self.bus.board_command("hall-magnet", &[&action]));
                    w.send_text(&format!(r#"{{"t":"hall-magnet","ok":{ok}}}"#));
                }
                "dof-sample" => {
                    let ok = field("sample").is_some_and(|sample| self.bus.board_ref().accepts_command("dof-sample")
                        && self.bus.board_command("dof-sample", &[&sample]));
                    w.send_text(&format!(r#"{{"t":"dof-sample","ok":{ok}}}"#));
                }
                "rui3-payload" => {
                    let ok = field("payload").is_some_and(|payload| self.bus.board_ref().accepts_command("rui3-payload")
                        && self.bus.board_command("rui3-payload", &[&payload]));
                    w.send_text(&format!(r#"{{"t":"rui3-payload","ok":{ok}}}"#));
                }
                "unit-example-value" => {
                    let ok = field("unit").zip(field("value")).is_some_and(|(unit, value)|
                        self.bus.board_ref().accepts_command("unit-example-value")
                        && self.bus.board_command("unit-example-value", &[&unit, &value]));
                    w.send_text(&format!(r#"{{"t":"unit-example-value","ok":{ok}}}"#));
                }
                "usb-module-input" => {
                    let ok = field("action").is_some_and(|action| {
                        if !self.bus.board_ref().accepts_command("usb-module-input") { return false; }
                        match field("value") {
                            Some(value) => self.bus.board_command("usb-module-input", &[&action, &value]),
                            None => self.bus.board_command("usb-module-input", &[&action]),
                        }
                    });
                    w.send_text(&format!(r#"{{"t":"usb-module-input","ok":{ok}}}"#));
                }
                "port-b-key" => {
                    let ok = field("action").is_some_and(|action| self.bus.board_command("port-b-key", &[&action]));
                    w.send_text(&format!(r#"{{"t":"port-b-key","ok":{ok}}}"#));
                }
                "cores3-sensor-sample" => {
                    let sensor = field("sensor");
                    let sample = field("sample");
                    let arguments: &[&str] = match (sensor.as_deref(), sample.as_deref()) {
                        (Some("imu"), Some("a")) => &["0", "0", "1", "0", "0", "0"],
                        (Some("imu"), Some("b")) => &["0.5", "-0.25", "0.75", "32", "-16", "8"],
                        (Some("als"), Some("a")) => &["100", "10", "17"],
                        (Some("als"), Some("b")) => &["1000", "300", "17"],
                        _ => &[],
                    };
                    let ok = !arguments.is_empty() && self.bus.board_ref().name() == "m5stack-cores3"
                        && self.bus.board_command(sensor.as_deref().unwrap_or_default(), arguments);
                    w.send_text(&format!(r#"{{"t":"cores3-sensor-sample","ok":{ok}}}"#));
                }
                "port-b-adc" => {
                    let ok = self.bus.board_ref().accepts_command("port-b-adc")
                        && field("raw").and_then(|value| value.parse::<u16>().ok())
                            .is_some_and(|raw| self.bus.adc_set_raw(8, raw));
                    w.send_text(&format!(r#"{{"t":"port-b-adc","ok":{ok}}}"#));
                }
                "thermal-scene" => {
                    let ok = field("scene").is_some_and(|scene| self.bus.board_command("thermal-scene", &[&scene]));
                    w.send_text(&format!(r#"{{"t":"thermal-scene","ok":{ok}}}"#));
                }
                "uart-example-sample" => {
                    let ok = field("sample").is_some_and(|sample| self.bus.board_command("uart-example-sample", &[&sample]));
                    w.send_text(&format!(r#"{{"t":"uart-example-sample","ok":{ok}}}"#));
                }
                "instrument-sample" => {
                    let ok = field("sample").is_some_and(|sample|
                        self.bus.board_command("instrument-sample", &[&sample]));
                    w.send_text(&format!(r#"{{"t":"instrument-sample","ok":{ok}}}"#));
                }
                "rs232-line" => {
                    let ok = field("line").is_some_and(|line| self.bus.board_command("rs232-line", &[&line]));
                    w.send_text(&format!(r#"{{"t":"rs232-line","ok":{ok}}}"#));
                }
                "mqtt-unit-message" => {
                    let ok = field("message").is_some_and(|message|
                        self.bus.board_command("mqtt-unit-message", &[&message]));
                    w.send_text(&format!(r#"{{"t":"mqtt-unit-message","ok":{ok}}}"#));
                }
                "nbiot-mqtt-message" => {
                    let ok = field("message").is_some_and(|message|
                        self.bus.board_command("nbiot-mqtt-message", &[&message]));
                    w.send_text(&format!(r#"{{"t":"nbiot-mqtt-message","ok":{ok}}}"#));
                }
                "drive-module-sample" => {
                    let ok = self.bus.board_ref().accepts_command("drive-module-sample")
                        && match (field("step"),field("rpm"),field("frequency")) {
                            (Some(step),None,None) => self.bus.board_command("drive-module-sample", &[&step]),
                            (None,Some(rpm),Some(frequency)) => self.bus.board_command("drive-module-sample", &[&rpm,&frequency]),
                            _ => false,
                        };
                    w.send_text(&format!(r#"{{"t":"drive-module-sample","ok":{ok}}}"#));
                }
                "gateway-h2-join" => {
                    let ok = self.bus.board_command("gateway-h2-join", &[]);
                    w.send_text(&format!(r#"{{"t":"gateway-h2-join","ok":{ok}}}"#));
                }
                "display-module-frame" => {
                    let value = self.bus.board_ref().display_module_frame();
                    w.send_text(&format!(r#"{{"t":"display-module-frame","value":{}}}"#, value.encode()));
                }
                "weight-unit-sample" => {
                    let ok = field("raw").is_some_and(|raw| self.bus.board_command("weight-unit-sample", &[&raw]));
                    w.send_text(&format!(r#"{{"t":"weight-unit-sample","ok":{ok}}}"#));
                }
                "espnow-peer" => {
                    let ok = field("action").is_some_and(|action| self.bus.board_command("espnow-peer", &[&action]));
                    w.send_text(&format!(r#"{{"t":"espnow-peer","ok":{ok}}}"#));
                }
                "espnow-state" => {
                    let value = self.bus.wifi_link().map_or(crate::json::Json::Null, |link| link.espnow_echo_state());
                    w.send_text(&format!(r#"{{"t":"espnow-state","value":{}}}"#, value.encode()));
                }
                "unit-example-state" if self.bus.board_ref().accepts_command("unit-example-state") => {
                    if let Some(kind @ ("ultrasonic-i2c" | "relay" | "qrcode-module" | "faces-module" | "env" | "modbus-rtu" | "cardkb" | "mini-scales" | "finger-unit" | "fingerprint2" | "8servos" | "rui3-module" | "hall-effect" | "audio-module" | "dof" | "byteswitch" | "step16" | "ncir2" | "dc-motor-module" | "fan-module" | "bldc-driver" | "hbridge" | "servo180" | "servo360" | "key-unit" | "fader-unit" | "flashlight-unit" | "rf433t-unit" | "usb-module-gpio" | "usb-module-mouse" | "glass" | "glass2" | "mini-oled" | "oled" | "lcd-unit" | "display-module" | "gateway-h2-unit" | "gateway-h2-module" | "watering-unit" | "grove2grove-unit" | "catch-unit" | "thermal-unit" | "nfc-unit" | "laser-tx" | "midi-unit" | "synth-unit" | "asr-unit" | "ecg-module" | "module-16340" | "pps-module" | "rs232-module" | "mqtt-unit" | "mqttpoe-unit" | "sim7020" | "sim7028" | "weight-unit" | "zigbee-unit" | "zigbee-module" | "uhf-rfid-unit" | "lan-module")) = field("unit").as_deref() {
                        let mut state = self.bus.board_ref().service_state().into_iter()
                            .find(|(name, _)| *name == kind).map_or(crate::json::Json::Null, |(_, state)| state);
                        if matches!(kind, "fader-unit" | "watering-unit" | "grove2grove-unit") {
                            if let (crate::json::Json::Obj(values), Some(adc)) = (&mut state, self.bus.adc_observation(8)) {
                                values.push(("adc-raw".into(), crate::json::Json::Int(adc.raw.into())));
                                values.push(("adc-conversions".into(), crate::json::Json::counter(adc.generation)));
                            }
                        }
                        w.send_text(&format!(r#"{{"t":"unit-example-state","unit":"{kind}","value":{}}}"#, state.encode()));
                    }
                }
                "dual-kmeter-temperature" if self.bus.board_ref().accepts_command("dual-kmeter-temperature") => {
                    if let Some(value) = field("centi_c") {
                        let ok = self.bus.board_command("dual-kmeter-temperature", &[&value]);
                        w.send_text(if ok { r#"{"t":"dual-kmeter-temperature","ok":true}"# }
                                    else { r#"{"t":"dual-kmeter-temperature","ok":false}"# });
                    }
                }
                "camera-pattern" => {
                    if let Some(enabled @ ("0" | "1")) = field("enabled").as_deref() {
                        self.bus.board().set_camera_auto_increment(enabled == "1");
                    }
                }
                "power-key" if self.bus.board_ref().accepts_command("pwrkey") => {
                    // The PMIC measures the pulse in guest time.
                    let duration = field("duration_ms").map_or(Some(200), |ms| ms.parse::<u32>().ok());
                    if let Some(ms) = duration {
                        self.bus.board_command("pwrkey", &[&ms.clamp(200, 3_000).to_string()]);
                    }
                }
                "knobpress" => {
                    let down = field("v").as_deref() == Some("1");
                    if self.bus.board_ref().accepts_command("encoder-button") {
                        self.bus.board_command("encoder-button", &[if down { "down" } else { "up" }]);
                    } else if let Some(sw) = self.bus.board_ref().named_pin("sw") {
                        self.bus.gpio_set_input(sw, !down);
                        *self.bus.irq_dirty() = true;
                    }
                }
                "knob" => {
                    // Bound each browser message to about one second of encoder motion.
                    let d = field("d").and_then(|x| x.parse::<i32>().ok()).unwrap_or(1).clamp(-64, 64);
                    if self.bus.board_ref().accepts_command("encoder-step") {
                        self.bus.board_command("encoder-step", &[&d.to_string()]);
                        continue;
                    }
                    let Some((clk, dt)) = self.bus.board_ref().encoder() else { continue };
                    let step = S::CPU_HZ / 500;   // 2 ms per phase
                    let mut tc = (self.bus.cycles() + step).max(self.script.knob_next);   // queue detents back to back, never overlapping
                    for _ in 0..d.unsigned_abs() { for (pn, l) in Self::quadrature(clk, dt, d > 0) { self.script.events.push((tc, ScriptAction::Gpio(pn, l))); tc += step; } tc += step * 4; }
                    self.script.knob_next = tc;
                    // Keep already consumed events before the cursor; pending events at the
                    // current horizon have not necessarily run when input arrives at run entry.
                    self.script.events[self.script.pos..].sort_by_key(|e| e.0);
                }
                // a line with its newline, or `key`: bytes exactly as typed (a terminal on the console)
                "serial" | "key" => {
                    let data = if t == "key" { field("data").unwrap_or_default() } else { format!("{}\n", field("line").unwrap_or_default()) };
                    match field("src").as_deref() {
                        Some("uart0") => self.bus.uart_input(0, data.as_bytes()),
                        Some("uart1") => self.bus.uart_input(1, data.as_bytes()),
                        _ => self.bus.serial_input(data.as_bytes()),
                    }
                }
                // Raw bytes, hex-encoded, for binary protocols (esptool's SLIP over the ROM's UART download mode).
                // `key` carries a JSON string, which cannot hold arbitrary bytes: a byte >= 0x80 would arrive as
                // two UTF-8 bytes. At most 64 KiB per message; malformed hex is ignored.
                "bytes" => {
                    let Some(raw) = crate::web::hex_decode(&field("hex").unwrap_or_default()) else { continue };
                    if raw.len() > 64 << 10 { continue; }
                    match field("src").as_deref() {
                        Some("uart0") => self.bus.uart_input(0, &raw),
                        Some("uart1") => self.bus.uart_input(1, &raw),
                        _ => self.bus.serial_input(&raw),
                    }
                }
                // The boot-mode pins (GPIO_STRAP_REG) the ROM samples at the next reset: what a board's auto-reset
                // circuit sets with DTR/RTS. "v" is a number or 0x-prefixed hex (classic ESP32: 0x13 = SPI flash boot,
                // 0x3 = UART download boot).
                "strap" => {
                    let v = field("v").unwrap_or_default();
                    let n = v.strip_prefix("0x").map(|h| u32::from_str_radix(h, 16).ok()).unwrap_or_else(|| v.parse().ok());
                    if let Some(n) = n { self.bus.set_strap(n); }
                }
                // the page's Restart on a native run: the board's reset button
                "reset" if self.web_restart => { self.button_reset = true; self.bus.request_reset(esp_periph::RST_POWERON); *self.bus.irq_dirty() = true; }
                "touch-contact" if self.bus.board_ref().accepts_command("contact") => {
                    if let (Some(slot), Some(x), Some(y), Some(down)) =
                        (field("slot"), field("x"), field("y"), field("down"))
                    {
                        self.bus.board_command("contact", &[&slot, &x, &y, &down]);
                    }
                }
                "touch" => { let x: u16 = field("x").and_then(|v| v.parse().ok()).unwrap_or(0); let y: u16 = field("y").and_then(|v| v.parse().ok()).unwrap_or(0);
                             let down = field("down").unwrap_or_default() == "1"; self.bus.touch_input(x, y, down); }
                _ => {}
            }
        }
    }

    fn service_command(&mut self, w: &crate::web::WebServer, field: &impl Fn(&str) -> Option<String>) {
        let Some(id) = field("id").and_then(|value| value.parse::<u32>().ok()) else { return };
        let args = field("args").unwrap_or_default();
        let args: Vec<_> = args.split_ascii_whitespace().collect();
        let op = field("op").unwrap_or_default();
        let ok = match (op.as_str(), args.as_slice()) {
            ("hello", []) => {
                let board = self.bus.board_ref().name();
                w.send_text(&format!(r#"{{"t":"service","id":{id},"ok":true,"board":"{board}","protocol":1}}"#));
                return;
            }
            ("frame", []) => {
                if let Some((width, height, pixels, _)) = self.bus.board_ref().display() {
                    let mut output = vec![6];
                    output.extend_from_slice(&id.to_le_bytes());
                    output.extend(display_message(width, height, &pixels));
                    w.send_binary(&output);
                    return;
                }
                false
            }
            ("usb-cdc", args) if self.host.service_usb_cdc && self.max_cycles != 0 => {
                if let Some(request) = crate::usb_host::cdc::ServiceRequest::parse(args) {
                    // Yield to the CLI before the USB host advances the guest clock.
                    self.host.service_usb_cdc_request = Some((id, self.max_cycles, request));
                    self.max_cycles = 0;
                    return;
                }
                false
            }
            ("reset", []) => {
                if self.bus.restart_service_stereo_audio() {
                    self.ws.audio_sent = 0;
                    w.send_text(r#"{"t":"stereo-reset"}"#);
                }
                self.button_reset = true;
                self.bus.request_reset(esp_periph::RST_POWERON);
                true
            }
            ("touch", [x, y, down, hold]) => {
                if let (Ok(x), Ok(y), Ok(hold)) = (x.parse::<u16>(), y.parse::<u16>(), hold.parse::<u32>()) {
                    self.bus.touch_input(x, y, *down == "1");
                    if hold > 0 { self.service_schedule(hold, ScriptAction::Touch(x, y, false)); }
                    true
                } else { false }
            }
            ("press", [hold]) => {
                let pin = self.bus.board_ref().named_pin("g0");
                if let (Some(pin), Ok(hold)) = (pin, hold.parse::<u32>()) {
                    self.bus.gpio_set_input(pin, false);
                    self.service_schedule(hold.max(1), ScriptAction::Gpio(pin, true));
                    true
                } else { false }
            }
            ("gpio", [level]) if matches!(*level, "0" | "1") => {
                if let Some(pin) = self.bus.board_ref().named_pin("g0") {
                    self.bus.gpio_set_input(pin, *level == "1");
                    true
                } else { false }
            }
            ("adc", [pin, volts]) => {
                if let (Ok(pin @ 1..=20), Ok(volts)) = (pin.parse::<u8>(), volts.parse::<f32>()) {
                    self.bus.analog_set(pin, esp_periph::AnalogSource::Const(volts));
                    true
                } else { false }
            }
            ("plc-input", [_, _]) => self.bus.board_command(&op, &args),
            ("microphone-load", []) => self.service_microphone_load(),
            ("usb-msc", [] | ["fs"]) => self.bus.board_command(&op, &args),
            ("usb-report", bytes) if matches!(bytes.len(), 3 | 8) => self.bus.board_command(&op, &args),
            ("pwrkey" | "battery" | "imu" | "als" | "key" | "key-edge" | "module-llm" |
             "contact" | "usb-hid" | "usb-unplug", _) => self.bus.board_command(&op, &args),
            _ => false,
        };
        *self.bus.irq_dirty() = true;
        w.send_text(&format!(r#"{{"t":"service","id":{id},"ok":{ok}}}"#));
    }

    fn service_schedule(&mut self, hold_ms: u32, action: ScriptAction) {
        let until = self.bus.cycles().saturating_add(u64::from(hold_ms) * (S::CPU_HZ / 1000));
        self.script.events.push((until, action));
        self.script.events[self.script.pos..].sort_by_key(|e| e.0);
    }

}

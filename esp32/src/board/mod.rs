//! Boards wired for the classic ESP32, independent of S3 pin assignments.
//!
//! - `TtgoTDisplay` — the LilyGO TTGO T-Display: an ST7789 135×240 on VSPI, two buttons
//! - `UlanziTc001` — the Ulanzi TC001 pixel clock: a 32×8 WS2812 matrix on RMT, three buttons
//! - `NoBoard` — a bare module (`none`, `bare`, `esp32dev`): nothing on the pins, console only
//! - `esp32dev-loopback` — the SPI loopback fixture in `crate::spi`
pub mod tdisplay;
pub mod aithinker;
pub(crate) mod atom;
mod core;
pub(crate) mod stickc;
mod stickc_panel;
mod m5stick;
mod m5paper;
mod timercam;
pub mod ulanzi;
pub mod cyd;

pub use tdisplay::*;

pub fn make_board(name: &str) -> Option<esp_soc::Board> {
    match name {
        "m5stack-m5go-v26" => Some(Box::new(core::Core::new(core::CoreKind::M5GoV26))),
        "m5stack-fire-v26" => Some(Box::new(core::Core::new(core::CoreKind::FireV26))),
        "m5stack-basic-v27" => Some(Box::new(core::Core::new(core::CoreKind::Basic))),
        "m5stack-core2" => Some(Box::new(core::Core::new(core::CoreKind::Core2))),
        "m5stack-tough" => Some(Box::new(core::Core::new(core::CoreKind::Tough))),
        "m5stack-core2-axp192" => Some(Box::new(core::Core::new(core::CoreKind::Core2Axp192))),
        "none" | "bare" | "esp32dev" => Some(Box::new(esp_soc::NoBoard)),
        "ttgo-tdisplay" | "tdisplay" => Some(Box::new(TtgoTDisplay::new())),
        "ai-thinker-cam" | "esp32cam" => Some(Box::new(aithinker::AiThinkerCam::default())),
        "m5stack-timercamera" => Some(Box::new(timercam::TimerCamera::default())),
        "m5stack-m5paper" => Some(Box::new(m5paper::M5Paper::new())),
        "m5stack-m5stick" => Some(Box::new(m5stick::M5Stick::new())),
        "cyd" | "esp32-2432s028" => Some(Box::new(cyd::Cyd::new())),
        "ulanzi-tc001" | "tc001" => Some(Box::new(ulanzi::UlanziTc001::new())),
        _ => atom::AtomKind::from_name(name).map(|kind| Box::new(atom::Atom::new(kind)) as esp_soc::Board)
            .or_else(|| stickc::StickKind::from_name(name).map(|kind| Box::new(stickc::Stick::new(kind)) as esp_soc::Board))
            .or_else(|| crate::spi::make_board(name)),
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn classic_boards_reject_s3_names() {
        for name in ["none", "bare", "esp32dev", "ttgo-tdisplay", "tdisplay", "ulanzi-tc001", "tc001"] { assert!(super::make_board(name).is_some()); }
        for name in ["waveshare-amoled18-v2", "waveshare-lcd4b", "atech14", "waveshare-c6-lcd147"] { assert!(super::make_board(name).is_none()); }
    }
}

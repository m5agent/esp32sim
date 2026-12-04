//! Native session attachments using the same drawing controllers as browser presets.

use std::{cell::RefCell, rc::Rc};

use esp_periph::i2c::I2cDevice;

use super::{cores3_lcd_unit as lcd, cores3_oled_units as oled};

pub fn external_display(
    name: &str,
    mut fixture: std::str::Split<'_, char>,
) -> Option<(u8, Box<dyn I2cDevice>)> {
    use oled::Kind;
    let kind = match name {
        "lcd" => {
            return fixture.next().is_none().then(|| {
                (
                    lcd::ADDRESS,
                    Box::new(lcd::Port::new(Rc::new(RefCell::new(
                        lcd::LcdUnit::default(),
                    )))) as Box<dyn I2cDevice>,
                )
            });
        }
        "glass" => Kind::Glass,
        "glass2" => Kind::Glass2,
        "mini-oled" => Kind::MiniOled,
        "oled" => Kind::Oled,
        _ => return None,
    };
    let mut unit = oled::OledUnit::new(kind);
    if kind == Kind::Glass {
        let buttons = fixture.next()?.parse::<u8>().ok().filter(|v| *v <= 3)?;
        let hex = fixture.next()?;
        if !hex.is_ascii() || hex.len() > 16 || hex.len() % 2 != 0 {
            return None;
        }
        let mut buzzer = [0; 8];
        for (index, byte) in buzzer.iter_mut().take(hex.len() / 2).enumerate() {
            *byte = u8::from_str_radix(&hex[index * 2..index * 2 + 2], 16).ok()?;
        }
        unit.set_glass_inputs(buttons, buzzer);
    } else {
        let contrast = fixture.next()?.parse().ok()?;
        let on = fixture.next()?.parse().ok()?;
        let inverse = fixture.next()?.parse().ok()?;
        let line = fixture.next()?.parse::<u8>().ok().filter(|v| *v <= 127)?;
        unit.set_oled_inputs(contrast, on, inverse, line);
    }
    if fixture.next().is_some() {
        return None;
    }
    Some((
        kind.address(),
        Box::new(oled::Port::new(Rc::new(RefCell::new(unit)))),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stock_display_defaults_and_button_mask() {
        let mut fields = "lcd".split(',');
        assert_eq!(
            external_display(fields.next().unwrap(), fields).unwrap().0,
            0x3e
        );
        for kind in ["glass2", "mini-oled", "oled"] {
            assert_eq!(
                external_display(kind, "127,true,false,0".split(','))
                    .unwrap()
                    .0,
                0x3c
            );
        }
        let (address, mut glass) = external_display("glass", "2,".split(',')).unwrap();
        assert_eq!(address, 0x3d);
        assert!(glass.start(false) && glass.write(0xd1));
        glass.stop();
        assert_eq!(glass.read(), 0);
    }
}

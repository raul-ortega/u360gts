## Supported OLED display devices

The supported OLED displays are the SSD1306, UG-2864HSWEG01 and SH-1106/SSH1106 (1.3") models.

### SSD1306 OLED Display

The SSD1306 OLED display is a 128x64 OLED screen that is visible in bright sunlight, compact, and consumes very little power, making it ideal for use in our antenna tracker.

You should choose your OLED display carefully before purchasing it because, although some models incorporate the SSD1306, they may require additional modifications.

Here are several models in two different sizes that have been tested by our community users:

- [0.96 Inch 4Pin White IIC I2C OLED Display Module 12864 LED For Arduino](http://www.banggood.com/0_96-Inch-4Pin-White-IIC-I2C-OLED-Display-Module-12864-LED-For-Arduino-p-958196.html)
- [0.96 Inch 4Pin IIC I2C Blue OLED Display Module For Arduino](http://www.banggood.com/0_96-Inch-4Pin-IIC-I2C-Blue-OLED-Display-Module-For-Arduino-p-969147.html)
- [I2c 2.42" 128x64 Graphic OLED Yellow Display (Arduino / Pic / multi-wii)](http://www.ebay.es/itm/201468080188?_trksid=p2057872.m2749.l2649&ssPageName=STRK%3AMEBIDX%3AIT)

### SH-1106 / SSH1106 OLED Display (1.3")

The 1.3" 128x64 I2C OLED modules use the SH-1106 controller (sold as SSH1106 or SH1106). They are electrically compatible with the SSD1306 (same I2C address 0x3C) but not drop-in replacement at the driver level: the SH-1106 has a 132-column display RAM with the panel wired to SEG2..SEG129, so it needs a +2 column offset, and its command interface differs slightly.

Select the controller with the CLI parameter `oled_type` (enter the CLI with `RRR`, see [CLI mode](cli-mode.md)):

```
set oled_type = 1
save
```

- `oled_type = 0` — SSD1306 (default)
- `oled_type = 1` — SH-1106 / SSH1106 (1.3" modules)

If the display shows a shifted or garbled image, check that `oled_type` matches your module's controller.

[<< Go back](README.md)

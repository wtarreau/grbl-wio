# grbl-wio - [grblHAL] on the [Wio Terminal]

[grblHAL]: https://github.com/grblHAL
[Seeed Studio]: https://www.seeedstudio.com/
[Wio Terminal]: https://wiki.seeedstudio.com/Wio_Terminal_Intro/

![running](assets/running.jpg)

A [grblHAL] driver for the [Wio Terminal] from [Seeed Studio]
(ATSAMD51P19A, Cortex-M4F at 120 MHz, 512 kB flash, 192 kB RAM), aimed at a
laser engraver: a USB serial
port like the Arduino Nano's, the machine's state on the LCD, jogging with
the 5-way switch and shortcuts on the top keys.

No Arduino, no PlatformIO: a `Makefile`, `arm-none-eabi-gcc` and newlib-nano.

## Building

```sh
make             # build/grbl/grbl.{elf,bin,uf2}: grblHAL
make APP=bringup # build/bringup/bringup.{elf,bin,uf2}: board test
```

Paths that may be overridden on the command line:

- `CROSS=arm-none-eabi-` — the toolchain's prefix
- `ESPUX=../espux` — espux, for its 8x16 font
- `TINYUSB=tinyusb` — TinyUSB (the subset in `tinyusb/`, see its README)

## Flashing

The UF2 bootloader on the [Wio Terminal] stays in place and cannot be
overwritten: whatever happens to the application, a double tap on the power
switch's reset position brings it back (the blue LED pulses, a drive named
`Arduino` appears). Then either:

```sh
make flash-uf2 [UF2_DIR=/media/$USER/Arduino]
```

or, without touching the board when an application is running (opening the
port at 1200 bps reboots into the bootloader, like with Arduino sketches),
with bossac from the [Seeed Studio] Arduino package:

```sh
make flash PORT=/dev/ttyACM0 BOSSAC=~/arduino/data/packages/Seeeduino/tools/bossac/1.8.0-48-gb176eee/bossac
```

## Testing

This version adds a parameter `$34` which sets the minimum power level of the
laser head. It means that off and any output value below that will be set to
this value. The purpose is to provide a positioning and focusing dot at very
low power. When the power is low, it's easier to see if the dot is large or
thin and to adjust the focus. It's also convenient to figure the center or the
lowest leftmost corner for example. Suggested values are between 0.1 and 0.4
(1/1000 to 1/250), which are fine with a 15W (optical) module. Smaller modules
may require higher ratios. Do not set this too high as some materials might
start to react under prolonged exposure.

![positioning](assets/pos-dot.jpg)

## [grblHAL] (`APP=grbl`)

The core is in `grbl/` (see `grbl/ORIGIN` for its version), the driver in
`src/driver.c`. The wiring and the settings are described in
`doc/SETUP.txt`. The machine's signals on the 40-pin header are listed in
`src/wio_map.h`: X/Y/Z step and direction, one enable for all drivers, X/Y/Z
limits, probe, reset/feed hold/cycle start buttons, laser PWM, air assist
(M8). All 3.3 V, inputs NOT 5 V tolerant. The default settings, for a laser
engraver, are in `src/grbl_defaults.h`.

The LCD shows the state, the work position, the feed rate and the laser
power. The settings are kept in the last 8 kB of the flash: they survive
reflashing as long as the image does not grow into them.

## Bring-up test (`APP=bringup`)

Checks the clocks, the LCD, the keys and the USB serial port:

- The blue LED blinks once a second (clocks and SysTick are fine).
- The LCD shows the uptime, the USB state and the keys pressed.
- On the serial port (any baud rate, it is ignored), what is typed is
  echoed back, and:
  - `T` sends 1 MiB; in another terminal, run:

    ```sh
    cat /dev/ttyACM0 > /dev/null
    ```

  - `R` receives 1 MiB:

    ```sh
    head -c 1M /dev/zero > /dev/ttyACM0
    ```

  - `B` reboots into the bootloader.

The rates are printed on the port and shown on the LCD.

![zoom](assets/running-zoom.jpg)

## Layout

```text
src/board.h        pins of the on-board devices, PORT helpers
src/clock.c        120 MHz clock tree, millis(), micros(), delays
src/usb.c          USB CDC serial port (TinyUSB), descriptors
src/lcd.c          ILI9341 on SERCOM7 SPI, text with espux's font
src/keys.c         top keys and 5-way switch
src/bringup.c      the bring-up test program
src/main.c         grblHAL's entry
src/driver.c       grblHAL driver: timers, GPIO, laser PWM, inputs
src/grbl_defaults.h  grblHAL's default settings (laser engraver)
src/wio_map.h      the machine's pins on the 40-pin header
src/usb_serial.c   grblHAL stream over the USB CDC port
src/flash.c        grblHAL settings in flash
src/ui.c           status screen
grbl/              grblHAL core, one fix (grbl/ORIGIN) (GPLv3)
tinyusb/           TinyUSB subset, unmodified (MIT)
src/startup_samd51.c, cmsis/   Microchip's startup and headers (Apache 2.0)
ld/samd51p19a.ld   flash after the 16 kB bootloader, settings in the
                   last 8 kB
tools/uf2conv.py   binary to UF2
doc/SETUP.txt      wiring and grblHAL settings for a laser engraver
doc/DESIGN.txt     design notes and pitfalls, for maintainers
```

## License

The files written for grbl-wio are under the MIT license (see `LICENSE`),
except two which follow [grblHAL]'s own drivers closely and are therefore
under its GPLv3 (or later), with credit to their author:

```text
src/driver.c       grblHAL driver
src/usb_serial.c   grblHAL stream over USB
```

Imported code keeps its license (`grbl/ORIGIN` lists the one change to the
core):

```text
grbl/              grblHAL core, GPLv3 or later (grbl/COPYING)
tinyusb/           TinyUSB, MIT (tinyusb/LICENSE)
cmsis/, src/startup_samd51.c, ld/samd51p19a.ld
                   Microchip's and ARM's, Apache 2.0
```

The [grblHAL] firmware (`APP=grbl`) links the GPLv3 core, so its binary as a
whole is distributed under the GPLv3. The bring-up test (`APP=bringup`) only
uses MIT and Apache 2.0 code. Everything outside of `grbl/`, `src/driver.c` and
`src/usb_serial.c` may be reused under its own license in other projects.

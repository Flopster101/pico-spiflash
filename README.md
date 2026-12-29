# pico-spiflash

An RP2040-based SPI flash programmer firmware exposing a custom USB 1.1 bulk protocol over the hardware SPI0 interface on GP1–GP4.

## Requirements

Requires the custom flashrom fork: [flashrom-pico-spiflash](https://github.com/Flopster101/flashrom-pico-spiflash).

## Build

```sh
cmake -S . -B build -G Ninja \
  -DPICO_SDK_PATH=../pico-sdk \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

Flash `build/pico_spiflash.uf2` to the Pico in BOOTSEL mode.

## udev rule

```sh
sudo cp udev/99-pico-spiflash.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
```

## Usage

Example commands:

```sh
flashrom-pico -p pico_spiflash:spispeed=25M -r dump.bin
flashrom-pico -p pico_spiflash:spispeed=25M -w firmware.bin
flashrom-pico -p pico_spiflash:spispeed=25M -v firmware.bin
```

`spispeed` sets the SPI clock and accepts integer values with `Hz`, `kHz`,
`MHz`, `k`, or `M` suffixes. Default is 25 MHz. `spimode=0..3` and
`serial=<usb-serial>` are also supported.

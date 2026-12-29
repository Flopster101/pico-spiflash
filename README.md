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

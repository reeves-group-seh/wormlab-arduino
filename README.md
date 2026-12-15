# stage-arduino

Firmware for the Arduino Nano that drives the lab's two-axis microscope stage and laser. It takes commands over USB serial from the "Worm Shooter" desktop app, using the binary protocol specified in [docs/format/v2.md](docs/format/v2.md).

## Quickstart

[PlatformIO](https://platformio.org/) is required to compile and flash the Arduino. To install the CLI, following the documentation on the website [here](https://platformio.org/install/cli).

To compile and flash the board in the lab, run the following command:

```
pio run -t upload
```

To compile and flash the testing board, run the following command:

```
pio run -t upload -e test
```

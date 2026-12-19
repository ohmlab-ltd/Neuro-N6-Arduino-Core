# Changelog

## 0.1.6 (2026-12-19)

- `NeuroVisionThermal`: the first frame after power-up could take over 3 s.
  It now arrives within about a second of the video starting.
- `NeuroVisionThermal`: a stream out of sync is restarted even when most of
  its packets look well formed. A half counts as in sync only if it
  completes a segment or holds nothing but discard packets.
- The Lepton 3.5 works the same as the Lepton 3.1R, with a narrower field of
  view (57 degrees horizontal against 95).

## 0.1.5 (2026-12-05)

- ST Edge AI Core 4.1 works for `#pragma neuron6`, as well as 4.0. With only
  4.1 installed, model builds stopped with "memory-pool template is missing".
  The core carries the NPU runtime of each version and builds the one that
  matches the installed ST Edge AI Core. With both installed, the build uses
  4.1.
- A sketch with several models could stop with a missing `.mpool` file once
  the model cache held more than 24 entries.

## 0.1.4 (2026-11-09)

- Camera clocks: pixel clock 266.7 MHz (was 200 MHz); CSI D-PHY
  configuration clock 20 MHz from the crystal (was 16 MHz from the HSI).

## 0.1.3

First public release.

- Arduino core for the Neuro N6, installed through Boards Manager with its
  compiler and Python runtime.
- `Vision`: camera capture, neural network inference and post-processing in
  one call, with the OV5640 and VD66GY cameras, and video over USB, WiFi,
  Ethernet or the TFT carrier's display.
- Models named in `#pragma neuron6` are compiled with ST Edge AI at build
  time and flashed beside the sketch. Post-processors cover the bundled
  models, ST model zoo families and PixelKit detectors.
- Libraries for the on-board sensors, audio, touch, WiFi and BLE,
  low power, SD card recording and classical vision. Updates go over USB.
- WiFi takes WPA2 and WPA3 only. Video over WiFi runs on the board's own
  access point, with a random password the board stores.
- Examples, from `Blink` to cascaded models.

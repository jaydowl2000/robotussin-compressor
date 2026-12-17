# Robotussin Compressor

Stereo bus compressor (VST3 / AU / Standalone): feedback detector, ratio-dependent knee, auto-release,
auto-makeup, parallel mix, sidechain HPF / external sidechain, oversampling (Off/2x/4x/8x/16x, separate
realtime and render settings), output peak clipper, readable meters.

## Modes
- **Normal**: classic compressor (Threshold / Ratio / Attack / Release / Makeup).
- **Shape**: every time the input rises above the Threshold, the output volume follows the curve you draw.
  Envelope Time = curve length, Depth = how low the bottom of the curve goes. If the signal stays above the
  Threshold when the curve ends it holds the loudest point of the curve; if it drops early, the rest of the
  curve still plays, then volume returns to normal.
- **Quiet / Floor** (both modes): raises or lowers everything below Floor by the Quiet amount (-24..+24 dB).

## Build
    cmake -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j
    ctest --test-dir build --output-on-failure

# Robotussin compressor

Robotussin compressor (VST3 / AU / Standalone) with feedback detector, ratio-dependent knee,
auto-release, auto-makeup, parallel mix, sidechain HPF / external sidechain, oversampling
(Off/2x/4x/8x/16x, separate realtime and render settings), output peak clipper, meters, and
five beat-synced envelope lanes (Attack, Threshold, Ratio, Release, Makeup).

## Build (JUCE 7/8 unpacked or cloned to ./JUCE)

    cmake -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j

On Windows (MSVC): `cmake -B build` then `cmake --build build --config Release`.

## Tests

    ctest --test-dir build --output-on-failure

## Status

The DSP headers and the header-only GUI logic were compiled and tested outside JUCE's GUI
(97 DSP checks, 11 GUI-math checks). PluginProcessor.cpp and PluginEditor.cpp passed a
syntax/type check against JUCE 8.0.6 headers, but the full plugin has NOT been linked or run.
Treat the first real build as untested.

## Known limits

- The clipper is a pre-trim oversampled saturator (hard clip at 1.0), not a true-peak limiter.
  Output trim and filter overshoot can exceed 0 dBFS.
- Latency changes with the Quality setting and is reported through AsyncUpdater; some hosts need
  a transport stop/start to re-read it.
- Auto-makeup matches input level best near a -6 dB input.
- Bar/beat labels and snapping follow the host time signature.

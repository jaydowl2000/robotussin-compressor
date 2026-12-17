cmake_minimum_required(VERSION 3.22)
project(RobotussinCompressor VERSION 1.0.0)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Expected JUCE location: ./JUCE (git submodule or unpacked JUCE 7/8)
add_subdirectory(JUCE)

juce_add_plugin(BusCompressor
    COMPANY_NAME "VoluntaryMaestro"
    IS_SYNTH FALSE
    NEEDS_MIDI_INPUT FALSE
    NEEDS_MIDI_OUTPUT FALSE
    PLUGIN_MANUFACTURER_CODE Vmst
    PLUGIN_CODE Busc
    FORMATS AU VST3 Standalone
    PRODUCT_NAME "Robotussin Compressor")

target_compile_definitions(BusCompressor PRIVATE
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0)

target_sources(BusCompressor PRIVATE
    Source/PluginProcessor.cpp
    Source/GUI/PluginEditor.cpp)

target_link_libraries(BusCompressor PRIVATE
    juce::juce_audio_utils
    juce::juce_dsp
    juce::juce_gui_basics
    juce::juce_data_structures
    juce::juce_recommended_config_flags
    juce::juce_recommended_lto_flags
    juce::juce_recommended_warning_flags)

enable_testing()

add_executable(DspSanityTests Tests/DspSanityTests.cpp)
target_include_directories(DspSanityTests PRIVATE Source)
target_link_libraries(DspSanityTests PRIVATE
    juce::juce_core
    juce::juce_events
    juce::juce_audio_basics
    juce::juce_audio_formats
    juce::juce_dsp
    juce::juce_data_structures
    juce::juce_recommended_config_flags)
    target_compile_definitions(DspSanityTests PRIVATE
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0)
add_test(NAME DspSanityTests COMMAND DspSanityTests)

add_executable(GuiMathTests Tests/GuiMathTests.cpp)
target_include_directories(GuiMathTests PRIVATE Source)
target_link_libraries(GuiMathTests PRIVATE
    juce::juce_core
    juce::juce_events
    juce::juce_audio_basics
    juce::juce_audio_formats
    juce::juce_dsp
    juce::juce_data_structures
    juce::juce_recommended_config_flags)
    target_compile_definitions(GuiMathTests PRIVATE
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0)
add_test(NAME GuiMathTests COMMAND GuiMathTests)

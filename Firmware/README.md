# Firmware

Arduino sketches for the ESP32 on the RadioLab mainboard.

To use a sketch, open its `.ino` file in the Arduino IDE. Each sketch folder must keep the same name as its `.ino` file.

## Sketches

### Receivers
| Sketch | What it is |
|---|---|
| [DirectConversionRadio](Receivers/DirectConversionRadio/) | Direct conversion receiver using the Si5351 as the oscillator |
| [SuperheterodyneRadio](Receivers/SuperheterodyneRadio/) | Superheterodyne receiver |
| [SDR_Reciever](Receivers/SDR_Reciever/) | Software defined radio receiver for the SDR Module. The audio filtering runs on the ESP32; see `SDR_Connections.jpg` for wiring |
| [Si4730_FM_Radio_SIMPLE](Receivers/Si4730_FM_Radio_SIMPLE/) | Basic FM broadcast radio for the Si4730 module |
| [Si4730_FM_Radio_FULL](Receivers/Si4730_FM_Radio_FULL/) | FM broadcast radio for the Si4730 module, with more features |
| [SI4735_SSB_CW_Prototype](Receivers/SI4735_SSB_CW_Prototype/) | SSB and CW receiver prototype using the SI4735 |

### Transceivers
| Sketch | What it is |
|---|---|
| [SuperheterodyneTranciever](Transceivers/SuperheterodyneTranciever/) | CW transceiver using the RF Amplifier Module |

### Tools
| Sketch | What it is |
|---|---|
| [Si5351_Calibration](Tools/Si5351_Calibration/) | Calibrates the Si5351 clock generator |
| [SpectrumAnalyzer](Tools/SpectrumAnalyzer/) | Simple spectrum analyser on the TFT display |

### Experimental
[`Experimental/`](Experimental/) holds DSP and audio experiments that are still in progress: FIR and IIR 700 Hz filters, I2S passthrough, a sidetone generator, a Morse code generator, and a Python script for designing filters.

## Libraries used

Install these with the Arduino Library Manager. Each sketch needs only some of them.

- **TFT_eSPI**: TFT display
- **AiEsp32RotaryEncoder**: tuning encoder
- **Etherkit Si5351**: Si5351 clock generator (`si5351.h`)
- **PU2CLR SI4735**: Si4730 and SI4735 receivers (`SI4735.h`)
- **arduino-audio-tools** (pschatzmann): audio streaming for the SDR sketch (`AudioTools.h`)

You also need the **ESP32 board package** installed in the Arduino IDE.

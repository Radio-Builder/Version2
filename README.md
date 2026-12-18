# RadioLab

Documents, Arduino firmware and KiCad hardware files for the RadioLab modular radio kit from Radio-Builder.

> **About the version numbers:** this repository is named *Version2*, after the RadioLab V2 kit. It also holds newer material, such as the **V3** prototype board templates.

## Start here

| I want to… | Go to |
|---|---|
| **Build the kit**: assembly instructions, schematics, module guides | [`Docs/`](Docs/) |
| **Load code** onto the ESP32: radio sketches and tools | [`Firmware/`](Firmware/) |
| **Design my own module**: KiCad starter boards that fit the mainboard | [`Hardware/PrototypeBoards/`](Hardware/PrototypeBoards/) |
| **Check which ESP32 pins are used or free** | [ESP32 peripheral connections](Hardware/RadioLabESP32_Connections.pdf) |

## Repository layout

```
Docs/                  Assembly instructions, schematics and module guides
  Modules/             One guide per module (Word documents)
Firmware/              Arduino sketches for the ESP32
  Receivers/           Receiver projects
  Transceivers/        Transmit and receive projects
  Tools/               Calibration and test sketches
  Experimental/        DSP and audio experiments: work in progress
Hardware/
  RadioLabESP32_Connections.pdf   ESP32 pinout: what each pin connects to, spare GPIO
  PrototypeBoards/     KiCad starter projects for 1-, 2- and 3-slot modules
```

## Documents

- [RadioLab Assembly Instructions V2.1](Docs/RadioLab_Assembly_Instructions_V2.1.pdf)
- [RadioLab V2 Schematics](Docs/RadioLabV2_Schematics.pdf)
- [ESP32 peripheral connections](Hardware/RadioLabESP32_Connections.pdf): ESP32-DevKitC pinout showing the pushbuttons, TFT display, encoder, I2C bus and spare GPIO
- Module guides in [`Docs/Modules/`](Docs/Modules/):
  - [CW Transmitter Module](Docs/Modules/CW%20Transmitter%20Module.docx)
  - [Class AB Audio Amplifier Module](Docs/Modules/Class%20AB%20Audio%20Amplifier%20Module%20-%20Customer%20v1.1.docx)
  - [FM Broadcast Receiver Module](Docs/Modules/FM%20Broadcast%20Receiver%20Module.docx)
  - [Software Defined Radio Module](Docs/Modules/Software%20Defined%20Radio%20Module%20v1.1.docx)
  - [Universal Radio Module](Docs/Modules/Universal%20Radio%20Module%20v1.1.docx)

GitHub can't preview Word files. Click a guide, then use the download button to open it.

See [`Firmware/README.md`](Firmware/README.md) for the list of sketches and the libraries they need.

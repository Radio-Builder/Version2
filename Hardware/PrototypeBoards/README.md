# RadioLab V3 Prototype Boards

KiCad starter projects for designing your own RadioLab V3 module. Each project already has:

- the board outline, to the correct size for the mainboard
- the 1×4 power header or headers, mounted on the **bottom** of the board and wired to `+12V` and `GND`
- the M3 mounting holes

You add your own circuit.

| Project | Slots | Board size | Power headers | Mounting holes |
|---|---|---|---|---|
| [RadioLab_V3_Proto_Single](RadioLab_V3_Proto_Single/) | 1 | 54 × 93 mm | J1 | 2 |
| [RadioLab_V3_Proto_Dual](RadioLab_V3_Proto_Dual/) | 2 | 113 × 93 mm | J1–J2 | 4 |
| [RadioLab_V3_Proto_Triple](RadioLab_V3_Proto_Triple/) | 3 | 172 × 93 mm | J1–J3 | 6 |

All dimensions are in the [mechanical drawing](RadioLab_V3_Prototype_Boards_Mechanical.pdf).

If your module connects to the ESP32, see [ESP32 peripheral connections](../RadioLabESP32_Connections.pdf). It shows which GPIO pins are free to use.

## Power header pinout

The 1×4 header has a 2.54 mm pitch. It mates with mainboard header J28, J29 or J30.

| Pin | Signal |
|---|---|
| 1 (square pad) | +12V |
| 2 | +12V |
| 3 | GND |
| 4 | GND |

On the dual and triple boards, the headers are joined: +12V runs on the top copper and GND on the bottom.

## How to use

1. Download or clone this repository. Copy the project folder you need and rename it if you like.
2. Open the `.kicad_pro` file in **KiCad 10** or newer.
3. Add your circuit in the schematic. Use the existing `+12V` and `GND` power symbols.
4. In the PCB editor, run **Tools → Update PCB from Schematic**, then place and route your parts.
5. Leave the board outline, the power headers and the mounting holes where they are, so the module still fits the mainboard.

The PCB origin is the board's top-left corner, so positions read directly against the mechanical drawing.

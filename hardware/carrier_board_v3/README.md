# Carrier board v3 (`Humanoid_vB_BuckModules` Rev B)

152 × 112 mm, two layers, 1 oz copper. It holds the ESP32, connects the PCA9685 servo driver and the ADXL345, splits the servo supply into two rails and reads 12 joint feedback wires. KiCad design rule check: 0 errors.

| File | Content |
|---|---|
| `kicad/` | KiCad 10 project |
| `fab/` | Gerber zip, schematic PDF, 1:1 board print, note for the manufacturer |
| `parts_list.csv` | Parts with shop links |
| `SERVO_WIRING_GUIDE.html` | Servo plugs, channels and first tests, open in a browser |
| `debug/v3_bench_debug_sheet.pdf` | Measuring order and fault table for a new board |
| `debug/via_connectivity.py` | Checks the Gerber copper for opens and shorts |
| `board_top.jpg`, `board_bottom.jpg` | Renders |

**No hole is plated.** All 103 vias are wires, soldered on both sides: the 34 GND ones first, then the other 69. Set both servo converters to 5.8 V before connecting them.

How the board works: [`docs/ELECTRONICS.md`](../../docs/ELECTRONICS.md).

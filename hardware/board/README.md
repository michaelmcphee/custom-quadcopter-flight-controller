# The circuit board

![The board](../../docs/img/board.png)

Flight controller, motor switches and power supply for the drone in this repo. 50 x 50 mm, two layers, all parts on top. What it does and why is in [DESIGN.md](../../docs/DESIGN.md).

| File | |
|---|---|
| `circuit.py` | Every part, value, JLCPCB number and connection. Writes the schematic and checks it |
| `layout.py` | Every position and all copper. Writes the board, checks it, and exports the files below |
| `copper.py` | Calculates the resistance from the battery to each motor and back |
| `drone.kicad_pro` | Open this one in KiCad. Changes made there are lost at the next run of the scripts |
| `schematic.pdf`, `parts.pdf` | The circuit, and which part sits where |
| `paper_1to1.pdf` | Print at 100% and lay it on the frame |
| `fab/` | For JLCPCB: `gerbers.zip`, `parts.csv` (BOM) and `positions.csv` (CPL) |

## Rebuild
Needs KiCad 10 (`winget install KiCad.KiCad`) and the normal Python environment of this repo. In this order, from the repo folder:

```powershell
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe hardware/board/circuit.py
& $env:LOCALAPPDATA\Programs\KiCad\10.0\bin\python.exe hardware/board/layout.py
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe hardware/board/copper.py
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pytest -q tests/test_board.py
```

The first two stop with an error if KiCad's rule checks find anything.

## License
CERN Open Hardware Licence Version 2, Strongly Reciprocal. See [LICENSE](LICENSE).
Source: https://github.com/michaelmcphee/custom-quadcopter-flight-controller
The circuit follows [xiao-s3-drone](https://github.com/AmeyaUpalanchi/xiao-s3-drone) by AmeyaUpalanchi, under the same license. Changed on 2027-01-01: new schematic and layout, the IMU is a chip instead of a module, and the 5 V supply is built from single parts.

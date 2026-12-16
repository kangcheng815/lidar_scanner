# LiDAR Scanner and Mekachameleon

A multi-station 3D LiDAR scanner on a Digilent Nexys A7-100T FPGA, plus Mekachameleon, a first-person camouflage hide-and-seek game played on a point cloud.

The full design (hardware, memory budget, algorithms, milestones, open decisions) is in [SPEC.md](SPEC.md), written in Traditional Chinese. See its section 6 for current milestone status.

## What is in the repo

The FPGA side currently has two **independent** designs, each with its own top level, pin constraints and build script:

| Design | Top level | What it does |
|---|---|---|
| Game | `rtl/top_game.v` | Hide-and-seek on a synthetic room stored in on-chip ROM, with VGA output and USB mouse |
| Milestone 1 | `rtl/top_m1.v` | Parses LD14P LiDAR packets and shows the distance near 0° on the 7-segment display |
| USB bridge | `rtl/top_usb.v` | Milestone 1 plus: the LD14P on PMOD JA reaches the PC through the board's USB-UART, so `tools/ld14p_capture.py` works on the board's COM port |

Stepper control, coordinate conversion, DDR2 point storage and the camera are specified but not yet implemented in RTL. The PC tools in `tools/` prototype the scanning side in the meantime.

## Folders

| Folder | Contents |
|---|---|
| `rtl/` | Verilog sources |
| `constr/` | Pin constraints, one `.xdc` per design |
| `build/` | Vivado batch scripts to build and program each design |
| `sim/` | Testbenches, simulation runners, model checker, recorded LiDAR data (`sim/data/`) |
| `tools/` | Python: reference models, data generators, LiDAR capture and scanning prototypes |
| `data/` | Generated `.mem` files loaded by the game RTL |

### `rtl/`

**Game:** `top_game` connects these:

- `game_core.v`: game rules, movement, collision, frame timing
- `game_render.v`: point-cloud renderer with Z-buffer and post-processing
- `vga_game.v`: VGA output
- `ps2_mouse.v`: mouse input
- `pt_rom.v`: point-cloud ROM (stand-in for DDR2)
- `ram_qvga.v`: 320×240 frame and depth buffer memory

**Milestone 1:** `top_m1` connects `uart_rx.v` and `ld14p_parser.v`.

**USB bridge:** `top_usb` contains `top_m1` and adds a second `uart_rx.v`, a small FIFO and `uart_tx.v` towards the PC; PC commands go to the LD14P Rx only while SW[15] and SW[14] are on.

**Shared:** `seg7_driver.v` and `bin2bcd16.v` drive the 7-segment display.

### `tools/`

| Script | Purpose |
|---|---|
| `game_model.py` | Bit-exact model of the renderer; also renders preview images |
| `ld14p_model.py` | Reference model of the packet parser |
| `make_room.py` | Generates the synthetic room point cloud |
| `ply_to_mem.py` | Converts a PLY scan into the game's ROM format |
| `gen_tables.py` | Generates the sine, hider-body and splat-shape tables |
| `pointcloud.py` | Shared point-cloud helpers |
| `fake_lidar.py` | Simulates an LD14P over serial or into a file |
| `ld14p_capture.py` | Records, views and replays data from a real LD14P |
| `merge_2d.py` | Merges flat 2D scans from several floor positions and estimates placement error |
| `scan3d_hand.py` | Builds a 3D point cloud from a sideways LiDAR turned by hand |

Each script that takes options describes them in its header and `--help`.

## How the pieces fit

- **RTL and Python models must agree.** `sim/check_game.py` compares simulated frames with `game_model.py` pixel for pixel, and the parser testbenches compare against `ld14p_model.py`. Change the arithmetic in both places.
- **`data/` is generated.** Edit the generator scripts, not the `.mem` files. A new scene also needs `SPAWN_X`, `SPAWN_Y` and `SPLAT_K` updated in `top_game.v`.
- **Memory is tight.** `SPEC.md` reports the game using 128 of 135 RAMB36 blocks.

## Getting started

### Python tools

```
pip install -r requirements.txt
```

Without any hardware:

```
# render one view of the game's room
python tools/game_model.py --x 900 --y 1400 --yaw 0 --pitch 0 --out view.png

# make a simulated hand-turned scan, then build a 3D point cloud from it
python tools/scan3d_hand.py fake
python tools/scan3d_hand.py build captures/fake3d.json
```

### Simulation

**macOS and Ubuntu** use Icarus Verilog. Set up the Python tools above first.

```
brew install icarus-verilog      # macOS
sudo apt install iverilog        # Ubuntu

bash sim/run_game_sim.sh         # game
bash sim/run_sim.sh              # milestone 1
```

**Windows** uses Vivado (xsim), Python and PowerShell. The scripts assume Vivado is at `D:\Xilinx\Vivado\2024.2\bin`; set `VIVADO_BIN` if yours is elsewhere.

```
powershell -ExecutionPolicy Bypass -File sim\run_game_sim.ps1   # game
powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1        # milestone 1
powershell -ExecutionPolicy Bypass -File sim\run_usb_sim.ps1    # USB bridge
```

### Build and program the board

Connect the board to the PROG/UART port (J6), then:

```
cd build

# game
vivado -mode batch -source build_game.tcl -tclargs bit
vivado -mode batch -source program_game.tcl

# milestone 1
vivado -mode batch -source build_m1.tcl -tclargs bit
vivado -mode batch -source program_m1.tcl

# USB bridge (LD14P Tx on JA pin 1, Rx on JA pin 2), then on the PC:
#   python tools/ld14p_capture.py --port COMx
vivado -mode batch -source build_usb.tcl -tclargs bit
vivado -mode batch -source program_usb.tcl
```

Leave out `-tclargs bit` to stop after synthesis and reports. `program_game.tcl -tclargs flash` also writes the on-board flash so the game starts at power-on (set jumper JP1 to QSPI).

The game needs a VGA monitor and a USB mouse; controls are listed at the top of `rtl/top_game.v`.

## Not committed

Build and simulation outputs, raw LiDAR recordings (`captures/`) and vendor documents (`reference/`) are gitignored. Some comments refer to the LD14P manual in `reference/`, which you need to obtain separately.

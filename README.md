# LiDAR Scanner and Mekachameleon

A multi-station 3D LiDAR scanner on a Digilent Nexys A7-100T FPGA, plus Mekachameleon, a first-person camouflage hide-and-seek game played on a point cloud.

The full design (hardware, memory budget, algorithms, milestones, open decisions) is in [SPEC.md](SPEC.md), written in Traditional Chinese. See its section 6 for current milestone status.

The [scan-to-game implementation plan](docs/implementation-plan.md) describes the proposed RTL modules, point format, memory interface and integration tests for playing Mekachameleon in a scanned room.

For the proposed OV7670 integration, see the [camera coverage, calibration and FPGA plan](docs/ov7670-plan.md). The current live bitstream uses LiDAR only.

## What is in the repo

[FPGA range filtering and test results](docs/post-processing.md)

**Ready to scan the room?** Follow the [live VGA guide](docs/live-board.md). Load `build/out_live/viewer/room_filtered_200.bit` for a one-way 200° scan at 0.5° intervals and first-person point-cloud view. At the start, the single tab points down, the double tabs point up and the protruding turret faces forward. Plug a keyboard into J5 and use the arrows to look around, F to mark forward, Space to face forward and B to look behind.

**Testing before the motor and LiDAR are mounted together?** Follow the [mock board guide](docs/mock-board.md). The FPGA replays synthetic UART packets, drives the stepper and renders the processed scene on VGA. A separate receiver checks the physical LiDAR on JD1.

The FPGA side has separate scanner, game and protocol test builds:

| Design | Top level | What it does |
|---|---|---|
| Live VGA scanner | `rtl/scan/top_scan.sv` with `LIVE_BOARD` | Real LD14P packets, one-way half-turn, DDR2 and VGA |
| Mock board | `rtl/scan/top_scan.sv` with `MOCK_BOARD` | On-chip UART replay, live sensor status, motor, DDR2 and VGA |
| Single-station scanner | `rtl/scan/top_scan.sv` | Vertical sweeps, stepper control, DDR2, occupancy grid and USB-UART point export |
| Game | `rtl/top_game.v` | Hide-and-seek on a synthetic room stored in on-chip ROM, with VGA output and USB mouse |
| Milestone 1 | `rtl/top_m1.v` | Parses LD14P LiDAR packets and shows the distance near 0° on the 7-segment display |

See the [scanner guide](docs/scanner.md) for wiring, calibration assumptions, simulation and build commands. The scanner produces a point stream for later game integration. The game still uses the original ROM scene.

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
powershell -ExecutionPolicy Bypass -File sim\run_scan.ps1       # 4 planes + edge cases
powershell -ExecutionPolicy Bypass -File sim\run_scan.ps1 -Full # 120 planes + PLY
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
chiang: & 'C:\Xilinx\Vivado\2024.2\bin\vivado.bat' -mode batch -source build_m1.tcl -tclargs bit 
vivado -mode batch -source program_m1.tcl
chiang:  & 'C:\Xilinx\Vivado\2024.2\bin\vivado.bat' -mode batch -source program_m1.tcl
```

Leave out `-tclargs bit` to stop after synthesis and reports. `program_game.tcl -tclargs flash` also writes the on-board flash so the game starts at power-on (set jumper JP1 to QSPI).

The game needs a VGA monitor and a USB mouse; controls are listed at the top of `rtl/top_game.v`.

## Not committed

Build and simulation outputs, raw LiDAR recordings (`captures/`) and vendor documents (`reference/`) are gitignored. Some comments refer to the LD14P manual in `reference/`, which you need to obtain separately.

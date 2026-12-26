# LiDAR Scanner and Mekachameleon

A multi-station 3D LiDAR scanner on a Digilent Nexys A7-100T FPGA, plus Mekachameleon, a first-person camouflage hide-and-seek game played on a point cloud.

The full design (hardware, memory budget, algorithms, milestones, open decisions) is in [SPEC.md](SPEC.md), written in Traditional Chinese. See its section 6 for current milestone status.

The [scan-to-game implementation plan](docs/implementation-plan.md) describes the proposed RTL modules, point format, memory interface and integration tests for playing Mekachameleon in a scanned room.

For the proposed OV7670 integration, see the [camera coverage, calibration and FPGA plan](docs/ov7670-plan.md). The current live bitstream uses LiDAR only.

**OV7670 相機單獨測試**（模擬與上板）請見下方〈[OV7670 相機測試](#ov7670-相機測試)〉。

## What is in the repo

[FPGA range filtering and test results](docs/post-processing.md)

**Ready to scan the room?** Follow the [live VGA guide](docs/live-board.md). Load `build/out_live/viewer/room_filtered_200.bit` for a one-way 200° scan at 0.5° intervals and first-person point-cloud view. At the start, the single tab points down, the double tabs point up and the protruding turret faces forward. Plug a keyboard into J5 and use the arrows to look around, F to mark forward, Space to face forward and B to look behind. Up to four scans from different places and heights are aligned and shown together; see the [multi-station guide](docs/two-heights.md).

**Testing before the motor and LiDAR are mounted together?** Follow the [mock board guide](docs/mock-board.md). The FPGA replays synthetic UART packets, drives the stepper and renders the processed scene on VGA. A separate receiver checks the physical LiDAR on JD1.

The FPGA side has separate scanner, game and protocol test builds:

| Design | Top level | What it does |
|---|---|---|
| Live VGA scanner | `rtl/scan/top_scan.sv` with `LIVE_BOARD` | Real LD14P packets, one-way half-turn, DDR2 and VGA |
| Mock board | `rtl/scan/top_scan.sv` with `MOCK_BOARD` | On-chip UART replay, live sensor status, motor, DDR2 and VGA |
| Single-station scanner | `rtl/scan/top_scan.sv` | Vertical sweeps, stepper control, DDR2, occupancy grid and USB-UART point export |
| Game | `rtl/top_game.v` | Hide-and-seek on a synthetic room stored in on-chip ROM, with VGA output and USB mouse |
| OV7670 相機測試 | `rtl/camera/top_camera.sv` | 單獨測試相機：SCCB 初始化、讀晶片 ID、擷取 QVGA 畫面顯示在 VGA，七段顯示器顯示幀統計 |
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

**OV7670 相機（`rtl/camera/`）：** `top_camera` 連接以下模組：

- `sccb_master.sv`：SCCB（類 I2C）主控端，100 kHz，SIOC / SIOD 只拉低或放開（開汲極）
- `ov7670_init.sv`：上電等待、軟體重置、讀 PID / VER、寫入 QVGA RGB565 暫存器表（表在檔案內）
- `dvp_rx.sv`：在 PCLK 時脈域接收像素，RGB565 轉 RGB444，檢查每行 640 byte、每幀 240 行
- `cam_frame_buf.sv`：320×240 雙時脈畫面緩衝（寫入 PCLK、讀出 100 MHz）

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
| `scan_log.py` | Reads the board's USB recordings and splits them into scans and stations |
| `merge_heights.py`, `align_scans.py` | Merge and align recorded scans on the PC |
| `board_model.py` | Bit-exact replay of what the board does with a recording, up to four scans |
| `height_model.py`, `pose_model.py` | Integer models of the levelling and of the search for position and heading |
| `gen_shift_table.py`, `gen_sine_table.py` | Generate the LiDAR angle and fine sine tables |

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
bash sim/run_camera_sim.sh       # OV7670 相機
```

**Windows** uses Vivado (xsim), Python and PowerShell. The scripts assume Vivado is at `D:\Xilinx\Vivado\2024.2\bin`; set `VIVADO_BIN` if yours is elsewhere.

```
powershell -ExecutionPolicy Bypass -File sim\run_game_sim.ps1   # game
powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1        # milestone 1
powershell -ExecutionPolicy Bypass -File sim\run_camera_sim.ps1 # OV7670 相機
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

## OV7670 相機測試

這是 [OV7670 計畫](docs/ov7670-plan.md) 的 C1 階段：只接相機、不接 LiDAR 與 DDR2，先確認 SCCB 通訊、暫存器設定與像素擷取都正確。採用**無 FIFO** 的 OV7670 模組。

### 1. 模擬（不需要硬體）

macOS / Ubuntu 用 Icarus Verilog，約 10 秒：

```
bash sim/run_camera_sim.sh
```

Windows 用 Vivado xsim：

```
powershell -ExecutionPolicy Bypass -File sim\run_camera_sim.ps1
```

三項測試各印一行 `PASS` / `FAIL`，全部通過時最後印 `ALL PASS`。測試台在 `sim/tb_camera.sv`，內含 SCCB 從端模型與 DVP 相機模型：

| 測試 | 內容 |
|---|---|
| `cam_sccb` | `ov7670_init` + `sccb_master`：匯流排協定與 SIOC / SIOD 時序、讀 PID / VER、160 筆暫存器寫入逐筆比對、彩條模式重新初始化、未接相機時回報 NACK |
| `cam_dvp` | `dvp_rx` + `cam_frame_buf`：重置後的殘缺幀要忽略、好幀逐像素比對、偵測 6 種壞幀（行太短、奇數 byte、行太長、少一行、多一行、行中途出現 VSYNC），之後要能恢復 |
| `cam_top` | `top_camera` 整體：初始化、擷取兩幀、跨時脈的統計值、七段顯示內容、SW0 重新初始化。擷取到的畫面存成 `sim/out/cam_top.ppm` |

修改 `ov7670_init.sv` 的暫存器表時，`sim/tb_camera.sv` 裡 `tb_cam_sccb` 的 `exp_tab` 要一起改，否則 `cam_sccb` 會失敗。

### 2. 接線

**接線前先確認模組版本、I/O 電壓與 SIOC / SIOD 上拉**（見[計畫第 3 節](docs/ov7670-plan.md#3-硬體與攝影機驗證)）。不可把 5 V 訊號接進 Pmod。相機電源依模組規格（常見為 3.3 V），並與 Nexys A7 共地。腳位定義在 `constr/nexys_a7_camera.xdc`：

| 相機腳位 | Pmod | FPGA 腳位 |
|---|---|---|
| D0–D3 | JA1–JA4 | C17、D18、E18、G17 |
| D4–D7 | JA7–JA10 | D17、E17、F18、G18 |
| HREF | JB1 | D14 |
| SIOC | JB2 | F16 |
| SIOD | JB3 | G16 |
| VSYNC | JB4 | H14 |
| RESET（低電位有效） | JB7 | E16 |
| XCLK | JB8 | F13 |
| PWDN（高電位有效） | JB9 | G13 |
| PCLK | JB10 | H16（時脈專用腳） |

FPGA 對 SIOC / SIOD 開了內部弱上拉；模組若沒有上拉電阻，建議另加 4.7 kΩ 上拉到相機的 I/O 電壓。XCLK 由 100 MHz 除頻得 25 MHz（OV7670 可接受 10–48 MHz）。

### 3. 建置與燒錄

板子接上 PROG/UART 埠（J6）與 VGA 螢幕：

```
cd build
vivado -mode batch -source build_camera.tcl -tclargs bit
vivado -mode batch -source program_camera.tcl
```

輸出在 `build/out_camera/`。去掉 `-tclargs bit` 則只做合成與報表。

### 4. 操作與判讀

| 控制 | 功能 |
|---|---|
| CPU_RESETN | 全部重置，相機的 RESET 腳也一起拉低 |
| BTNC | 重新執行 SCCB 初始化 |
| SW0 | 彩條測試圖（切換時自動重新初始化） |
| SW1 | VGA 改顯示 FPGA 自己產生的彩條（不經過相機），用來檢查 VGA 線與螢幕 |
| SW2 | 七段顯示器改顯示相機送出的原始 byte：第 120 行兩條彩條中央的像素，各 4 位 16 進位（先收到的 byte 在前） |
| SW4:3 | SW2 打開時選擇哪兩條彩條：00 = 第 1、2 條，01 = 第 3、4 條，10 = 第 5、6 條，11 = 第 7、8 條 |
| SW15:14 | 右邊三位數顯示的內容（見下表） |

**七段顯示器**（16 進位）：`[PID].[VER].[狀態].[三位數]`

- **PID.VER** 應為 `76.73.`（部分晶片版本 VER 為 `70`）。顯示 `FF.FF.` 表示 SCCB 沒有回應：檢查 SIOC / SIOD 接線、上拉與相機供電。
- **狀態**：`0` 初始化中，`1` 完成且 PID 正確，`E` 有 NACK 或 PID 錯誤。
- **右邊三位數**：

| SW15:14 | 顯示 | 正常值 |
|---|---|---|
| 00 | 好幀數 | 每秒約增加 30 |
| 01 | 壞幀數 | 維持不變 |
| 10 | 最後一行的 byte 數 | `280`（= 640） |
| 11 | 最後一幀的行數 | `0F0`（= 240） |

**LED**：LED0 初始化完成，LED1 PID 正確，LED2 曾出現 NACK，LED3 最後一幀正確，LED4 約每秒閃一次表示持續收到幀，LED15–5 是十字準星下像素的 R / G / B 高位元（可拿色卡對準檢查顏色）。

**VGA**：320×240 畫面放大 2 倍顯示成 640×480，中央有十字準星。

### 5. 建議的驗證順序

1. 確認 `76.73.` 與狀態 `1`：SCCB 正常。
2. 好幀數持續增加、`SW15:14 = 10 / 11` 顯示 `280` / `0F0`：像素時序與畫面大小正確。若壞幀數一直增加，先檢查 PCLK、HREF、VSYNC 接線與排線長度。
3. 打開 SW0 看彩條：確認色條順序、R / B 是否對調、畫面是否鏡像。
4. 關掉 SW0 拍實景，用色卡與直線確認顏色與畫面。顏色或範圍不對時調整 `ov7670_init.sv` 的暫存器表（記得同步改 `exp_tab`）。

### 尚未驗證

- **暫存器表**取自常見的公開設定與 Linux 驅動的預設值。彩條已在我們的模組上確認正確，實景顏色尚未確認。
- **PCLK 輸入延遲**在 `constr/nexys_a7_camera.xdc` 中是暫定值（15 ns / 0 ns），應換成資料手冊或實測值。
- **壞幀處理**：壞幀仍會寫進畫面緩衝，只是被計數，因此畫面可能短暫出現錯誤。這是上板測試用的設計，不是最終的 DDR2 存取路徑。

## Not committed

Build and simulation outputs, raw LiDAR recordings (`captures/`) and vendor documents (`reference/`) are gitignored. Some comments refer to the LD14P manual in `reference/`, which you need to obtain separately.

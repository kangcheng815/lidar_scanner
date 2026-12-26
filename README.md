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
| OV7670 360° 環拍 | `rtl/camera/top_ring.sv` | 轉台走走停停拍一圈 N 張（預設 26），每張經 USB-UART 傳到 PC，PC 端拼成全景（見〈[OV7670 360° 環拍](#ov7670-360-環拍)〉） |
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
- `cam_frame_buf.sv`：320×240 雙時脈畫面緩衝（寫入 PCLK、讀出 100 MHz），資料寬度 `DW` 可設（12 = RGB444，16 = 原始 RGB565）

`top_ring` 用同一組模組，另外接 `stepper_ctrl.v`（轉台）與 `uart_tx.v`（傳照片），並透過 `ov7670_init` 的單筆寫入埠在環拍期間鎖住自動曝光。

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
| `ring_capture.py`, `ring_stitch.py` | Receive an OV7670 photo ring from `top_ring` and stitch it into a 360° panorama |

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

各項測試各印一行 `PASS` / `FAIL`，全部通過時最後印 `ALL PASS`。測試台在 `sim/tb_camera.sv`，內含 SCCB 從端模型與 DVP 相機模型：

| 測試 | 內容 |
|---|---|
| `cam_sccb` | `ov7670_init` + `sccb_master`：匯流排協定與 SIOC / SIOD 時序、讀 PID / VER、160 筆暫存器寫入逐筆比對、彩條模式重新初始化、未接相機時回報 NACK |
| `cam_dvp` | `dvp_rx` + `cam_frame_buf`：重置後的殘缺幀要忽略、好幀逐像素比對、偵測 6 種壞幀（行太短、奇數 byte、行太長、少一行、多一行、行中途出現 VSYNC），之後要能恢復 |
| `cam_top` | `top_camera` 整體：初始化、擷取兩幀、跨時脈的統計值、七段顯示內容、SW0 重新初始化。擷取到的畫面存成 `sim/out/cam_top.ppm` |
| `ring` | `top_ring` 整體（`sim/tb_ring.sv`，縮小參數：每圈 72 半步、3 張）：從 UART 線上解碼封包，檢查標頭、位置、CRC-32、每張照片是一整張完好的幀（每 3 幀故意壞 1 幀）、環拍中 COM8 = E0 之後回到 E7、離開原點時拒絕再開始、BTND 回原點。約需數分鐘 |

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

## OV7670 360° 環拍

相機裝在轉台軸心上、鏡頭水平朝外、**直式**（感光元件長邊垂直）。OV7670 視角只有 25°（長邊），直式時一張照片涵蓋水平 18.9° × 垂直 25°。`top_ring` 讓轉台只往前轉一圈，停在 N 個等分位置上各拍一張：

移動 → 等待穩定（settle）→ 等目前這幀結束 → 收下一張完整無誤的幀（壞幀會計數並改收下一幀）→ 鎖住緩衝 → 經 USB-UART 傳給 PC → 下一個位置

預設 N = 26（每張間隔 13.85°，相鄰重疊約 27%）。

> **線材注意**：`top_ring` 會往同一方向轉滿 360°，比掃描器的單向 200° 多很多（見 [live-board.md](docs/live-board.md)）。上板前先確認 LiDAR 與相機的線材能跟著轉一整圈，否則把 LiDAR 線拔掉、只接相機再測。要在掃描器上替點雲上色，請用下面的「點雲上色」建置，它只轉 200°。環拍開始時把 COM8 設為 `E0`，鎖住自動曝光／增益／白平衡（沿用當時的值），讓整圈亮度一致；拍完寫回 `E7`。

### 建置、燒錄、接線

```
cd build
vivado -mode batch -source build_ring.tcl -tclargs bit
vivado -mode batch -source program_ring.tcl
```

腳位在 `constr/nexys_a7_ring.xdc`：相機同 `nexys_a7_camera.xdc`（JA / JB），步進馬達 ULN2003 IN1–IN4 接 JC1–JC4（同掃描器），照片從 PROG/UART 的 micro-USB 傳出（921600 baud）。

### 操作

| 輸入 | 功能 |
|---|---|
| CPU_RESET | 全部重置；目前轉台位置當作 0 |
| BTNC | 重新跑 SCCB 初始化 |
| BTNU | 開始環拍（需初始化完成、PID 正確、轉台在原點） |
| BTND | 按住：環拍後轉回原點（含收線的反轉與往前消除背隙） |
| SW0 | 彩條測試圖 |
| SW1 | 馬達開。關閉時原地拍 N 張（測試傳輸用） |
| SW2 | 環拍中仍讓自動曝光運作（平常關） |
| SW5:4 | 每圈張數：00 = 26、01 = 18、10 = 36、11 = 52 |
| SW7:6 | 移動後等待：00 = 300 ms、01 = 100 ms、10 = 600 ms、11 = 1 s |

七段顯示器：`[張號 k].[N].[狀態][重試數]`，狀態 0 待機、1 鎖曝光、2 移動、3 等待穩定、4 擷取、5 傳送、6 釋放、7 完成。LED0 初始化完成、1 PID 正確、2 NACK、3 曝光已鎖、4 移動中、5 等待穩定、6 擷取中、7 傳送中、8 環拍完成、9 不在原點（按 BTND）、15 幀心跳。VGA 顯示即時畫面，傳送中為黑畫面。

每張照片傳輸約 1.7 秒（153,628 byte），26 張一圈約 1 分鐘。

### PC 端

```
pip install -r requirements.txt
python tools/ring_capture.py --list
python tools/ring_capture.py --port COM5          # 等待照片，按 BTNU 開始
python tools/ring_stitch.py captures/ring_<時間>
```

`ring_capture.py` 檢查每張的 CRC，存成 `captures/ring_<時間>/shot_NN.png`（已轉成直式）與 `ring.json`（每張的轉台位置與 yaw）。**第一次請確認 `--rotate`**：天空朝上就對，否則改用 `--rotate ccw`。`--raw` 會另存原始位元組，可用 `--file` 重播。

`ring_stitch.py` 把每張照片用針孔模型投影成等距長方（equirectangular）全景，邊緣羽化混合，輸出 `panorama.png`、`panorama_mask.png`（有拍到的地方）與 `panorama.json`（投影參數，之後替點雲上色要用）。轉台方向（`--direction`）預設自動判斷：兩個方向都試，取相鄰照片重疊處最一致的。`--fit-fov` 會在 `--fov` ±4° 內找最佳視角（約多花 1–2 分鐘），鏡頭未校正前建議使用。用合成場景測試過：能找回正確方向與 25.00°，全景與原場景平均誤差 0.6%（RGB565 量化誤差）。

### 測試結果

- **建置**：`top_ring.bit` 時序通過（WNS +1.66 ns），用約 1.5% LUT、40 / 135 個 Block RAM。
- **模擬**：`sim/run_camera_sim.ps1` 四項全部 PASS。`ring` 測試跑一圈 3 張，從 UART 線解碼並檢查標頭、位置、CRC、每張是一整張好幀（每 3 幀故意壞 1 幀）、曝光鎖定與 BTND 回原點。
- **PC 工具**：用已知場景合成一圈 26 張（其中一個封包故意損壞），`ring_capture.py` 丟掉壞封包、收齊 26 張；`ring_stitch.py` 自動找回正確方向與 25.00° 視角，全景與原場景平均誤差 0.6%。

### 第一次上板檢查

1. **`--rotate`**：看第一圈的照片，天空朝上就對，否則改用 `--rotate ccw`。
2. **settle 時間**：照片若模糊（轉台還在晃），用 SW7:6 加長等待時間。
3. **拼接接縫或鬼影**：代表鏡頭光心沒有剛好在轉軸上，或鏡頭有畸變。拼接程式假設相機在軸上、沒有畸變。

### 尚未驗證（環拍）

- 未上板測試。921600 baud 需要 PC 端的 FTDI 驅動支援（Nexys A7 的 FT2232 可以）。
- 相機光心若不在轉軸上，近處物體在重疊區會有視差、拼接出現鬼影；這版只做純旋轉的投影。
- 鏡頭畸變未校正；OV7670 常見鏡頭的畸變不大，但重疊處仍可能看到接縫。

## 點雲上色（FPGA，細掃版）

`build_scan.tcl ... color` 是細掃版（[live-board.md 的慢速細掃版](docs/live-board.md#慢速細掃版)）加上相機：**掃描時在轉台停站的空檔順便拍照**，掃完後 FPGA 用照片替每個點上色，VGA 直接看彩色點雲。原本的 `fine`、`live` 建置不受影響。

為什麼不先環拍一圈再掃描：轉台只能單向轉約 200°（線材），環拍一圈 360° 會扯線；而掃描本來就會停在每個角度，照片在掃描途中拍，涵蓋範圍完全一樣，也省掉一次來回。

### 幾何與假設

- 相機光心在轉軸上、在 LiDAR 中心正上方 **70 mm**，鏡頭水平朝外、**直式**安裝，長邊視角 25°（所以每張水平 18.9° × 垂直 25°）。
- 一圈分 26 個拍照位置（每 13.85°），照片存 DDR2，最多 16 張；200° 內實際會拍到第 0～14 張。
- 每個點挑方位角最接近的照片；落在照片外就試相鄰那張，兩張都不行就不上色。點和照片中心的水平夾角超過 30° 不用。
- **上色範圍有限**：水平約 −9°～+203°（以相機起始朝向為 0°），垂直只有相機高度 ±12.5°（3 m 外約為離地 0.7～2.0 m）。地板、天花板和背面不會有顏色，維持原本的高度色。隨機房間測試中約 11～12% 的點會被上色。
- 上色在每次掃描結束、對齊高度之前做，約每點 130 個時脈，一次細掃數秒。之後多站位對齊會帶著顏色一起移動。

### 建置、燒錄、接線

```
vivado -mode batch -source build/build_scan.tcl -tclargs bit color
```

輸出 `build/out_live/color/room_color.bit`。用 Vivado Hardware Manager 載入（`program_live.tcl` 只認 fine / live）。接線同細掃版，相機腳位同 `nexys_a7_camera.xdc`（JA 資料、JB 控制，見 `constr/nexys_a7_color.xdc`）。

### 操作

其他開關與按鈕同細掃版。新增：

| 開關 | 功能 |
|---|---|
| SW15 | 上：之後開始的掃描要拍照。下：不拍照，掃描速度與一般細掃版相同 |
| SW14 | 上：有顏色的點顯示照片顏色。下：全部顯示原本的高度色。隨時可切換 |
| SW7:6 | 相機起始朝向，每格 90°，逆時針（俯視）：00 = 朝正前方箭頭、01 = 左、10 = 後、11 = 右 |
| SW13:8 | 朝向微調，有號數（二補數），每格 1°，−32°～+31° |
| SW5 | 照片轉正的方向：下 = 感光元件順時針轉 90°，上 = 逆時針 |

**SW13:5 在每次掃描結束時讀取**。設錯了只能用 SW3 重掃那一次，無法事後重新上色（對齊會改動點的高度）。

七段顯示器的小數點（由左至右）：第一個 = 相機已初始化，第二個 = 曝光已鎖（拍照的掃描進行中），最右邊 = 最近一次掃描有點被上色。拍照掃描期間自動曝光／白平衡鎖住（COM8 = `E0`），掃完恢復（`E7`），整圈亮度一致。壞幀會自動重拍（每張最多試 4 次、每次最多等 1 秒，都失敗就略過那張，那個方向不上色）。

### 第一次校正朝向

1. SW15 上、SW14 上，SW13:5 全下，掃一次。
2. 看 VGA：彩色的牆和物體應該和點雲的形狀重合。若顏色整體左右錯開 90° 的倍數，調 SW7:6；錯開幾度就調 SW13:8；照片上下顛倒（顏色在上下方向對不上）就切 SW5。
3. SW3 上，重掃一次確認。對好之後把數值記下來，或改 `top_scan.sv` 的 `CAM_YAW`（65536 = 360°）重建。

### 模擬

```
powershell -File sim/run_color.ps1
```

- `point_color`：以 `tools/color_model.py`（浮點參考）產生 3000 個點的房間和照片表，四種設定（朝向 90°、200° 順時針、−37.5° 逆轉照片、311° 順時針 + 逆轉照片），RTL 選的像素與浮點投影最多差 0.28 像素。
- `photo_store`：相機模型連續送幀（每 5 幀壞 1 幀）、記憶體隨機延遲；檢查只在該拍的站停下、4 張照片逐像素正確、壞幀重拍、曝光鎖定與恢復、SW15 關閉時完全不介入。
- 最後編譯整個彩色版 `top_scan`。

### 尚未驗證（上色）

- 未上板。相機朝向、照片轉向與 70 mm 高度差都需要上板確認。
- 沒有鏡頭畸變校正；照片邊緣的顏色可能偏移幾個像素。
- 近處物體：相機和 LiDAR 不在同一點，被前景擋住的背景點可能拿到前景的顏色（沒有遮擋判斷）。
- 要更完整的顏色（地板、天花板、補洞）仍請用 PC 端的 `ring_stitch.py` 與 DL 補圖。

## Not committed

Build and simulation outputs, raw LiDAR recordings (`captures/`) and vendor documents (`reference/`) are gitignored. Some comments refer to the LD14P manual in `reference/`, which you need to obtain separately.

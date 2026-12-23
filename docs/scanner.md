# 單站掃描器｜執行與驗收

如果要把真實點雲顯示到 VGA，請使用[實測版單向掃描](live-board.md)。本頁是單向掃描並匯出點雲的版本。

[設計與演算法](implementation-plan.md) · [RTL](../rtl/scan/) · [模擬](../sim/tb_scan.sv)

若馬達與 LiDAR 尚未裝在同一座轉盤，請先用[板上回放與 VGA 測試](mock-board.md)。以下是使用 JD1 實測資料的掃描版本。

## 不接板子也能跑

在專案根目錄開 PowerShell，準備 Python 3、NumPy 和 Vivado 2024.2。預設路徑為 `C:\Xilinx\Vivado\2024.2\bin`，可用環境變數 `VIVADO_BIN` 修改。

```powershell
powershell -ExecutionPolicy Bypass -File sim\run_scan.ps1
powershell -ExecutionPolicy Bypass -File sim\run_scan.ps1 -Full
```

快速模式用 4 個剖面與不等步距驗證流程，結果放在 `sim/out/scan_quick/`。完整模式用 [scan.mem](../data/scan.mem) 的預設 120 個位置、4096 半步及 32768 點顯示上限，結果放在 `sim/out/scan/`。兩者都產生測試向量、RTL 記憶體讀回檔 `rtl_room.hex` 和可用 CloudCompare 或 MeshLab 開啟的 `rtl_room.ply`（公尺）。每次執行覆寫該模式的同名結果。

[scene_model.py](../tools/scene_model.py) 模擬 4 m × 4 m × 2.6 m 房間與一個矮箱。每圈 60 包，每包 12 點，其中一點刻意設為無回波。起點 359°，跨 0° 後仍須繼續收滿一圈。測試會在轉盤移動時傳送舊封包，第二面先送錯誤資料再故意破壞 CRC，驗證重掃覆寫。比對每筆 64-bit 記錄、整張格網及兩幀停頓讀取。另以浮點射線結果檢查定點誤差小於 1 mm，這項誤差僅適用於合成場景。

測試採每個 UART bit 8 拍的縮放時序，運行實際的步進控制器與 AXI 橋接器。AXI 後端為可插入等待的 RAM，沒有模擬 DDR2 電氣行為或機構失步。[邊界測試](../sim/tb_scan_edges.sv) 另驗證角度缺口、零回波、反向安裝與偏移、座標超界、匯出位元順序、出生點阻擋和顯示點數上限。原 M1 的 100 MHz 錄檔測試仍使用 `sim/run_sim.ps1`。

## 校正與建置

1. 確認 LD14P 側放，0° 端水平朝前，從後往前看上蓋預設朝右。若相反，將 `scan_core` 的 `COVER_RIGHT` 設成 0。預設雷射中心離地 `HEIGHT=1300` mm，徑向、側向偏移 `RADIAL=LATERAL=0`。HEIGHT 已包含垂直安裝偏移。
2. 依實測調整每圈半步數、轉向、水平零位。下列指令重建預設表，順時針轉則加 `--clockwise`。同步調整 `scan_core` 的 `SPR` 和 `PLANES`。完整模擬會檢查預設表，若改機構設定也要調整模型。預設馬達速度 500 半步/s、等待停穩 50 ms、傳輸保護 10 ms，之後丟到下一個封包尾。這些時間和 2° 最大角差須依實測調整。
3. 使用 Vivado 2024.2 內附的 Nexys A7-100T D.0/1.3 板卡定義產生 MIG。若缺少 `mig.prj`，先安裝該板卡檔。建置只產生檔案，不會自動燒錄。

```powershell
python tools/gen_scan_table.py --steps 4096 --planes 120 --offset 0
cd build
vivado -mode batch -source build_scan.tcl -tclargs bit
```

在 Hardware Manager 載入 `build/out_scan/top_scan.bit`。板上以 100 MHz 輸入 MIG，掃描與 AXI 共用 81.25 MHz UI 時脈。板上 DDR2 校正、UART 雜訊、實際安裝方向及馬達定位仍需實測。

## 板上操作

* LD14P TX 接 JD1，JC1～JC4 依序輸出 ULN2003 IN1～IN4。感測器內建轉速模式、外部供電和共地接法見 [SPEC §2–3](../SPEC.md)。板上 USB-UART 用於讀回場景。
* 先人工對準零位，重置後等待 LED14 亮。開啟接收程式後再按 BTNC。馬達的 `zero` 僅清步數，沒有尋原點感測器。每次重置只掃一站，重掃前重新對準。掃描完成後馬達解除保持。
* LED15 為場景有效，14 為 DDR2 校正完成，13 為收點中，12 為馬達移動中。LED11～8 為錯誤碼，1 表示定位失敗或重試耗盡，2 表示容量不足，3 表示記憶體錯誤或逾時，4 表示場景無效。LED6～0 顯示剖面編號。LED7 在掃描中顯示曾經重試，完成後顯示 SW[13:7] 列、SW[6:0] 欄的障礙格。原點位於第 64 列、第 64 欄。
* 在專案根目錄執行下列指令，將 COM5 換為實際埠號。需要 pyserial 和 NumPy。

```powershell
python tools/scan_to_ply.py --port COM5 --out captures/room.ply
```

每次完成後板上自動傳送一次顯示點列，230400 baud、8N1、每點 8 bytes、低位元組先送。PC 端以一秒閒置或 32768 點結束。這是除錯用的原始資料流，無表頭、長度或校驗碼。若中途接入或整筆遺失，可能無法偵測。模擬的 PLY 包含完整點雲，板上 USB 匯出的是抽樣後的點列。

## 遊戲整合介面

實例化 [scan_core.sv](../rtl/scan/scan_core.sv) 並共用記憶體後端。等 `scene_valid` 後送一拍 `frame_start`，共讀 `display_count` 筆。僅在 `valid && ready` 時接收，最後一筆同時有 `last`。前一幀結束前勿重新觸發。完整點數為 `count`。碰撞格用 `grid_addr={row,col}` 查詢，下一拍讀 `occupied`。每格 100 mm，範圍為 X、Y 各 [−6400,6400) mm，格外由遊戲端阻擋。單站出生點固定原點、朝向 +X，地板 Z=0。遊戲接入前須實測 DDR2 延遲和幀率。

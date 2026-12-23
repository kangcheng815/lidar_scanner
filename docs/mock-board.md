# Nexys A7 上板測試｜馬達、LiDAR 與 VGA

**要顯示實際房間，請改用[實測單向掃描指南](live-board.md)。** 本頁的 mock 版本只顯示固定房間，馬達單向前進後停在終點。

**第一次測試請把 SW0 撥到 0。** 載入 `build/out_mock/vga/top_scan.bit`，等 LED14 亮，再短按一次中央按鈕 BTNC。約半分鐘後，LED15 應亮起，VGA 應顯示橙色箱子。**掃描期間黑畫面是正常的。**

本次測試可在馬達和 LiDAR 分開放置時完成。FPGA 用內建封包重建固定房間，另用 JD1 監測實體 LiDAR。因此，移動實體 LiDAR 前方的物品不會改變畫面。**請分別驗收畫面、馬達實際轉動和 LED7 收訊。**

## 1. 選擇測試方式

| 手邊的設備 | 可以驗證 | 通過條件 |
|---|---|---|
| FPGA、電腦、VGA 螢幕 | 內建封包回放、座標轉換、DDR2 讀寫和渲染 | LED14、LED15 亮，畫面符合下方範例 |
| 再接步進馬達與 ULN2003 | 實體馬達是否跟著掃描流程轉動 | 軸上標記分步前進，最後接近半圈 |
| 再接 LD14P | 實體 LiDAR 是否持續送出有效封包 | LED7 在掃描前後都能持續亮起 |

設備都備齊時，可一次接好跑完三項。若要分段排查，每次改接線前先關閉電源，重新上電後再載入 bitstream。

## 2. 接線與上電前檢查

依 [SPEC §2–3](../SPEC.md) 的供電配置，**LiDAR 與馬達驅動板使用外部 5 V，外部電源 GND 與 FPGA 共地。不要從 PMOD VCC 供電給這兩個裝置。**

| 設備端 | 連接位置 | 檢查重點 |
|---|---|---|
| 電腦 USB | Nexys A7 的 J6（PROG/UART） | 使用可傳資料的 USB 線 |
| 螢幕 | VGA | 螢幕選擇 VGA 輸入，支援 640×480 |
| LD14P TX | JD1（H4） | 感測器傳送端接 FPGA 接收端 |
| LD14P RX | GND | 本測試使用內建轉速模式，上電前接好 |
| ULN2003 IN1、IN2、IN3、IN4 | JC1、JC2、JC3、JC4 | 按順序一對一接線，馬達接 ULN2003 |
| LD14P 與 ULN2003 的 GND | 外部電源 GND、Nexys A7 GND | 三者共地 |

- [ ] 在馬達軸或轉盤貼一個方向標記，記下起點。確認旋轉範圍內沒有線材或障礙物。
- [ ] 將 SW0 撥到 0，放開 BTNC 和 CPU_RESETN，再上電。LD14P 可先持續旋轉。
- [ ] 不需要執行 PC 封包發送程式，也不需要匯入 PLY。

## 3. 載入正確的 bitstream

**兩個版本都叫 `top_scan.bit`，請核對完整路徑。** 有 VGA 回放功能的是 `build/out_mock/vga/top_scan.bit`。`build/out_scan/top_scan.bit` 是[實測掃描器](scanner.md)，只會透過 USB 匯出點雲。

### 已有 bitstream，使用 Vivado Hardware Manager

1. 開啟 **Hardware Manager → Open Target → Auto Connect**。
2. 找到 `xc7a100t`，按右鍵選 **Program Device**。
3. 在 **Bitstream file** 選擇 `build/out_mock/vga/top_scan.bit`，按 **Program**。
4. 等待下載完成，直接進入第 4 節。JTAG 載入斷電後失效，不會改寫 Flash。

### 使用 PowerShell，或找不到 bitstream

在專案根目錄執行。若安裝位置不同，修改第一行。建置輸出未納入 Git，第一次取得專案時可能需要自行建置。

```powershell
$vivado = 'C:\Xilinx\Vivado\2024.2\bin\vivado.bat'
Test-Path .\build\out_mock\vga\top_scan.bit
```

若結果為 `False`，或剛修改過 RTL、測試資料，先執行下列建置命令。需要 Python 3 和 Vivado 2024.2 的 Nexys A7-100T 板卡檔。看到 `write_bitstream completed successfully` 後再繼續。

```powershell
& $vivado -mode batch -source build/build_scan.tcl -tclargs bit mock
```

先偵測硬體。這一步不會下載程式。

```powershell
& $vivado -mode batch -source build/program_mock.tcl
```

確認 `JTAG targets` 有一個目標，且 `Artix-7 100T devices` 列出一顆 `xc7a100t`，再執行下載。

```powershell
& $vivado -mode batch -source build/program_mock.tcl -tclargs load
```

## 4. 實際跑一輪

| 時機 | 操作 | 預期結果 |
|---|---|---|
| 下載後 | 先不要按按鈕 | LED14 亮，表示 DDR2 校正完成。螢幕保持黑色。 |
| 啟動前 | 若有接 LD14P，觀察 LED7 | LED7 持續亮，代表最近 250 ms 收到過 CRC 和角度都合格的量測封包。 |
| 啟動 | **短按 BTNC 一次並放開** | LED13 先亮，在原位收第 0 個剖面。馬達稍後才開始移動。 |
| 掃描中 | 同時看馬達標記、LED12、LED13 | LED12 亮時發出移動命令，停穩後 LED13 亮起收點。LED6～0 顯示剖面編號，逐步從 0 增加到 119。 |
| 約半分鐘後 | 等馬達停止，觀察 LED15 和 VGA | 馬達解除保持，LED15 亮後出現固定畫面。LED11～8 應全滅。 |
| 完成後 | 比對起點標記和畫面 | 最後一面為 119，LED6～0 從高位到低位是 `1110111`。馬達共收到 2031 個半步命令，以每圈 4096 半步計算約為 178.5°。 |

**預期畫面（SW0 = 0）**　左側可見牆角，下方是棋盤地板，橙色箱子位於中央偏右。下圖取自 xsim 的 VGA 輸出。顏色用於辨認空間邊界。

![VGA 模擬畫面，藍色牆面、棋盤地板與橙色箱子](mock-vga.png)

### 重跑或切換灰階

每次重置只掃一輪。掃完再按 BTNC 不會重啟，切換 SW0 也不會讓已完成的畫面重畫。

1. 確認馬達停止、線材有足夠活動空間。若要比對轉角，先讓機構回到相同起點。控制器把啟動時的位置當作零點，沒有自動尋原點。
2. SW0 撥到 0 看診斷配色，撥到 1 看模擬點雲的反射強度灰階。灰階下牆面與地板顏色接近，箱子較暗。
3. 按下並放開 **CPU_RESETN**，等 **LED14** 重新亮起，再短按 **BTNC**。保持 SW0 設定直到 LED15 亮。

## 5. 沒有得到預期結果時

先記下 **LED11～8** 和 **LED6～0** 再重置，以免失去錯誤碼與剖面編號。

| 現象 | 優先檢查 |
|---|---|
| 找不到 JTAG 目標 | 確認板子已上電、USB 接在 J6、線材能傳資料。若連接多塊板，使用 Hardware Manager 選定目標。 |
| LED14 一直不亮 | 確認載入正確版本、CPU_RESETN 已放開。重置後仍不亮，先排查 DDR2 校正。 |
| LED7 不亮，但畫面正常 | 檢查 LD14P 是否旋轉、TX 是否接 JD1、RX 是否在上電時接地，以及電源與共地。內建回放可獨立完成。 |
| LED12 閃動，馬達軸不轉或只抖動 | LED12 只能確認控制命令。關電後檢查 ULN2003 供電、共地、馬達插頭及 IN1～IN4 順序。 |
| LED14 亮，按 BTNC 沒有進度 | 若 LED15 已亮，先依上節重置。若 LED15 未亮，檢查 LED11～8，再確認使用中央按鈕。 |
| LED15 亮，螢幕仍黑 | 確認螢幕輸入、VGA 線和 bitstream 路徑。實測掃描器的 LED15 也會亮，但沒有 VGA 輸出。 |
| 移動真實物品，畫面沒有變化 | 符合本測試設計。畫面來自固定測試封包，實體 LiDAR 只影響 LED7。 |

### 錯誤碼速查

依序讀 **LED11、LED10、LED9、LED8**。亮為 1，滅為 0。例如只有 LED9 亮就是 `0010`。

| 燈號 | 意義 | 下一步 |
|---|---|---|
| `0000` | 未回報錯誤 | 依上表檢查進度與連線 |
| `0001` | 定位逾時或剖面重試耗盡 | 記下停在哪一面，重跑確認是否可重現。此版本的收點資料來自板內。 |
| `0010` | 點雲容量不足 | 確認使用預設 120 面測試資料和對應的 bitstream |
| `0011` | AXI 錯誤或記憶體逾時 | 重置並確認 LED14，再檢查 DDR2 讀寫 |
| `0100` | 場景無效 | 檢查點數、抽點數量及出生點是否被障礙物阻擋 |

## 6. 團隊驗收紀錄

每輪複製一列，未接的裝置填「未測」。LED7 能確認通訊，測距精度與轉台對位留待機構整合後另測。

| 日期／測試人 | SW0 | LED14 | LED7 | 馬達實際轉角 | 最後剖面 | LED11～8 | LED15／畫面 | 耗時／備註 |
|---|---|---|---|---|---|---|---|---|
|  | 0 |  |  |  |  |  |  |  |

## 附錄｜沒有板子時跑模擬

在專案根目錄執行，需要 Python 3、NumPy 和 Vivado 2024.2。若 Vivado 安裝位置不同，先設定 `$env:VIVADO_BIN` 指向其 `bin` 目錄。

```powershell
powershell -ExecutionPolicy Bypass -File sim/run_mock.ps1
```

確認輸出同時出現 `PASS mock` 和 `PASS VGA`，再開啟 `sim/out/mock/vga/mock_vga.png`。預設案例比對 86,280 個世界點、16,384 個碰撞格、32,768 個顯示點及 307,200 個可見像素。模擬使用 AXI 記憶體模型，實體 DDR2、機械轉動與 JD1 接線仍需依第 4 節驗收。

[回放資料產生器](../tools/mock_rom.py) · [整合測試](../sim/tb_scan.sv) · [板端頂層](../rtl/scan/top_scan.sv) · [掃描腳位](../constr/nexys_a7_scan.xdc) · [VGA 腳位](../constr/mock_vga.xdc)

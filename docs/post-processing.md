# 在 FPGA 上減少點雲雜訊

目標是讓牆面更穩定、減少懸空雜點，同時保留桌緣和細柱。實測版自動啟用，馬達單向約 200°、401 站。操作見 [上板指南](live-board.md)。

```text
LD14P → UART / CRC → 排除 <200 mm → FIFO → range_filter
      → 安裝角度轉換 → XYZ → DDR2 → scene_prepare → game_render → VGA
```

濾波在每一站收點時進行。此時仍知道雷射的順序與轉台站號，能直接調整距離。轉頭時只需重畫已處理的點雲。原有畫面補洞及輪廓處理保留，Mock 與匯出路徑維持原始流程。

## 選型

| 方法 | 適用性 |
|---|---|
| [OpenCV 中值、雙邊濾波](https://docs.opencv.org/4.13.0/d4/d86/group__imgproc__filter.html) | 適合在電腦上試算。中值可能吃掉僅一束寬的物體。雙邊濾波兼顧位置差與數值差，值得借用這個原則。 |
| [AMD Vitis Vision bilateralFilter](https://docs.amd.com/r/2023.1-English/Vitis_Libraries/vision/api-reference.html_2_10?section=bilateral-filter) | 該版介面列出 8 位元單通道與三通道影像。現有輸入是帶角度、不等距且有缺點的 16 位元毫米資料，直接套用需轉格式與重排。 |
| [PCL 統計離群點移除](https://pointclouds.org/documentation/statistical__outlier__removal_8h_source.html) | 在 XYZ 空間找近鄰、統計全域距離分布。適合離線比較，需要額外索引及記憶體存取。 |
| [深度圖保邊平滑](https://dev.realsenseai.com/docs/tuning-depth-cameras-for-best-performance/) | 大深度落差處停止平滑。本版以角度和距離門檻決定是否平均，使用整數比較、加法和位移，省去完整雙邊權重計算。 |

## 每筆回波的處理

[range_filter.sv](../rtl/scan/range_filter.sv) 由 [scan_core.sv](../rtl/scan/scan_core.sv) 接入。L、C、R 是同一圈的前、中、後距離，P 是上一站近似同角度的原始距離。這些參數是可調的初始值，尚未以實機標定。

1. 只處理前後角距均在 (0°, 0.80°] 的 C。角度差可跨 360°，每站首尾原樣輸出。缺點造成大間距就跳過平滑，不插入新點。
2. 以原始角度每 0.64° 分桶。只取上一站同桶最後一筆保留點，角差須 ≤0.28°。第一站或無匹配時仍可做同圈平滑。
3. 令 `T = 24 + floor(min(C,8192)/64)` mm。1 m 時 T 為 39 mm。若 L、R 各自與 C 相差不超過 T，令 `V = floor((L+2C+R+2)/4)`。若 P 同時與 C 相差不超過 T/2，再輸出 `floor((3V+P+2)/4)`。否則只用 V。
4. 深度突變時保留 C，只有滿足以下全部條件才刪除。P 有匹配、L 與 R 及 L 與 P 差值都 ≤T、C 距三者各自皆 >3T，且 C 比 L 遠或強度低於 96。這樣能保留強回波的窄前景。刪除後下一點不平滑，避免跨洞混合。
5. 輸出角度與強度不變。歷史表交替使用兩組 1024 × 22 位元，存保留點的原始距離和桶內角度，避免迭代模糊。每次開始與重試花 1024 拍清空本次寫入區。下游忙碌時保持輸出，最後一點送完才允許換站。

## 如何重現結果

在專案根目錄用 Python、NumPy 與 Vivado 2024.2 執行。Python 僅用於測試與生成預覽。

```powershell
powershell -ExecutionPolicy Bypass -File sim/run_filter.ps1
powershell -ExecutionPolicy Bypass -File sim/run_live.ps1
powershell -ExecutionPolicy Bypass -File sim/run_scan.ps1
```

[完整測試](../sim/evaluate_filter.py) 使用固定亂數種子 7670。[整數模型](../tools/range_model.py) 產生預期值，XSim 逐筆比對 401 站。合成房間每站 667 筆，假設站角抖動標準差 0.1°、距離雜訊標準差 12 mm，另以 0.5% 機率注入 ±450 mm、強度 70 的突波。

| 指標 | 處理前 | 處理後 |
|---|---:|---:|
| 合成輸入點數 | 267,467 | 266,656 |
| 合成正常回波的配對距離 RMSE | 12.02 mm | 8.02 mm |
| 注入突波剩餘數 | 1,318 | 507 |
| 兩塊細板正常回波 | 1,398 | 1,398 |
| 固定位置實錄的分桶標準差中位數 | 3.57 mm | 2.98 mm |

RMSE 以實際抖動後的射線為基準，未計入馬達角度造成的 XYZ 誤差。這組合成資料沒有誤刪正常點，真實場景中的弱反射細物仍可能消失。下圖是模型預覽，每張各自抽樣至 131,071 點，個別像素也會因抽樣位置改變。

| 濾波前 | 濾波後 |
|---|---|
| ![合成房間原始點雲](filter-before.png) | ![合成房間濾波點雲](filter-after.png) |

實錄用 [ld14p_real.bin](../sim/data/ld14p_real.bin) 的 60 個完整圈模擬相鄰站，36,206 筆有效回波均保留。以 0.5° 分桶，取至少 20 筆的 660 桶計算重複性。此資料沒有轉台運動或距離真值，無法據此推論實機絕對精度。另有 UART 回放測試驗證 6,040 筆實錄回波與四個 VGA 視角。

## FPGA 實作結果

Vivado 2024.2、XC7A100T 實測版的合成報告列出 11,395 / 63,400 LUT、97.5 / 135 BRAM、13 / 240 DSP。Vivado 對歷史表發出 Synth 8-6849，未採用指定的 block RAM，改用分散式 LUT RAM。與 180° 濾波版相比增加 3 LUT，BRAM 與 DSP 用量不變。繞線後 WNS +0.435 ns、WHS +0.024 ns，通過已設定的時序約束。若未來需要省 LUT，可重寫歷史表為單一寫入位址與資料的同步 RAM，再重新量測。

另可執行 `powershell -ExecutionPolicy Bypass -File sim/run_detail.ps1`，單獨比對滿載 131,071 點的渲染器與 76,800 個畫素。

## 上板比較

1. 距掃描中心約 1 m 放兩片寬 80 mm、間隔 60 mm 的直板，後方保留平牆。標記起點與 200° 終點，固定底座和物件。
2. 若用舊版 `room_fine.bit` 作比較，注意該版只走 180°，點雲取樣也會隨行程改變。只比較濾波效果時，請用上方同一份輸入的模擬結果。每次掃描結束後斷電，安全地將機構和線材復位再做下一次。切勿從終點再次啟動。
3. 依[上板指南](live-board.md) 載入 `room_filtered_200.bit`。同一 SW2 設定下按 BTNC 一次，等 LED15 亮，按空白鍵看正前方。比較牆前散點、直板中間空隙及桌緣，按 B 查看背面。
4. 若整面牆重影或接縫固定偏移，先檢查實際轉角、轉軸偏心與安裝傾斜。濾波器沒有編碼器回授，無法還原失步。若弱反射細物消失，先降低 WEAK 再重測。放寬 T 可能使台階邊緣變鈍。

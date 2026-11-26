# bladeRF 2.0 Sweep API 使用教學

適用：bladeRF 2.0 micro xA4，載入本專案的 `sweep` FPGA revision，libbladeRF 來自本工作樹（分支 `bladeRF2_sweep_ext`）。公開 API 宣告在 [bladeRF2.h](../bladeRF/host/libraries/libbladeRF/include/bladeRF2.h) 的 `FN_BLADERF2_SWEEP` 群組。

## 1. 概念

- **plan**：`bladerf_sweep_plan()` 把「想要的」設定（頻率範圍、取樣率、每步可用頻寬、dwell、偵測器）換算成硬體實際值，為每個 LO 位置建立 AD9361 Fastlock profile，並確認 FPGA 有掃頻偵測器。約 2 s（141 步）。
- **run**：`bladerf_sweep_run()` 讓裝置自主跑完一輪 LO 序列，FPGA 對每個 dwell 做 1024 點 FFT、AVG/MAX 累積，以精簡框架經 RX 樣本路徑回傳；函式回傳時 `result.power` 已是拼接好的完整頻譜。
- **stop**：`bladerf_sweep_stop()` 離開掃頻模式，RX 回到一般 IQ 用途。plan 仍可再用。

第一次 `run` 會接管 RX（取代你先前的 `bladerf_sync_config`、把 RX mux 切到 FFT 模式並啟用通道），之後連續 `run` 不重新設定，所以掃描率最高。

## 2. 最小範例（C）

```c
#include <libbladeRF.h>

struct bladerf *dev;
bladerf_open(&dev, "*:serial=d8a5");
bladerf_set_tuning_mode(dev, BLADERF_TUNING_MODE_HOST);

/* 增益走一般 API（規格 §8.3），建議手動增益 */
bladerf_set_gain_mode(dev, BLADERF_CHANNEL_RX(0), BLADERF_GAIN_MGC);
bladerf_set_gain(dev, BLADERF_CHANNEL_RX(0), 50);

struct bladerf_sweep_config cfg = {
    .start_freq_hz       = 400000000ull,
    .stop_freq_hz        = 6000000000ull,
    .sample_rate_hz      = 61440000,
    .usable_bandwidth_hz = 40000000,
    .dwell_time_ns       = 100000,
    .fft_size            = 1024,
    .power_mask          = BLADERF_SWEEP_POWER_AVG | BLADERF_SWEEP_POWER_MAX,
    /* .rx_both = false, .lo_spur = BLADERF_SWEEP_LO_SPUR_REMOVE (零初始化即預設) */
};
struct bladerf_sweep_plan plan;
bladerf_sweep_plan(dev, BLADERF_CHANNEL_RX(0), &cfg, &plan);

struct bladerf_sweep_result res = {0};
res.power                 = malloc(plan.result_buffer_bytes);
res.power_capacity_values = plan.result_value_count;

for (int i = 0; i < 100; i++) {
    int status = bladerf_sweep_run(dev, BLADERF_CHANNEL_RX(0), &plan, &res, 2000);
    if (status != 0 || res.status_flags != 0) { /* 見第 5 節 */ }
    /* bin k 的中心頻率 = plan.output_start_freq_hz + k * plan.bin_width_hz */
}
bladerf_sweep_stop(dev);
bladerf_close(dev);
```

完整可執行版本：[test_sweep_stream/main.c](../bladeRF/host/libraries/libbladeRF_test/test_sweep_stream/main.c)。

## 3. 設定欄位

| 欄位 | 說明 | 建議值 |
|---|---|---|
| `start_freq_hz` / `stop_freq_hz` | 輸出 bin 0 的中心與含上限的範圍 | 400 MHz – 6 GHz |
| `sample_rate_hz` | ADC/DSP 取樣率，決定 bin 寬 = Fs/1024 | 61.44 MS/s（60 kHz bin） |
| `usable_bandwidth_hz` | 每個 LO 位置保留的數位頻寬；越寬步數越少 | 40 MHz（141 步） |
| `dwell_time_ns` | 每步積分時間，取整為整數個 FFT frame（16.67 µs） | 100 µs（6 frames） |
| `fft_size` | 只支援 1024 | 1024 |
| `power_mask` | AVG（線性平均）、MAX（線性最大），可同時 | AVG \| MAX |
| `rx_both` | 每步連做 RX1、RX2 兩個 dwell（共用 RX LO），結果含兩組平面；plan 通道須為 RX(0) | 需要雙通道時 |
| `spur_filter` | 位元遮罩：`BLADERF_SWEEP_SPUR_LO`（LO/DC bin）、`_CLOCK`（取樣時脈與 38.4 MHz 參考時脈諧波）、`_CAL`（flash 內接負載校正表）；0 = 預設全開，`BLADERF_SWEEP_SPUR_NONE` 全關 | 0（全開） |
| `lo_spur_bins` | LO 取代區半寬（bin），0 = 預設 1。實測 LO bin ±1 為 +4～5 dB 尖峰（最大 +34 dB）；半寬 1 之後仍殘留正頻率側 +2～+7 bin 約 +2.5 dB 的單側肩部，半寬 7 可一併移除但每 tile 有 15 個合成 bin（2.3%） | 1（或 7） |
| `clock_spur_bins` | 時脈諧波取代區半寬（bin），0 = 預設 1；半寬 1 把 67 條降到 3 條殘留，半寬 2 連 491.52 MHz 也消除 | 1（或 2） |
| `keep_tile_shape` | true = 保留原始 tile 形狀。預設 false：每個 tile 邊緣約 3.6 MHz 內底噪抬升 +1.2～+1.7 dB（ADC 雜訊整形），程式庫以該次掃描所有完整 tile 的每-offset 中位數（±8 bin 平滑）估計剖面，對每個 bin 以**線性功率**減去相對 tile 中央的超出量（最多改 10 dB，LO 附近不動），底噪攤平、強訊號不變；Python 參數 `smooth_edges=True` | false |

`ch` 參數可為 `BLADERF_CHANNEL_RX(0)` 或 `BLADERF_CHANNEL_RX(1)`（只掃 RX2）。

增益不在 config 內：請用 `bladerf_set_gain_mode()`/`bladerf_set_gain()` 設定被掃的通道（`rx_both` 時兩個通道都要設）。AGC 在快速跳頻下不會收斂，請用 MGC。

## 4. 結果資料配置

`plan` 回報實際值，應用程式必須使用它們而不是 config：

- `output_bin_count` 個 bin，bin k 中心 = `output_start_freq_hz + k × bin_width_hz`。
- `result_value_count = output_bin_count × planes × channel_count`，`result_buffer_bytes` 是對應的 float 位元組數。
- 平面順序為 **channel-major**：對每個通道（RX1 先）依序放要求的 AVG、MAX 平面。bin k、平面 p（0 = 第一個要求的）、通道 c 的索引是 `(c × planes + p) × output_bin_count + k`。
- 單位 `BLADERF_SWEEP_POWER_DBFS_PER_BIN`：每個 bin 的功率相對於滿刻度，dB。未收到的步其 bin 為 `-INFINITY`，並設 `MISSING_STEPS` 旗標。

## 5. 狀態旗標與錯誤

| 旗標 / 回傳值 | 意義 | 處置 |
|---|---|---|
| `BLADERF_SWEEP_STATUS_MISSING_STEPS` | 至少一步沒收到框架，該步 bin 為 −∞ | 丟棄這輪；連續發生請檢查 USB / 主機負載 |
| `…_LATE`, `…_UNLOCKED`, `…_DWELL_RESTARTED` | Nios 啟用 LO 遲到 / PLL 未鎖 / 偵測器重啟 dwell | 資料仍完整但該步時序異常；偶發可忽略 |
| `…_FFT_OVERFLOW` | FFT 飽和（輸入太強） | 降低增益 |
| `…_CORRUPT` | 框架校驗失敗 | 應為 0；非 0 表示傳輸異常 |
| `BLADERF_ERR_TIMEOUT` | 本輪未在 `timeout_ms` 內完成，已停止 | 下一次 `run` 會自動重啟串流 |
| `BLADERF_ERR_UNSUPPORTED`（plan） | 載入的 FPGA 沒有掃頻偵測器（例如 hosted） | 載入 `sweep` revision |
| `BLADERF_ERR_INVAL`（run） | plan 過期（取樣率、頻寬、tuning mode 被改過）或緩衝不足 | 重新 `plan` |

`bladerf_sweep_get_stream_stats()` 提供累積計數（框架數、損毀、重同步、缺步、USB 位元組）。

## 6. dBFS 換算成功率

輸出為 **dBFS/bin**。定義：0 dBFS/bin 是把 12 位元 ADC 推到滿刻度（SC16 Q11 振幅 2047）的 bin 中心 CW 在單一 bin 的功率。內部正規化常數 K = (N·2047/2ⁿ·CG)²，N = 1024，CG = 0.5（Hann 視窗相干增益），FPGA FFT 輸出為 FFT/2ⁿ；n 由 FPGA 影像經能力暫存器回報（v2d 影像 n = 8，v2e 起 n = 6），程式庫自動套用，應用程式不需知道。

- 線性滿刻度比：`p_lin = 10^(dBFS/10)`。
- 絕對功率（dBm）：`P_in[dBm] = dBFS + P_fs(G)`，其中 `P_fs(G)` 是在 RX 增益 G 下恰好把 ADC 推到滿刻度的輸入功率。它與頻率和增益有關，需量測一次：在已知功率 `P_cal` 的 CW 下讀取 sweep 的 `dBFS_cal`，則 `P_fs(G) = P_cal − dBFS_cal`。在同一增益下其他頻率的誤差來自 RF 前端增益平坦度（AD9361 典型 ±1–2 dB）。
- 寬頻訊號：每 bin 功率加總（線性）後再取 dB；雜訊底的 dBFS/bin 換算到 dBFS/Hz 要減 `10·log10(bin_width_hz × ENBW)`，Hann 的 ENBW = 1.5 bin。
- web 範例的「dBm 位移」欄位就是 `P_fs(G)`：填入後縱軸直接顯示 dBm/bin。

本專案以第二片 bladeRF 的 TX 經 6 dB 衰減器做了端對端驗證（見第 9 節），但沒有功率計，因此 `P_fs(G)` 的絕對值未校正；相對量（bin 位置、平坦度、線性度）已驗證。

## 7. 數值範圍與偵測器位移

AVG 平面在裝置端是 41 位元總和，再以 `2^-shift` 縮放成 32 位元（飽和）。程式庫自動選最負的（左移）且對 12 位元 ADC 資料不可能飽和的 shift。實測顯示幅度下限其實由 FFT 輸出量化決定（MAX 平面存的是整數 |X|²）：FFT/256 影像在 gain 30 dB 時 AVG 中位值卡在 −72 dBFS/bin（1 LSB）、MAX 平面在底噪附近只有 3 dB 階；因此 v2e 影像把 FFT 縮放改為 FFT/64（12 位元 ADC 資料四級不縮放仍在 18 位元資料路徑與 16 位元輸出範圍內），兩個平面的底限各降 12 dB。RFIC BIST 數位測試音的幅度等同 12 位元 ADC 滿刻度，實測 140/140 tile 讀值 0.00 / −18.06 dBFS（程式設定 0 / −18）。`bladerf_sweep_set_acc_shift()` 可強制 shift（診斷用），`BLADERF_SWEEP_ACC_SHIFT_AUTO` 恢復自動。

## 8. 時序政策

預設每步 settle 400 µs、步週期下限 350 µs，141 步約 87 ms（11.4 sweeps/s）；`rx_both` 每步多一個 dwell 與一次框架送出（約 +150 µs）。`bladerf_sweep_set_timing_policy(dev, settle_us, min_step_us)` 可調整（診斷用）：settle 200 µs 約 16–17 sweeps/s，但 LO bin 殘留變大（`lo_spur = REMOVE` 時不可見）。

## 9. 驗證結果（v2，2026-10-06）

見 [results/sweep_v2_report.md](../results/sweep_v2_report.md)：CW 頻率誤差、拼接平坦度、雙通道、LO bin 移除前後、位移後的底噪、FPGA timing。

## 10. Python 綁定與 web 範例

`host/libraries/libbladeRF_bindings/python` 的 cffi 綁定新增 `BladeRF.sweep_plan()`、`sweep_alloc_result()`、`sweep_run()`、`sweep_stop()`、`sweep_get_stream_stats()`、`sweep_set_timing_policy()`、`sweep_set_acc_shift()`、`set_tuning_mode()`。

```python
from bladerf import _bladerf
import numpy as np

dev = _bladerf.BladeRF("*:serial=d8a5")
dev.set_tuning_mode(_bladerf.TuningMode.Host)
ch = _bladerf.CHANNEL_RX(0)
dev.set_gain_mode(ch, _bladerf.GainMode.Manual)
dev.set_gain(ch, 50)
plan = dev.sweep_plan(ch, 400e6, 6e9)                 # 其餘參數為預設
res, buf = dev.sweep_alloc_result(plan)
dev.sweep_run(ch, plan, res, 2000)
power = np.frombuffer(buf, dtype=np.float32)[:res.power_count_values]
avg = power[:plan.output_bin_count]                   # dBFS/bin
freqs = plan.output_start_freq_hz + np.arange(plan.output_bin_count) * plan.bin_width_hz
dev.sweep_stop()
```

即時 web 介面：[examples/python/sweep_web](../bladeRF/host/examples/python/sweep_web/README.md)。

```
RUN_PORTS=8080:8080 ./run.sh "cd /workspace/bladeRF/host/libraries/libbladeRF_bindings/python && \
  PYTHONPATH=. python3 ../../../examples/python/sweep_web/sweep_web.py --serial d8a5 --gain 50"
```

瀏覽器開 `http://localhost:8080/`：可改範圍、可用頻寬、dwell、settle、增益、通道（RX1/RX2/RX1+2）、LO bin 處理；顯示 AVG/MAX/max-hold、游標讀值、sweeps/s 與旗標。

## 11. 注意事項

- 兩片 bladeRF 同時連接時，所有工具都要指定裝置（`--device "*:serial=…"`、`-d`、環境變數 `SWEEP_DEVICE`）。
- `sweep` FPGA revision 沒有 TX 樣本路徑：TX API 可呼叫但不會送出樣本（USB TX 逾時），數位 loopback 亦不可用。要回原廠功能請燒回 `hosted`。
- plan 期間會改變取樣率、RF 頻寬，並把通道留在最後一個 LO；`bladerf_get_quick_tune()` 或改取樣率/頻寬/tuning mode 會讓 plan 過期。
- `lo_spur = REMOVE` 每個 tile 有 2·`lo_spur_bins`+1 個合成 bin（預設 3 個，約 0.45%），需要原始值時用 `KEEP`。
- `clock_spur = REMOVE` 每 30.72 MHz 有 2·`clock_spur_bins`+1 個合成 bin（預設 3 個，約 0.6%）。真正落在 k×30.72 MHz ±60 kHz 的訊號會被內插掉；需要看那些頻率時用 `KEEP`，或改用其他取樣率讓諧波移位（例如 40 MS/s 時線在 k×20 MHz）。
- ADC 滿刻度以上的訊號（I、Q 同時到軌）會讓 FFT 飽和並設 `FFT_OVERFLOW`；請把增益設到峰值低於滿刻度約 3 dB 以上。
- AD9361 的 Fastlock RFFE 槽位只有 8 個；plan 超過 8 步時 Nios 會在 dwell 期間重載 profile，已以 CW 逐步平移掃描驗證每一步的 LO 正確（v2f 修正前最後 8 步會用到舊 LO）。
- 掃描率隨步數與 dwell 線性變化；USB 流量約 13 MB/s，主機 CPU 2–5%。

## 11a. 接負載校正（CAL 濾波器）

`bladerf_sweep_spur_cal_run()` 在 RX 輸入接 50 Ω 負載時，對指定的取樣率與增益清單各掃 N 次（預設 12）取平均，記錄高出局部底噪 6 dB 以上且穩定（N 次標準差 ≤ 3 dB）的線（頻率、通道、取樣率、增益、位準、寬度），LO bin 不收錄。`bladerf_sweep_spur_cal_store()` 寫入 SPI flash 最後一個 64 KiB 區塊（xA4：0x3F0000，不受 FPGA 重燒影響），`bladerf_sweep_spur_cal_info()` 讀回摘要（日期、通道、取樣率、增益、條數），`bladerf_sweep_spur_cal_erase()` 清除。bladeRF-cli：`spurcal`、`spurcal estimate [同 run 的選項]`（只印預估）、`spurcal run [ch=1|2|both] [rates=…] [gains=…] [reps=N] [confirm=no]`、`spurcal erase`，`info` 會顯示校正狀態；Python：`tools/spur_calibrate.py`。

套用時（`spur_filter` 含 `CAL`，預設）：對校正表中符合目前取樣率與最接近增益的每條線，量到的值 ≤ 校正值 + 閘門（3 dB + 增益差）→ 視為純雜訊、依記錄寬度內插；否則視為有真訊號、保留並相減校正功率。CAL 處理過的 bin，CLOCK 模型不再重複處理。結果旗標 `BLADERF_SWEEP_STATUS_SPUR_CAL_APPLIED` 表示本次有套用。

實測（RX1 接 6 dB 衰減 + 50 Ω）：全關 230 條；LO+CLOCK 模型 6 條；加上校正表後 gain 50 剩 1 條外部 LTE 洩漏 + 2 條位準漂移超過閘門的諧波殘留，gain 40（已校正）與 gain 45（未校正，取最近的 40/50）各剩 1 條外部線。校正約 8 秒（1 個取樣率 × 4 個增益 × 12 次），紀錄 5 KB。

## 12. 內部雜訊線清單與消除（2026-10-06 實測，RX1 接 6 dB 衰減 + 50 Ω 負載，61.44 MS/s，gain 50，12 次掃描平均）

| 類別 | 間隔 / 位置 | 條數（>+6 dB） | 強度 | 來源 | 消除方式 |
|---|---|---|---|---|---|
| LO / DC bin | 每個 tile 中心，每 39.9 MHz（看起來約 40 MHz） | 110（含 ±1 bin 鄰居） | 中位 +5～+9 dB，最大 +38 dB；正頻側 +2～+7 bin 另有 +2.5 dB 肩部 | RX LO 洩漏 + 跳頻後 RFIC DC 偏移校正暫態 | `lo_spur = REMOVE`（預設，半寬 1）；要連肩部一起去掉用 `lo_spur_bins = 7` |
| 取樣時脈諧波 | k × 30.72 MHz（61.44 MHz 與其一半） | 61 | 中位 +2，p90 +13，最大 +28 dB（491.52 MHz）；2949.12 MHz 為 48 × 61.44 | ADC 取樣時脈漏進 RF 前端，傳統 IQ 擷取同樣有、改取樣率就移位 | `clock_spur = REMOVE`（預設，半寬 1）；最強幾條裙邊需半寬 2 |
| 參考時脈諧波 | k × 38.4 MHz；3 GHz 附近偶數倍較強，看起來「每 77 MHz」 | 78 | 400–950 MHz 區段 +18～+25 dB，1–1.5 GHz +12～+18，3 GHz 附近 +12～+14 | 38.4 MHz VCTCXO 參考時脈諧波 | 同上，`clock_spur = REMOVE` 一併處理 38.4 MHz 倍頻 |
| 其他內部 | 744.64 MHz | 1 | +6 dB | 未辨識（非上述任何時脈整數倍） | 無；低於一般訊號門檻 |

預設（LO 半寬 1、時脈半寬 1）：226 → 4 條殘留（491.52 / 499.2 / 576.0 的裙邊各 +6～+9 dB，以及 777.34 MHz 的外部 LTE 洩漏）。
`lo_spur_bins = 7`、`clock_spur_bins = 2`：殘留 2 條，其中 777.34 MHz 為外部訊號；合成 bin 比例約 2.8%。

RX2（全頻段 horn 天線）在相同設定下另有 26 條**外部**訊號：777 / 944 MHz 行動通訊、422–730 MHz 多條，以及一組 148.5 MHz 整數倍的梳狀線（1039.5 / 1336.5 / 1483.5 / 1782 / 2079 / 2227.5 / 2376 / 2524.5 MHz = 7～17 × 148.5 MHz，是附近 HDMI 1080p 像素時脈的輻射）。這些不是接收機內部雜訊，移走或關閉來源才會消失。


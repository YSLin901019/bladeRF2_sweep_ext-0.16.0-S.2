# bladeRF2_sweep_ext 0.16.0-S.2

修正版：quick tune（`bladerf_schedule_retune`）與 `bladerf_enable_module()` 的互動，以及相關的增益換算。FPGA 影像只改 Nios 版本字（0.16.102），timing 與 S.1 相同。

## 下載

| 檔案 | 用途 |
|---|---|
| `bladeRF2_sweep_ext-0.16.0-S.2.tar.gz` | 使用者發行包 |
| `sweepxA4-0.16.0-S.2.rbf` | 掃頻 FPGA 影像（無 TX 樣本路徑） |
| `hostedxA4-0.16.0-S.2.rbf` | 原廠功能 FPGA 影像（含 TX） |
| `SHA256SUMS` | 校驗碼 |

```bash
sha256sum -c SHA256SUMS
tar -xzf bladeRF2_sweep_ext-0.16.0-S.2.tar.gz && cd bladeRF2_sweep_ext-0.16.0-S.2
docker build -t bladerf2_sweep_ext:dev -f docker/Dockerfile docker/
./setup_tool.sh
```

## 修正

- `bladerf_enable_module()` 不再在 quick tune 召回後把 LO 拉回上一次正常調頻的頻率：S.1 下「schedule_retune → enable → sync_rx → disable」每個頻段都收到同一頻率；原廠程式則是 LO 正確但 SPDT / RFIC port 依錯誤頻段選擇。現在 `schedule_retune` 記錄召回頻率，`bladerf_get_frequency()` 回傳該頻率，enable 時 SPDT / port 依它選擇且不重新調頻；`set_frequency()` 清除狀態。每 slot 前置時間（sync_config + 2 × retune + arm + 2 × enable）原廠 8.7 ms → 4.7 ms。
- `bladerf_set_gain()` / `get_gain()` 的 dB↔增益索引換算固定使用驅動內部（最後一次正常調頻）的頻率，quick tune 前後索引一致（50 dB → 66，與原廠相同）。
- `tools/stage9_stability.py` 改為時戳讀取（每筆 IQ 保證在換頻之後），新增 `tools/band_switch_check.py` 換頻流程診斷工具。

## 已知限制

- `sync_rx` 的 `RX_NOW` 只會回傳環形緩衝中最舊的資料，串流不停的換頻必須用時戳讀取（見 README §8）。
- quick tune 不會重載 AD9361 的頻段增益表，跨 <1.3 / 1.3–4 / >4 GHz 的 quick tune 有固定的位準偏移（原廠相同）。
- FPGA tuning mode（`BLADERF_DEFAULT_TUNING_MODE=fpga`）下「oversample 雙 RX + quick tune + 每 slot enable/disable」流程會讓 FX3 掛住，原廠程式庫 + 原廠影像亦同（第一個 slot 即逾時），請使用預設的 host tuning mode。
- `tools/stage9_stability.py` 的削波門檻（< 1 %）假設 RX 接 50 Ω；接天線時 2.4 GHz WiFi 突發在 gain 50 會削波，請加 `--gain 40`。
- 其餘同 S.1。

# bladeRF2_sweep_ext 0.16.0-S.1

bladeRF 2.0 micro xA4 寬頻掃頻擴充（基於 Nuand bladeRF commit 41b7fc70 / FPGA 0.16.0）第一個正式版本。

## 下載

| 檔案 | 用途 |
|---|---|
| `bladeRF2_sweep_ext-0.16.0-S.1.tar.gz` | 使用者發行包：README、`setup_tool.sh`、`run.sh`、Docker 設定、FPGA 影像、API 教學、校正與驗收工具、可建置的原始碼 |
| `sweepxA4-0.16.0-S.1.rbf` | 掃頻 FPGA 影像（無 TX 樣本路徑） |
| `hostedxA4-0.16.0-S.1.rbf` | 原廠功能 FPGA 影像（含 TX） |
| `SHA256SUMS` | 校驗碼 |

```bash
sha256sum -c SHA256SUMS
tar -xzf bladeRF2_sweep_ext-0.16.0-S.1.tar.gz && cd bladeRF2_sweep_ext-0.16.0-S.1
docker build -t bladerf2_sweep_ext:dev -f docker/Dockerfile docker/
./setup_tool.sh
```

## 功能

- 裝置端 400 MHz–6 GHz 掃頻：AD9361 Fastlock 自主跳 141 個 LO，FPGA 1024 點 FFT + AVG/MAX 偵測器，11.4 sweeps/s（RX1+RX2 7.5 sweeps/s），USB 13 MB/s。
- RX1 / RX2 / RX1+RX2；LO bin、取樣時脈與 38.4 MHz 參考諧波模型濾除、接負載校正表（存 flash，`spurcal`）、tile 邊界平滑，皆可在 `sweep_plan` 關閉。
- libbladeRF `bladerf_sweep_*` API、bladeRF-cli `spurcal`、Python 綁定、即時 Web UI（雙通道、瀑布圖）。
- `setup_tool.sh`：主機軟體安裝 / 移除、列出板子與 FPGA 版本、燒錄、校正、Web UI、自動測試、回復原版。

## 版本

- FPGA 暫存器 0.16.101，本專案工具顯示 `0.16.0-S.1`；libbladeRF 2.6.1-S.1、bladeRF-cli 1.10.0-S.1；FX3 韌體需 ≥ 2.6.0。
- `sweep` 影像沒有 TX 樣本路徑；需要 TX 請燒回 `hostedxA4-0.16.0-S.1.rbf`。

## 驗證

- Stage 0–9 全部通過；Stage 9 驗收：50 輪 ×（雙 RX 76.8 MS/s SC8_Q7 quick-tune 五頻段 IQ 30 s + 雙 RX 掃頻 30 s）50/50，97 700 筆 IQ 0 overrun、11 250 筆 sweep 全部 clean。
- timing：sweep 影像 setup +0.570/+0.492 ns、hosted +0.275/+0.534 ns，hold 四角全正。

## 已知限制

- 絕對功率（dBm）需使用者以已知訊號做一次校正。
- 校正表中位準漂移超過 3 dB 閘門的線會以功率相減而非內插處理，可能殘留裙邊。
- hosted 影像 hold 餘裕僅 +0.006 ns；改 HDL 需重新多 seed 篩選。
- 上游 Python 綁定的 `bladerf_format` enum 漏列 `SC16_Q11_PACKED`（本版已修正）；quick tune 只在串流進行中有效。

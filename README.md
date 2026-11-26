# BladeRF2_sweep_FPGA — bladeRF 2.0 micro xA4 寬頻掃頻擴充（0.16.0-S.2）

讓 bladeRF 2.0 micro xA4 自己完成 400 MHz–6 GHz 的頻譜掃描：裝置端用 AD9361 Fastlock 自主跳 141 個 LO，FPGA 做 1024 點 FFT 與 AVG/MAX 累積，以精簡框架經 RX 樣本路徑回傳完整拼接頻譜。一次完整掃描約 87 ms（11.4 sweeps/s），USB 流量 13 MB/s（原始 IQ 需 246 MB/s），主機 CPU 約 3%。

**版本命名**：本專案所有發行版本命名為 **`0.16.0-S.n`**（由 Nuand FPGA 0.16.0 衍生的第 n 版，見 [VERSION](VERSION)）。FPGA 版本暫存器只能放三個數字，因此影像內以 patch = 100 + n 編碼（0.16.0-S.2 → 0.16.102）；本專案的 libbladeRF / bladeRF-cli 會顯示 `0.16.0-S.2`，原廠工具會顯示 `0.16.102`。主機程式版本沿用 Nuand 號碼並加同一後綴：libbladeRF `2.6.1-S.2`、bladeRF-cli `1.10.0-S.2`。

- 本文件：使用者上手（環境、載入/燒錄 FPGA、web UI、命令列、API、校正、常見問題、版本紀錄）。
- [bladeRF2_sweep_ext.md](bladeRF2_sweep_ext.md)：規格、實作現況、量測、決策、發布流程（開發者）。
- [docs/sweep_api_guide.md](docs/sweep_api_guide.md)：API 教學與 dBFS → 功率換算。
- 量測報告：[results/sweep_v2_report.md](results/sweep_v2_report.md)、`results/stage*_report.md`。

---

## 1. 與原廠 bladeRF（commit `41b7fc70`）的差異

### 新增

| 層級 | 內容 |
|---|---|
| FPGA | 新 revision **`sweep`**：1024 點串流 FFT、AVG/MAX 偵測器、步進觸發 dwell、框架送出、RX1/RX2 分時、能力暫存器（CAPS）。`hosted` revision 維持原廠功能（已加 `SWEEP_ENABLE` generic，預設關）。 |
| Nios | Fastlock 掃頻引擎（自主排程、profile 預載、步進觸發、流量 flush、時序計數）、SPI 快速路徑、CAPS 暫存器；修正 Fastlock 槽位擁有者追蹤 |
| libbladeRF | `bladerf_sweep_plan/run/stop`、串流統計、時序政策、步進記錄、偵測器設定、位移覆寫、**spur 校正 API**（`bladerf_sweep_spur_cal_*`）；plan 選項：RX1 / RX2 / RX1+RX2、`spur_filter`（LO / CLOCK / CAL，預設全開）、取代半寬 |
| bladeRF-cli | `spurcal` 指令；`info` 顯示校正狀態與日期 |
| Python | cffi 綁定新增 sweep 與校正 API、`TuningMode`；`host/examples/python/sweep_web/` 即時 web UI；`tools/spur_calibrate.py`、`tools/cw_tx.py` |
| 測試 | `libbladeRF_test_sweep_{plan,frame,stream,hop,fft,retune}`、GHDL 模擬、硬體回歸腳本、CW 自動測試 |

### 刪減 / 行為改變（僅 `sweep` 影像）

| 項目 | 說明 |
|---|---|
| **TX 樣本路徑移除** | TX FIFO 與讀取器不存在，TX API 可呼叫但不會送出樣本（USB TX 逾時）；數位 loopback 不可用。目的：釋放 M10K 讓 timing 收斂。要用 TX 請載入/燒回 `hosted`。 |
| RX FFT mux 模式 | `bladerf_set_rx_mux()` 多了 FFT / FFT_COUNTER 兩個值（掃頻程式庫內部使用）；掃描結束自動切回 BASEBAND |
| RX 取樣與頻寬 | `bladerf_sweep_plan()` 會改取樣率與 RF 頻寬，並把通道留在最後一個 LO |
| FPGA FFT 縮放 | FFT/64（12 位元 ADC 前四級不縮放），由 CAPS 回報給主機 |

原廠 `hosted` 影像、韌體、RX IQ 串流、其他 libbladeRF API 不變。

---

## 2. 環境與前置

### 2.-1 取得發行版（一般使用者）

到 GitHub Releases 下載 `bladeRF2_sweep_ext-<版本>.tar.gz`（只含使用者需要的檔案：本說明、`setup_tool.sh`、`run.sh`、`docker/`、`VERSION`、兩個 FPGA 影像、API 教學、校正與驗收工具、可建置的 bladeRF 原始碼樹），另外附 `sweepxA4-<版本>.rbf`、`hostedxA4-<版本>.rbf`（單獨燒錄用）與 `SHA256SUMS`。

```bash
sha256sum -c SHA256SUMS                      # 驗證下載
tar -xzf bladeRF2_sweep_ext-0.16.0-S.2.tar.gz && cd bladeRF2_sweep_ext-0.16.0-S.2
docker build -t bladerf2_sweep_ext:dev -f docker/Dockerfile docker/   # 只用公開的 Ubuntu 22.04 套件，約 5 分鐘
./setup_tool.sh                              # 之後都從這個選單操作
```

開發用的完整內容（分析腳本、模擬、各階段報告、建置紀錄）只在 git 倉庫的 `develop` 分支，不在發行包內。

### 2.0 一鍵引導工具 `setup_tool.sh`（建議從這裡開始）

```bash
./setup_tool.sh
```

在 Ubuntu 主機上直接執行，主選單分兩部分：

**1) 系統韌體 / 軟體設定（主機端，需要 sudo）** — 先顯示目前主機上所有 bladeRF 軟體的版本與位置：PATH 中每個 `bladeRF-cli` 與其版本、`libbladeRF` 共享函式庫（ldconfig 順序）、Ubuntu apt 套件、`/usr/local` 原生安裝、udev 規則與來源、plugdev 群組、`/usr/share/Nuand/bladeRF` 內的 FPGA/韌體檔、Python 綁定。接著：

| 選項 | 內容 |
|---|---|
| 1 安裝原廠版本 | Ubuntu apt 套件 0.2024.05 系列：bladeRF-cli 1.9.0、libbladeRF 2.5、`bladerf-fpga-hostedxa4`（自 nuand.com 下載 FPGA v0.14.0）、`bladerf-firmware-fx3`（韌體 v2.4.0）、python3-bladerf、udev 規則。若 `/usr/local` 有原生安裝會先詢問是否移除（否則會蓋過 apt 版本） |
| 2 安裝此專案版本 | 在主機原生建置 `bladeRF/host`（缺少的建置套件以 apt 補齊）→ `sudo make install` 到 `/usr/local`（libbladeRF 2.6.1-S.n、bladeRF-cli 含 `spurcal`、測試工具、udev 規則）→ pip 安裝 Python 綁定 → 影像複製到 `/usr/local/share/bladeRF2_sweep/`。apt 套件保留，但 `/usr/local` 在 PATH 與 ld.so 中優先 |
| 3 完全移除 | `apt purge` 所有 bladerf 套件、依安裝清單與已知路徑移除 `/usr/local` 與 udev 檔案、`pip uninstall bladerf`。不影響本專案目錄與 Docker 容器 |

**2) bladeRF 裝置設定（透過 Docker 容器，不依賴主機上的安裝）** — 前置檢查（docker、映像、容器內主機程式、影像檔，缺少時詢問是否建置）→ 列出所有 bladeRF（排序、序號、USB 埠、Bus/Dev、速度、**目前 FPGA 版本與載入來源 flash/RAM**）→ 輸入排序選板子 → 選單：

| 選項 | 內容 | 寫 flash |
|---|---|---|
| 1 | bladeRF 資訊：原版 `version`/`info`、FPGA 版本（原廠 / 本專案 0.16.0-S.n）與載入來源、是否為掃頻影像（CAPS 檢查）、隨附影像日期與 sha256、spurcal 校正日期與內容 | 否 |
| 2 | 燒錄掃頻 FPGA 到 flash（`bladeRF-cli -L`），自動軟體重置重新列舉並驗證版本與掃頻能力 | 是 |
| 3 | 校正 Sweep：輸入取樣率 / gain 清單、每點次數與通道，先顯示時間與容量預估（`spurcal estimate`），逐通道提示接 50 Ω 負載後量測並寫入 flash | 是 |
| 4 | 2 + 3 | 是 |
| 5 | 開啟 Web UI（選埠、gain、通道，列出可用網址，Ctrl-C 回選單） | 否 |
| 6 | 自動測試：`tools/v2_hw_tests.sh`，偵測到第二片 bladeRF 時可選擇加入 CW 驗證；紀錄存 `logs/setup_tests_*.log` | 否 |
| 7 | 回復原版 FPGA：本專案 hosted 影像 / 下載 Nuand 官方 hostedxA4 / 自訂 rbf | 是 |
| 8 | RAM 載入掃頻影像（不燒錄，重新上電即消失） | 否 |
| 9 / b / 0 | 重新選板子 / 回上層 / 離開 | |

以下各節是工具背後對應的手動指令，供需要客製時參考。

| 項目 | 內容 |
|---|---|
| 待測板（DUT） | bladeRF 2.0 micro xA4，序號 `d8a5ae0e…` |
| 訊號源板（選用） | 第二片 bladeRF 2.0 micro `0cdd2595…`，TX1 → 纜線 → 6 dB 衰減器 → DUT RX1，供 CW 驗證；只有這片會發射 |
| Docker 映像 | `bladerf2_sweep_ext:dev`（主機程式、Python、GHDL）、`raetro/quartus:20.1`（FPGA 建置，約 6 GB） |
| 啟動腳本 | [run.sh](run.sh)：掛載本目錄到 `/workspace`、帶入 USB、設定 `PATH` / `LD_LIBRARY_PATH` 指向 `bladeRF/host/build/output`；`RUN_PORTS=8080:8080` 開埠 |

取得原始碼（`bladeRF/` 內的 no-OS 與 bladeRF-fsk 為 submodule，需一併抓取）：

```bash
git clone --recurse-submodules git@github.com:iwavenology/BladeRF2_sweep_FPGA.git
cd BladeRF2_sweep_FPGA        # 已 clone 過：git submodule update --init --recursive
```

所有建置、測試、硬體操作都在容器內執行。兩片板同時接著時，**每個工具都要指定裝置**：`-d '*:serial=d8a5'`、`--device '*:serial=d8a5'`、`--serial d8a5`，或環境變數 `SWEEP_DEVICE='*:serial=d8a5'`。

```bash
docker build -t bladerf2_sweep_ext:dev -f docker/Dockerfile docker/
docker pull raetro/quartus:20.1
./run.sh "bladeRF-cli -p"                          # 列出裝置
```

`run.sh` 不轉送 stdin；互動式程式請改用 `-e '指令; 指令'` 或腳本檔。

---

## 3. 建置主機程式

```bash
./run.sh "cd /workspace/bladeRF/host/build && cmake -DCMAKE_BUILD_TYPE=Release -DENABLE_BACKEND_LIBUSB=ON -DVERSION_INFO_OVERRIDE=S.2 .. && make -j16"
```

產物在 `bladeRF/host/build/output/`（`libbladeRF.so`、`bladeRF-cli`、`libbladeRF_test_*`）。單元測試：

```bash
./run.sh "libbladeRF_test_sweep_frame; libbladeRF_test_sweep_plan"
```

---

## 4. FPGA 影像：RAM 載入測試與燒錄到 flash

隨附影像（已驗證，timing 收斂）：

| 檔案 | 用途 | Quartus 結果 |
|---|---|---|
| `results/sweepxA4-0.16.0-S.2.rbf` | **掃頻影像**（sweep revision，無 TX） | setup +0.570 / +0.492 ns，hold 全正；M10K 85%，ALM 47%，DSP 48% |
| `results/hostedxA4-0.16.0-S.2.rbf` | 原廠功能影像（hosted revision，含 TX） | setup +0.275 / +0.534 ns，hold +0.190 / +0.096 / +0.021 / +0.006（四角全正）；M10K 70% |

### 4.1 RAM 載入（開發測試用，掉電即消失）

```bash
./run.sh "bladeRF-cli -d '*:serial=d8a5' -l results/sweepxA4-0.16.0-S.2.rbf"
./run.sh "bladeRF-cli -d '*:serial=d8a5' -e version"      # FPGA version 0.16.1 (configured by USB host)
```

每次板子重新上電或 USB 重插後都要重新載入，否則會回到 flash 內的影像。

### 4.2 燒錄到 flash（應用階段）

```bash
./run.sh "bladeRF-cli -d '*:serial=d8a5' -L results/sweepxA4-0.16.0-S.2.rbf"   # 燒錄掃頻影像
./run.sh "bladeRF-cli -d '*:serial=d8a5' -L results/hostedxA4-0.16.0-S.2.rbf"   # 燒回原廠功能
```

- 燒錄只擦寫 FPGA 影像區（0x040000 起約 2.6 MB），不影響韌體、序號/VCTCXO 校正頁，也不影響第 7 節的 spur 校正表（位於 flash 最後一個 64 KiB 區塊 0x3F0000）。
- 燒錄後重新上電即自動載入。`sweep` 影像沒有 TX；需要 TX 時燒回 `hosted`。
- 恢復 Nuand 原廠影像：`bladeRF-cli -L <nuand hostedxA4.rbf>`。

### 4.3 載入後快速自檢

```bash
./run.sh "libbladeRF_test_sweep_plan -H -d '*:serial=d8a5' | tail -1"      # 規劃 + 硬體檢查
./run.sh "libbladeRF_test_sweep_stream --device '*:serial=d8a5' --gain 50 --sweeps 10"
```

`summary:` 行應為 `10/10 sweeps clean`，約 11 sweeps/s。若 `bladerf_sweep_plan` 回 `Operation not supported`，表示載入的不是 sweep 影像。

---

## 5. web UI 測試（最快上手）

```bash
RUN_PORTS=8080:8080 ./run.sh "cd /workspace/bladeRF/host/libraries/libbladeRF_bindings/python && \
  PYTHONPATH=. python3 ../../../examples/python/sweep_web/sweep_web.py --serial d8a5 --gain 50 --channel both"
```

瀏覽器開 **http://localhost:8080/**（其他機器用本機 IP）。

- 掃描範圍：起止頻率、每步可用頻寬、dwell、settle。接收：RX gain、掃描通道（RX1 / RX2 / RX1+RX2）、保留 LO bin、LO 移除半寬、保留時脈諧波 bin、時脈諧波半寬、停用 flash 校正表、保留 tile 邊界形狀（預設關 = 平滑邊界）；按「套用」重新規劃（141 步約 2.7 s）。校正表狀態（日期、通道、gain、條數、本次是否套用）顯示在面板。
- 顯示：勾選同時顯示 RX1（藍/橘/綠）與 RX2（粉/黃/紫）的 AVG / MAX / max hold；縱軸範圍；游標同時讀兩通道。
- 瀑布圖：每通道一張，每次掃描一列、最多 400 列，藍底、越強越紅，可選 AVG/MAX 來源，「清除瀑布圖」重置。
- 「dBm 位移」填入 P_fs(gain) 後縱軸顯示 dBm/bin（教學第 6 節）。
- 終端 Ctrl-C 結束，RX 自動切回一般模式。

啟動參數：`--start 400e6 --stop 6e9 --rate 61.44e6 --bw 40e6 --dwell-ns 100000 --gain 50 --channel rx1|rx2|both --keep-lo --lo-bins N --keep-clock --clock-bins N --no-cal --keep-edges --settle-us 0 --port 8080`。HTTP API：`GET /api/status`、`GET /api/spectrum?points=N`、`POST /api/config`、`/api/pause`、`/api/reset_hold`。

---

## 6. 命令列掃描工具

```bash
./run.sh "libbladeRF_test_sweep_stream --device '*:serial=d8a5' --gain 50 --sweeps 10 --csv results/my_sweep.csv"
```

CSV 欄位 `freq_hz,avg_dbfs,max_dbfs`（`--both` 多 `_rx1/_rx2` 後綴）。

| 參數 | 說明 |
|---|---|
| `--start/--stop Hz`、`--rate Hz`、`--bw Hz`、`--dwell-ns` | 範圍、取樣率、每步可用頻寬、積分時間（預設 400 MHz–6 GHz、61.44 MS/s、40 MHz、100 µs） |
| `--mask 1/2/3` | AVG / MAX / 兩者 |
| `--rx2`、`--both` | 只掃 RX2 / RX1+RX2 |
| `--keep-lo`、`--lo-bins N` | 不處理 LO bin / LO 取代半寬 |
| `--keep-clock`、`--clock-bins N` | 不處理時脈諧波 / 取代半寬 |
| `--no-cal`、`--no-filter` | 不用 flash 校正表 / 關閉所有濾除 |
| `--keep-edges` | 保留原始 tile 形狀（預設會把每個 tile 邊緣約 +1.5 dB 的底噪抬升攤平，消除每步 40 MHz 的接縫） |
| `--settle-us`、`--min-step-us`、`--shift N` | 時序政策、強制 AVG 讀出位移（診斷） |
| `--sweeps N`、`--timeout ms`、`--abort`、`--all-csv file`、`--verbose`、`--bist L` | 次數、逾時、中止測試、全部掃描存檔、除錯、RFIC 數位測試音 |

其他：`libbladeRF_test_sweep_plan`（`-H -d` 加硬體）、`libbladeRF_test_sweep_hop --sweeps N`、`libbladeRF_test_sweep_fft`、`libbladeRF_test_sweep_frame`。

---

## 7. 雜訊濾除與接負載校正

掃描結果預設套用三種濾除（`spur_filter`，可個別關閉）：

| 雜訊 | 位置 | 來源 | 不接負載即可？ | 接負載校正的額外價值 |
|---|---|---|---|---|
| LO / DC bin | 每個 tile 中心（每 39.9 MHz） | LO 洩漏 + 跳頻後 DC 校正暫態 | **是**（LO 濾波器，半寬 1；肩部用 7） | 無必要 |
| 取樣時脈諧波 | k × fs/2（61.44 MS/s 時每 30.72 MHz；隨取樣率移動） | ADC 時脈漏進 RF 前端 | **是**（CLOCK 濾波器，依實際取樣率） | 位準已知 → 有閘門相減，真訊號可保留 |
| 38.4 MHz 參考諧波 | k × 38.4 MHz（固定） | VCTCXO 參考時脈 | **是**（CLOCK 濾波器） | 同上 |
| 未辨識固定線、最強諧波裙邊 | 個別頻率 | 未知 / 線寬 | 否 | **必須**：校正表記錄頻率、位準、寬度 |
| 外部訊號（LTE、WiFi、HDMI 148.5 MHz 梳狀線…） | 環境 | 真訊號 | 不適用 | 不適用（校正時自動排除不穩定線） |
| tile 邊界接縫 | 每步（40 MHz）邊緣約 3.6 MHz 內底噪抬升 +1.2～+1.7 dB | ADC 雜訊整形 / 濾波器通帶邊緣 | **是**（平滑邊界，預設開；由該次掃描所有 tile 的中位數剖面估計並以功率相減，強訊號不受影響） | 無必要 |

實測（RX1 接負載）：全關 230 條 → LO+CLOCK 6 條 → 加校正表 1～3 條（外部洩漏與位準漂移）。

### 7.1 校正（兩個 RX 都接 50 Ω；只有一個負載就依提示輪流接）

bladeRF-cli：

```bash
./run.sh "bladeRF-cli -d '*:serial=d8a5' -e 'spurcal'"                                  # 顯示目前校正
./run.sh "bladeRF-cli -d '*:serial=d8a5' -e 'spurcal estimate rates=61.44M gains=30,40,50,60 reps=12'"   # 只預估時間/容量
./run.sh "bladeRF-cli -d '*:serial=d8a5' -e 'spurcal run ch=both rates=61.44M gains=30,40,50,60 reps=12 confirm=no'"
./run.sh "bladeRF-cli -d '*:serial=d8a5' -e 'spurcal erase'"
```

`run` 先印出預估時間與最壞紀錄大小（flash 區塊 64 KiB），放不下會拒絕；每個通道前詢問是否已接負載（`confirm=no` 跳過，供腳本使用；`run.sh` 無 stdin 時必須加）。`info` 會顯示 `Spur calibration: 2026-10-06 09:15:39`、通道、取樣率、gain、條數；未校正顯示 `none`。

Python：

```bash
./run.sh "cd /workspace && PYTHONPATH=bladeRF/host/libraries/libbladeRF_bindings/python \
  python3 tools/spur_calibrate.py --serial d8a5 --channels 1,2 --rates 61.44e6 --gains 30,40,50,60 --reps 12 --yes"
./run.sh "cd /workspace && PYTHONPATH=bladeRF/host/libraries/libbladeRF_bindings/python python3 tools/spur_calibrate.py --serial d8a5 --info"
```

校正時應指定應用會用到的取樣率與 gain；未校正的 gain 會取最近值並放寬閘門，未校正的取樣率不套用校正表（模型濾波仍有效）。1 個取樣率 × 4 個 gain × 12 次約 8 秒、5 KB。

---

## 8. 在自己的程式中使用

Python（容器內，`PYTHONPATH` 指向綁定目錄）：

```python
from bladerf import _bladerf
import numpy as np

dev = _bladerf.BladeRF("*:serial=d8a5")
dev.set_tuning_mode(_bladerf.TuningMode.Host)
ch = _bladerf.CHANNEL_RX(0)
dev.set_gain_mode(ch, _bladerf.GainMode.Manual)
dev.set_gain(ch, 50)
plan = dev.sweep_plan(ch, 400e6, 6e9)                 # rx_both=True 掃雙通道；spur_filter 預設全開；smooth_edges=False 保留 tile 邊界
res, buf = dev.sweep_alloc_result(plan)
dev.sweep_run(ch, plan, res, 2000)
power = np.frombuffer(buf, dtype=np.float32)[:res.power_count_values]
avg = power[:plan.output_bin_count]                   # dBFS/bin
freqs = plan.output_start_freq_hz + np.arange(plan.output_bin_count) * plan.bin_width_hz
dev.sweep_stop()
```

C：`bladeRF2.h` 的 `FN_BLADERF2_SWEEP` 群組，`bladerf_sweep_plan()` → 重複 `bladerf_sweep_run()` → `bladerf_sweep_stop()`；完整範例與資料配置、dBFS → dBm 換算見 [docs/sweep_api_guide.md](docs/sweep_api_guide.md)。

---

## 9. 建置 FPGA 與模擬（開發者）

```bash
REV=sweep  TAG=mytag bash logs/fpga/par_seed.sh 2     # 獨立樹副本、指定 seed，約 45–60 分鐘
REV=hosted TAG=mytag bash logs/fpga/par_seed.sh 4
bash logs/fpga/sta_paths.sh sweep_s2 sweep             # 列出最差 timing 路徑
./run.sh "cd /workspace && python3 sim/run_det_sim.py && python3 sim/run_fft_sim.py"
```

結果：`results/<REV>xA4_<TAG>_s<seed>.rbf`、`results/fpga_reports/<REV>_<TAG>_s<seed>/`、`logs/fpga/build_a4_*.log`（含 `Worst-case setup slack`）。改過 Qsys 後要刪 `bladeRF/hdl/quartus/work/bladerf-micro-A4-<rev>`。詳見 bladeRF2_sweep_ext.md Part A。

---

## 10. 硬體回歸與 CW 驗證（開發者）

```bash
./run.sh "bash tools/v2_hw_tests.sh results/sweepxA4-0.16.0-S.2.rbf" 2>&1 | tee logs/v2_hw_tests.log
```

含單元測試、plan 硬體測試、hop、RX1 300 次、RX1+RX2、RX2、低增益底噪、BIST、中止重啟、模式切換、基線回歸、七個 CW 頻點、音調逐步平移掃描（每一步 LO 正確性）、雙通道隔離、拼接分析。CW 測試需第二片板當訊號源（`tools/cw_tx.py`、`analysis/cw_test.py`、`analysis/step_scan.sh`）。

Stage 9 驗收（相容性 / 產品強化）— **連續穩定性測試** `tools/stage9_stability.py`（使用 sweep 影像）：

```bash
./run.sh "cd /workspace && PYTHONPATH=bladeRF/host/libraries/libbladeRF_bindings/python python3 tools/stage9_stability.py --serial d8a5 --rounds 50 --iq-minutes 0.5 --sweep-minutes 0.5 --out results/stage9/stability.jsonl"   # 驗收設定：每輪 30 s IQ + 30 s sweep，50 輪
tail -f logs/stage9_stability.log      # 每個頻段 / 每輪一行
```

一輪 = **IQ_test**（雙 RX、OVERSAMPLE 超頻 76.8 MS/s、`BLADERF_FORMAT_SC8_Q7_META`；以 **quick tune**（AD9361 Fastlock，每次約 0.24 ms）快速輪切 915 → 1575.42 → 2437 → 3500 → 5800 MHz → 915 …，每個頻段每次收 1 筆 IQ = 15.36 ms = 1 179 648 樣本/通道，約 13 組多頻段 IQ/s，驗收設定 30 s（`--iq-minutes 0.5`）；每筆檢查 overrun、錯誤、樣本是否卡死/全零/削波，統計每頻段收到幾筆與有效秒數、有效接收比例）＋ **sweep**（RX1+RX2 400 MHz–6 GHz 連續掃描，驗收設定 30 s；檢查旗標與序號連續性）。`--rounds N` 連續 N 輪（0 = 直到 Ctrl-C），每個階段之間重新開啟裝置，發生例外時自動 `device_reset` 後繼續；全部通過才回傳 0。啟動時印出測試流程簡介；log 最下面一行持續更新「已測試 / 預估剩餘 hh:mm:ss」與目前輪次/階段（用 `tail -f` 觀看）；兩個階段都每 0.5% 進度記錄一行：IQ「已收幾組多頻段 IQ / 預計幾組」、sweep「已收幾筆 / 預計幾筆」；結尾列出每頻段收到幾筆與有效秒數、每筆 sweep 時間（p50/最短/最長）。參數：`--iq-minutes`、`--sweep-minutes`、`--rate`、`--block-ms`（每筆 IQ 長度，預設 15.36）、`--bands`（5 個中心頻率）、`--settle-us`（quick tune 後等待，預設 1000）、`--gain`、`--min-duty`（有效接收比例，預設 0.80）、`--min-clean`（預設 0.99）。

其他 Stage 9 工具：

```bash
./run.sh "bash tools/stage9_regression.sh results/sweepxA4-0.16.0-S.2.rbf"     # 原廠功能回歸（STAGE9_TX=1 加 TX 迴路測試）
./run.sh "cd /workspace && PYTHONPATH=bladeRF/host/libraries/libbladeRF_bindings/python python3 tools/stage9_transitions.py --serial d8a5 --iterations 20"
./run.sh "cd /workspace && PYTHONPATH=bladeRF/host/libraries/libbladeRF_bindings/python python3 tools/stage9_longrun.py --serial d8a5 --hours 8 --out results/stage9/longrun_8h.jsonl"
```

分別為：原廠 libbladeRF 測試程式全套（控制 API、RX 串流、時間戳、metadata、Quick Tune 排程、bias tee、trigger、擷取）、normal→sweep→normal 反覆切換（以 RX2 天線上的 777 MHz LTE 對 4.5 GHz 安靜頻段驗證調頻）、長時間掃描（每分鐘記錄旗標、序號缺口、延遲、串流統計、RFIC 溫度、RSS，每 30 分鐘做一次 normal 模式檢查，錯誤自動恢復）。結果見 [results/stage9_report.md](results/stage9_report.md)。

---

## 11. 常見問題

| 現象 | 處置 |
|---|---|
| `BLADERF_DEFAULT_TUNING_MODE=fpga` 下 quick tune 多頻段流程 `enable_module` 逾時、裝置掛住 | FPGA tuning mode 不支援此流程（原廠亦同），改用預設 host tuning mode；掛住後需重插 USB |
| `bladerf_sweep_plan` 回 `Operation not supported` | 載入的不是 sweep 影像；載入 `results/sweepxA4-0.16.0-S.2.rbf` |
| 一般 IQ 擷取逾時、沒資料 | 掃描程式被強制結束，RX mux 停在 FFT 模式：`./run.sh "bladeRF-cli -d '*:serial=d8a5' -e 'set rx_mux BASEBAND'"` |
| 工具開到錯的板子 | 加 `-d` / `--device` / `--serial` / `SWEEP_DEVICE` |
| `MISSING_STEPS` / corrupt | 主機負載過高（如同時跑 Quartus）；重跑並檢查 `status_flags` |
| `FFT_OVERFLOW` | 訊號超過 ADC 滿刻度，降低增益 |
| 固定頻率細線，換範圍不動 | 內部時脈諧波或 LO bin，預設已濾除；完全乾淨用 `--lo-bins 7 --clock-bins 2` 並做 `spurcal`；看原始值用 `--no-filter` |
| `spurcal run` 卡在提示 | `run.sh` 無 stdin，加 `confirm=no`（Python 用 `--yes`） |
| 要用 TX | 燒回 / 載入 `hosted` 影像 |
| 自己的 `bladeRF-cli -i` 佔用裝置 | 先關閉再跑測試 |

---

## 12. 版本紀錄

| 版本 | 日期 | 內容 |
|---|---|---|
| **0.16.0-S.2** | 2026-10-08 | FPGA 0.16.102（只改 Nios 版本字，timing 同 S.1）；libbladeRF：`bladerf_schedule_retune()` 後 `bladerf_enable_module()` 不再把 LO 拉回上一次正常調頻的頻率（quick tune → enable → 收 IQ 的流程每個頻段都正確），`bladerf_get_frequency()` 回傳召回頻率，每次 enable 省約 3 ms（每 slot 前置 8.7 ms → 4.7 ms）；`bladerf_set_gain()` 的 dB↔索引換算改用驅動內部頻率，quick tune 後的增益索引與原廠一致；`tools/stage9_stability.py` 改用時戳讀取；新增 `tools/band_switch_check.py`（換頻流程診斷：RX_NOW 舊資料、時戳讀取、quick tune 行為） |
| **0.16.0-S.1** | 2026-10-07 | **Stage 9 驗收通過**（`tools/stage9_stability.py` 50 輪 × IQ 30 s + sweep 30 s：97 700 筆 oversample 雙通道 IQ 0 overrun、11 250 筆 sweep 全部 clean；原廠功能回歸無新增 FAIL；20 次模式切換通過）；Python 綁定修正 `bladerf_format`、新增 quick tune / feature / RFIC 暫存器 API；第一個正式命名版本（取代 Preview 1 名稱）：tile 邊界平滑（`keep_tile_shape`，預設開）、FPGA 版本編碼 0.16.101 / 顯示 0.16.0-S.1、主機程式後綴 `-S.1`、`setup_tool.sh`（系統軟體安裝/移除 + 裝置設定）、`spurcal estimate`、裝置列表顯示 FPGA 版本、subtree 版控結構 |
| Preview 1 | 2026-10-06 | 首次整合：sweep FPGA revision（FFT/64、timing 收斂、無 TX）、hosted 回原廠；RX1 / RX2 / RX1+RX2；spur 濾除（LO、時脈/參考諧波、flash 校正表）與 `spurcal`；Fastlock 槽位修正；Python 綁定、web UI（雙通道、瀑布圖）、CW 驗證工具；文件與回歸腳本 |
| Stage 8 | 2026-10-05 | 11.4 sweeps/s（Nios SPI 與 profile 載入最佳化）、時序政策 |
| Stage 5–7 | 2026-10-05 | FPGA FFT / 偵測器、精簡框架傳輸、400 MHz–6 GHz 拼接、BIST 與環境訊號驗證 |
| Stage 0–4 | 2026-10-04 | 環境、Fastlock 可行性、plan 數學、Nios 掃頻引擎、FPGA 建置流程 |

---

## 13. 目錄索引

| 路徑 | 內容 |
|---|---|
| `bladeRF/` | 修改後的 Nuand 原始碼（git subtree，基底 commit `41b7fc70`，含上游完整歷史；合併上游更新的方法見 bladeRF2_sweep_ext.md A9） |
| `docs/sweep_api_guide.md` | API 教學 |
| `results/` | 隨附 FPGA 影像、最終 fitter/STA 報告、各階段報告（量測 CSV/JSON 不進版控） |
| `logs/fpga/` | 建置與 timing 分析腳本 |
| `setup_tool.sh`、`VERSION` | 互動式引導工具（系統軟體安裝/移除、燒錄、校正、Web UI、測試、回復原版）、專案版本號 |
| `sim/`、`analysis/`、`tools/` | GHDL 模擬、分析腳本、校正/CW/回歸工具 |
| `docker/` | Dockerfile（dev、fpga） |

#!/bin/bash
# setup_tool.sh — bladeRF 2.0 micro xA4 掃頻擴充（bladeRF2_sweep_ext）互動式設定工具
#
# 在 Ubuntu 主機上直接執行：  ./setup_tool.sh
#
#   1) 系統韌體/軟體設定：主機上 libbladeRF / bladeRF-cli / udev / Python 綁定的狀態，
#      安裝原廠 apt 版本、安裝本專案版本（原生建置到 /usr/local）、完全移除。需要 sudo。
#   2) bladeRF 裝置設定：列出所有 bladeRF（含 FPGA 版本）選一片 → 資訊、燒錄、校正、
#      Web UI、自動測試、回復原版。裝置操作透過 run.sh 在 Docker 容器內進行，不依賴
#      主機上安裝的 libbladeRF。
#
# 專案版本見 VERSION（0.16.0-S.n：由 Nuand FPGA 0.16.0 衍生的第 n 版）。

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$ROOT" || exit 1

PROJECT_VERSION=$(tr -d ' \n' < VERSION 2>/dev/null); PROJECT_VERSION=${PROJECT_VERSION:-unknown}
SWEEP_RBF=results/sweepxA4-${PROJECT_VERSION}.rbf      # 掃頻影像（無 TX）
HOSTED_RBF=results/hostedxA4-${PROJECT_VERSION}.rbf    # 本專案建置的原廠功能影像
NUAND_URL=https://www.nuand.com/fpga/hostedxA4-latest.rbf
NUAND_RBF=results/nuand_hostedxA4-latest.rbf
PYDIR=bladeRF/host/libraries/libbladeRF_bindings/python
IMAGE=bladerf2_sweep_ext:dev
HOST_BUILD=bladeRF/host/build-host                      # 原生（非 Docker）建置目錄
LOCAL_SHARE=/usr/local/share/bladeRF2_sweep
APT_PKGS="bladerf libbladerf2 libbladerf-dev bladerf-fpga-hostedxa4 bladerf-firmware-fx3 python3-bladerf"
APT_PKGS_ALL="$APT_PKGS libbladerf-doc soapysdr-module-bladerf soapysdr0.8-module-bladerf"
BUILD_DEPS="cmake build-essential pkg-config libusb-1.0-0-dev libedit-dev"

SERIAL=""; DEV=""; SHORT=""; PORTPATH=""
declare -a DEV_SERIAL DEV_PORT DEV_BUS DEV_NUM DEV_SPEED DEV_PID DEV_FPGA
PREREQ_DONE=0

C_B=$'\e[1m'; C_G=$'\e[32m'; C_Y=$'\e[33m'; C_R=$'\e[31m'; C_0=$'\e[0m'
say()  { echo "${C_B}$*${C_0}"; }
ok()   { echo "${C_G}✔ $*${C_0}"; }
warn() { echo "${C_Y}⚠ $*${C_0}"; }
err()  { echo "${C_R}✘ $*${C_0}"; }
hr()   { echo "------------------------------------------------------------------"; }
ask()  { local a; read -r -p "$1 " a; echo "$a"; }
yesno() { local a; read -r -p "$1 [y/N] " a; [[ "$a" =~ ^[Yy] ]]; }
pause() { read -r -p "按 Enter 繼續..." _; }

# 在容器內執行 bladeRF-cli 指令（分號分隔），指定目前選取的板子
cli()  { ./run.sh "bladeRF-cli -d '$DEV' -e '$1'"; }
# 在容器內執行任意指令
inrun() { ./run.sh "$*"; }

################################################################################
# 1) 系統韌體 / 軟體設定（主機端）
################################################################################

pkg_ver() { dpkg-query -W -f='${Version}' "$1" 2>/dev/null; }
pkg_installed() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q "install ok installed"; }
in_plugdev() { id -nG | tr ' ' '\n' | grep -qx plugdev; }

show_system_info() {
    say "目前主機上的 bladeRF 軟體 / 驅動"
    hr
    echo "${C_B}本專案版本${C_0}：$PROJECT_VERSION（原始碼 $ROOT）"
    echo
    echo "${C_B}PATH 中的 bladeRF-cli（第一個為實際使用）${C_0}"
    local found=0 b
    while read -r b; do
        [ -n "$b" ] || continue; found=1
        printf "  %-32s %s\n" "$b" "$("$b" --version 2>/dev/null | head -1 || echo '?')"
    done < <(which -a bladeRF-cli 2>/dev/null | awk '!seen[$0]++')
    [ $found = 1 ] || echo "  （無）"
    echo
    echo "${C_B}libbladeRF 共享函式庫（ldconfig，排在前面者優先）${C_0}"
    ldconfig -p | grep -i "libbladeRF.so" | sed 's/^\s*/  /' || echo "  （無）"
    [ -f /usr/local/lib/pkgconfig/libbladeRF.pc ] && echo "  /usr/local pkg-config 版本：$(grep -i '^Version' /usr/local/lib/pkgconfig/libbladeRF.pc | awk '{print $2}')"
    echo
    echo "${C_B}Ubuntu apt 套件（原廠 0.2024.05 系列：bladeRF-cli 1.9.0、FPGA hostedxA4 v0.14.0、FX3 韌體 v2.4.0）${C_0}"
    local p any=0
    for p in $APT_PKGS_ALL; do
        if pkg_installed "$p"; then printf "  %-28s %s\n" "$p" "$(pkg_ver "$p")"; any=1; fi
    done
    [ $any = 1 ] || echo "  （未安裝）"
    echo
    echo "${C_B}/usr/local 內的安裝（原生建置：本專案或其他來源）${C_0}"
    local f any2=0
    for f in /usr/local/bin/bladeRF-cli /usr/local/lib/libbladeRF.so.2 /usr/local/include/libbladeRF.h $LOCAL_SHARE; do
        [ -e "$f" ] && { printf "  %-40s %s\n" "$f" "$(date -r "$f" +%F)"; any2=1; }
    done
    [ -f $LOCAL_SHARE/VERSION ] && echo "  $LOCAL_SHARE/VERSION：$(cat $LOCAL_SHARE/VERSION)"
    [ -f $HOST_BUILD/install_manifest.txt ] && echo "  本專案 make install 清單：$HOST_BUILD/install_manifest.txt（$(wc -l < $HOST_BUILD/install_manifest.txt) 個檔案）"
    [ $any2 = 1 ] || echo "  （無）"
    echo
    echo "${C_B}udev 規則（USB 權限）${C_0}"
    local r any3=0 owner
    for r in $(ls /etc/udev/rules.d/88-nuand-*.rules /lib/udev/rules.d/*nuand* /lib/udev/rules.d/*bladerf* 2>/dev/null | sort -u); do
        any3=1
        owner=$(dpkg -S "$r" 2>/dev/null | cut -d: -f1); owner=${owner:-非套件（手動 / make install）}
        printf "  %-48s %s\n" "$r" "$owner"
    done
    [ $any3 = 1 ] || warn "  沒有 udev 規則：一般使用者將無法開啟 bladeRF"
    in_plugdev && echo "  使用者 $USER 在 plugdev 群組：是" || warn "  使用者 $USER 不在 plugdev 群組（udev 規則以 plugdev 授權）"
    echo
    echo "${C_B}FPGA / 韌體檔（libbladeRF 自動載入路徑 /usr/share/Nuand/bladeRF）${C_0}"
    if [ -n "$(ls /usr/share/Nuand/bladeRF/ 2>/dev/null)" ]; then
        ls -la /usr/share/Nuand/bladeRF/ | awk 'NR>3{printf "  %-24s %10s bytes  %s %s %s\n",$9,$5,$6,$7,$8}'
    else
        echo "  （無）"
    fi
    echo
    echo "${C_B}Python 綁定（$(command -v python3)）${C_0}"
    python3 - <<'PY' 2>/dev/null || echo "  未安裝（import bladerf 失敗）"
import bladerf, importlib.metadata as m
try: v = m.version("bladerf")
except Exception: v = "?"
print(f"  bladerf {v}  {bladerf.__file__}")
PY
    hr
}

ensure_sudo() {
    if ! sudo -v; then err "需要 sudo 權限"; return 1; fi
}

remove_local_install() {
    # 移除 /usr/local 內的原生安裝（以安裝清單為主，再補已知路徑）
    local -a files=()
    local f
    [ -f $HOST_BUILD/install_manifest.txt ] && while read -r f; do [ -e "$f" ] && files+=("$f"); done < $HOST_BUILD/install_manifest.txt
    for f in /usr/local/bin/bladeRF-cli /usr/local/bin/bladeRF-update /usr/local/bin/bladeRF-power /usr/local/bin/bladeRF-fsk \
             /usr/local/lib/libbladeRF.so /usr/local/lib/libbladeRF.so.2 /usr/local/lib/pkgconfig/libbladeRF.pc \
             /usr/local/include/libbladeRF.h /usr/local/include/bladeRF1.h /usr/local/include/bladeRF2.h \
             /usr/local/share/cmake/bladeRF /usr/local/share/doc/bladeRF* /usr/local/share/doc/libbladeRF* \
             /usr/share/bash-completion/completions/bladeRF-* /usr/share/zsh/site-functions/_bladeRF \
             /etc/udev/rules.d/88-nuand-bladerf1.rules /etc/udev/rules.d/88-nuand-bladerf2.rules /etc/udev/rules.d/88-nuand-bootloader.rules \
             $LOCAL_SHARE; do
        [ -e "$f" ] && files+=("$f")
    done
    if [ ${#files[@]} = 0 ]; then echo "  /usr/local 內沒有 bladeRF 安裝。"; return 0; fi
    echo "  將移除以下 /usr/local 與 udev 檔案："
    printf '%s\n' "${files[@]}" | sort -u | sed 's/^/    /'
    yesno "  確定移除？" || return 1
    ensure_sudo || return 1
    printf '%s\0' "${files[@]}" | sort -zu | xargs -0 sudo rm -rf
    sudo ldconfig
    ok "/usr/local 內的安裝已移除"
}

install_stock() {
    say "安裝原廠版本（Ubuntu apt 套件 0.2024.05）"
    echo "  內容：bladeRF-cli 1.9.0、libbladeRF 2.5、FPGA hostedxA4 v0.14.0 與 FX3 韌體 v2.4.0（套件安裝時自 nuand.com 下載）、python3-bladerf、udev 規則"
    echo "  套件：$APT_PKGS"
    if [ -e /usr/local/bin/bladeRF-cli ] || [ -e /usr/local/lib/libbladeRF.so.2 ]; then
        warn "/usr/local 內有原生安裝，會蓋過 apt 版本（PATH 與 ld.so 皆以 /usr/local 優先）。"
        if yesno "  先移除 /usr/local 內的安裝？"; then remove_local_install || return 1; fi
    fi
    yesno "開始安裝？" || return 1
    ensure_sudo || return 1
    sudo apt-get update && sudo apt-get install -y $APT_PKGS || { err "apt 安裝失敗"; return 1; }
    sudo udevadm control --reload-rules && sudo udevadm trigger
    in_plugdev || { sudo usermod -aG plugdev "$USER"; warn "已將 $USER 加入 plugdev，重新登入後生效"; }
    ok "原廠版本安裝完成"
    hr; show_system_info
}

host_build() {
    # 原生建置 libbladeRF / bladeRF-cli / 測試工具到 $HOST_BUILD（不需 sudo）
    local missing="" p
    for p in $BUILD_DEPS; do pkg_installed "$p" || missing="$missing $p"; done
    if [ -n "$missing" ]; then
        echo "  缺少建置套件：$missing"
        yesno "  以 apt 安裝？" || return 1
        ensure_sudo || return 1
        sudo apt-get install -y $missing || return 1
    fi
    mkdir -p $HOST_BUILD
    echo "  cmake + make（約 2–4 分鐘）..."
    (cd $HOST_BUILD && cmake -DCMAKE_BUILD_TYPE=Release -DENABLE_BACKEND_LIBUSB=ON -DINSTALL_UDEV_RULES=ON \
        -DVERSION_INFO_OVERRIDE=${PROJECT_VERSION#*-} -DCMAKE_INSTALL_PREFIX=/usr/local .. > cmake.log 2>&1 \
        && make -j"$(nproc)" > make.log 2>&1) || { err "建置失敗，見 $HOST_BUILD/cmake.log、make.log"; return 1; }
    ok "建置完成：bladeRF-cli $($HOST_BUILD/output/bladeRF-cli --version)"
}

install_project() {
    say "安裝本專案版本 $PROJECT_VERSION 到主機（/usr/local）"
    echo "  內容：libbladeRF 2.6.1-${PROJECT_VERSION#*-}（含 sweep API）、bladeRF-cli 1.10.0-${PROJECT_VERSION#*-}（含 spurcal）、測試工具、udev 規則、"
    echo "        Python 綁定（pip 安裝到目前的 python3）、FPGA 影像複製到 $LOCAL_SHARE"
    echo "  不會移除 apt 套件；/usr/local 在 PATH 與 ld.so 中優先，所以安裝後實際使用的是本專案版本。"
    [ -f $SWEEP_RBF ] || warn "找不到 $SWEEP_RBF（影像尚未建置？）"
    yesno "開始？" || return 1
    host_build || return 1
    ensure_sudo || return 1
    (cd $HOST_BUILD && sudo make install > install.log 2>&1) || { err "make install 失敗，見 $HOST_BUILD/install.log"; return 1; }
    sudo ldconfig
    sudo udevadm control --reload-rules && sudo udevadm trigger
    sudo mkdir -p $LOCAL_SHARE
    local f; for f in $SWEEP_RBF $HOSTED_RBF; do [ -f $f ] && sudo install -m 644 $f $LOCAL_SHARE/; done
    echo "$PROJECT_VERSION" | sudo tee $LOCAL_SHARE/VERSION > /dev/null
    echo "  安裝 Python 綁定..."
    if ! python3 -m pip install --quiet --upgrade $PYDIR 2>/dev/null; then
        python3 -m pip install --quiet --upgrade --break-system-packages $PYDIR || warn "Python 綁定安裝失敗（可手動：python3 -m pip install $PYDIR）"
    fi
    in_plugdev || { sudo usermod -aG plugdev "$USER"; warn "已將 $USER 加入 plugdev，重新登入後生效"; }
    hash -r
    ok "安裝完成：bladeRF-cli $(bladeRF-cli --version)"
    hr; show_system_info
}

remove_all() {
    say "完全移除主機上的 bladeRF 軟體"
    echo "  1. apt 套件：$(for p in $APT_PKGS_ALL; do pkg_installed "$p" && echo -n "$p "; done)"
    echo "  2. /usr/local 原生安裝與 udev 規則"
    echo "  3. Python 綁定（pip uninstall bladerf）"
    echo "  不影響本專案目錄與 Docker 容器內的工具（裝置設定選單仍可用）。"
    yesno "確定要全部移除？" || return 1
    ensure_sudo || return 1
    local p inst=""; for p in $APT_PKGS_ALL; do pkg_installed "$p" && inst="$inst $p"; done
    if [ -n "$inst" ]; then sudo apt-get purge -y $inst && sudo apt-get autoremove -y; fi
    remove_local_install
    python3 -m pip uninstall -y bladerf > /dev/null 2>&1 || python3 -m pip uninstall -y --break-system-packages bladerf > /dev/null 2>&1
    sudo ldconfig; sudo udevadm control --reload-rules 2>/dev/null
    hash -r
    ok "移除完成"
    hr; show_system_info
}

system_menu() {
    while true; do
        echo
        say "1) 系統韌體 / 軟體設定（主機）"
        show_system_info
        echo "  1) 安裝原廠版本（Ubuntu apt 套件：bladeRF-cli 1.9.0 / FPGA 0.14.0 / 韌體 2.4.0）"
        echo "  2) 安裝此專案版本（$PROJECT_VERSION，原生建置到 /usr/local）"
        echo "  3) 完全移除"
        echo "  r) 重新顯示    b) 回上層"
        case "$(ask "選擇：")" in
            1) install_stock;;
            2) install_project;;
            3) remove_all;;
            r) ;;
            b|0|q) return;;
            *) err "無效的選項";;
        esac
    done
}

################################################################################
# 2) bladeRF 裝置設定（透過 Docker 容器）
################################################################################

check_prereq() {
    [ $PREREQ_DONE = 1 ] && return 0
    local missing=0 f
    say "前置檢查（Docker 工作環境）"
    if ! command -v docker >/dev/null; then err "找不到 docker，請先安裝 Docker 並把使用者加入 docker 群組"; return 1; fi
    if ! docker info >/dev/null 2>&1; then err "docker 無法使用（權限或服務未啟動）：sudo usermod -aG docker \$USER 後重新登入"; return 1; fi
    ok "docker 可用"
    if ! docker image inspect $IMAGE >/dev/null 2>&1; then
        warn "找不到 Docker 映像 $IMAGE"
        if yesno "現在建置？（約 5–10 分鐘）"; then
            docker build -t $IMAGE -f docker/Dockerfile docker/ || { err "映像建置失敗"; return 1; }
        else missing=1; fi
    fi
    [ $missing = 0 ] && ok "Docker 映像 $IMAGE"
    if [ ! -x bladeRF/host/build/output/bladeRF-cli ]; then
        warn "尚未在容器內建置主機程式（bladeRF/host/build/output/bladeRF-cli 不存在）"
        if yesno "現在建置？（約 3–5 分鐘）"; then
            inrun "mkdir -p /workspace/bladeRF/host/build && cd /workspace/bladeRF/host/build && cmake -DCMAKE_BUILD_TYPE=Release -DENABLE_BACKEND_LIBUSB=ON -DVERSION_INFO_OVERRIDE=${PROJECT_VERSION#*-} .. && make -j\$(nproc)" || { err "建置失敗"; return 1; }
        else missing=1; fi
    fi
    [ $missing = 0 ] && ok "容器內主機程式（libbladeRF、bladeRF-cli、測試工具）"
    [ -f $SWEEP_RBF ] && ok "掃頻 FPGA 影像 $SWEEP_RBF ($(date -r $SWEEP_RBF +%F) $(stat -c %s $SWEEP_RBF) bytes)" || { err "缺少 $SWEEP_RBF"; missing=1; }
    [ -f $HOSTED_RBF ] && ok "原廠功能 FPGA 影像 $HOSTED_RBF ($(date -r $HOSTED_RBF +%F))" || warn "缺少 $HOSTED_RBF（回復原版時只能用 Nuand 官方影像或自訂檔案）"
    [ $missing = 0 ] || { err "前置條件不足，請先補齊"; return 1; }
    hr
    PREREQ_DONE=1
}

scan_devices() {
    DEV_SERIAL=(); DEV_PORT=(); DEV_BUS=(); DEV_NUM=(); DEV_SPEED=(); DEV_PID=(); DEV_FPGA=()
    local d; local -a rows=()
    for d in /sys/bus/usb/devices/*; do
        [ -f "$d/idVendor" ] || continue
        [ "$(cat "$d/idVendor")" = "2cf0" ] || continue
        rows+=("$(basename "$d")|$(cat "$d/idProduct")|$(cat "$d/serial" 2>/dev/null)|$(cat "$d/busnum")|$(cat "$d/devnum")|$(cat "$d/speed")")
    done
    local i=0
    while IFS='|' read -r port pid serial bus num speed; do
        [ -n "$port" ] || continue
        DEV_PORT[i]=$port; DEV_PID[i]=$pid; DEV_SERIAL[i]=$serial; DEV_BUS[i]=$bus; DEV_NUM[i]=$num; DEV_SPEED[i]=$speed
        i=$((i+1))
    done < <(printf '%s\n' "${rows[@]}" | sort -V)
    query_fpga_versions
}

# 用一個容器依序開啟每片 bladeRF 2.0，讀取目前載入的 FPGA 版本與來源
query_fpga_versions() {
    local i script="" serial ver
    for i in "${!DEV_SERIAL[@]}"; do
        DEV_FPGA[i]="-"
        [ "${DEV_PID[i]}" = "5250" ] || continue
        script+="echo \"@${DEV_SERIAL[i]}|\$(bladeRF-cli -d '*:serial=${DEV_SERIAL[i]}' -e version 2>/dev/null | grep 'FPGA version' | sed 's/.*FPGA version: *//')\"; "
    done
    [ -n "$script" ] || return
    echo "  （查詢各板 FPGA 版本中...）"
    while IFS='|' read -r serial ver; do
        serial=${serial#@}
        for i in "${!DEV_SERIAL[@]}"; do
            [ "${DEV_SERIAL[i]}" = "$serial" ] || continue
            case "$ver" in
                "")               DEV_FPGA[i]="無法開啟（使用中？）";;
                *"SPI flash"*)    DEV_FPGA[i]="${ver%% *} (flash)";;
                *"USB host"*)     DEV_FPGA[i]="${ver%% *} (RAM)";;
                *)                DEV_FPGA[i]="${ver%% *}";;
            esac
        done
    done < <(inrun "$script" 2>/dev/null | grep '^@')
}

pid_name() {
    case "$1" in
        5250) echo "bladeRF 2.0 micro";;
        5246) echo "bladeRF x40/x115（不支援）";;
        *)    echo "Nuand 裝置 $1";;
    esac
}

list_devices() {
    scan_devices
    echo
    say "偵測到的 bladeRF（依 USB 連接埠排序）"
    printf "  %-4s %-34s %-10s %-9s %-8s %-22s %s\n" "排序" "序號" "USB埠" "Bus/Dev" "速度" "FPGA 版本 (來源)" "型號"
    local i
    for i in "${!DEV_SERIAL[@]}"; do
        local mark=""; [ "${DEV_SERIAL[i]}" = "$SERIAL" ] && mark=" ${C_G}<== 目前${C_0}"
        printf "  %-4s %-34s %-10s %-9s %-8s %-22s %s%s\n" "$((i+1))" "${DEV_SERIAL[i]}" "${DEV_PORT[i]}" \
            "${DEV_BUS[i]}/${DEV_NUM[i]}" "${DEV_SPEED[i]}M" "${DEV_FPGA[i]}" "$(pid_name "${DEV_PID[i]}")" "$mark"
    done
    echo "  FPGA 版本：0.16.0 / 0.14.0 = Nuand 原廠；0.16.0-S.n = 本專案第 n 版（sweep 或 hosted 影像，選項 1 可分辨；原廠工具會顯示為 0.16.10n）"
    if [ ${#DEV_SERIAL[@]} = 0 ]; then
        warn "沒有偵測到任何 bladeRF（VID 2cf0）。請確認 USB 線已接上；USB 3.0 埠速度應顯示 5000M。"
    fi
    echo
}

select_device() {
    while true; do
        list_devices
        [ ${#DEV_SERIAL[@]} = 0 ] && { yesno "重新掃描？" && continue || return 1; }
        local n; n=$(ask "輸入排序編號選擇這次要設定的 bladeRF（r = 重新掃描，b = 回上層）：")
        case "$n" in
            b|q) return 1;;
            r|"") continue;;
        esac
        if [[ "$n" =~ ^[0-9]+$ ]] && [ "$n" -ge 1 ] && [ "$n" -le ${#DEV_SERIAL[@]} ]; then
            local i=$((n-1))
            if [ "${DEV_PID[i]}" != "5250" ]; then err "此工具只支援 bladeRF 2.0 micro"; continue; fi
            SERIAL=${DEV_SERIAL[i]}; SHORT=${SERIAL:0:8}; DEV="*:serial=$SERIAL"; PORTPATH=${DEV_PORT[i]}
            ok "已選擇 $SERIAL（USB 埠 $PORTPATH）"
            return 0
        fi
        err "無效的編號"
    done
}

# 列出除了目前板子以外的其他 bladeRF 2.0（給 CW 訊號源用）
other_devices() {
    local i
    for i in "${!DEV_SERIAL[@]}"; do
        [ "${DEV_SERIAL[i]}" != "$SERIAL" ] && [ "${DEV_PID[i]}" = "5250" ] && echo "${DEV_SERIAL[i]}"
    done
}

# 回傳 0 = 目前載入的 FPGA 支援掃頻（sweep 影像），1 = 不支援（原廠/hosted），2 = 無法判斷
sweep_capable() {
    local out
    out=$(inrun "libbladeRF_test_sweep_plan -H -d '$DEV' 2>&1 | tail -3")
    if echo "$out" | grep -q "not supported\|UNSUPPORTED"; then return 1; fi
    if echo "$out" | grep -q " 0 failures"; then return 0; fi
    echo "$out"; return 2
}

reset_mux() { cli "set rx_mux BASEBAND" >/dev/null 2>&1; }

fpga_version_line() { cli "version" | grep -i "FPGA version" | sed 's/.*FPGA version: *//'; }

show_info() {
    say "1) bladeRF 資訊 — $SERIAL"
    hr
    echo "${C_B}原版資訊（version / info）${C_0}"
    cli "version; info" | sed -n '/Serial/,$p;/version/,/^$/p' | grep -v '^$' | sed 's/^/  /'
    hr
    local ver src kind
    ver=$(fpga_version_line)
    case "$ver" in
        *"SPI flash"*) src="flash（開機自動載入）";;
        *"USB host"*)  src="USB 主機 RAM 載入（重新上電後會回到 flash 內的影像）";;
        *)             src="未知";;
    esac
    case "${ver%% *}" in
        *-S.*) kind="本專案影像（${ver%% *}）";;
        *)     kind="Nuand 原廠影像（${ver%% *}）";;
    esac
    echo "  FPGA 版本：          $ver"
    echo "  FPGA 來源：          $kind"
    echo "  FPGA 載入來源：      $src"
    echo -n "  掃頻擴充（sweep 影像）：  "
    sweep_capable; local rc=$?
    case $rc in
        0) ok "有（CAPS 回報偵測器 + RX2 + 無 TX）";;
        1) warn "無 — 目前載入的是原廠 / hosted 影像，不能掃頻";;
        *) err "無法判斷（見上方輸出）";;
    esac
    [ $rc = 0 ] && [ "$src" != "${src#flash}" ] && ok "flash 內已燒錄此掃頻 FPGA"
    [ $rc = 0 ] && [ "$src" != "${src#USB}" ]  && warn "目前掃頻影像只在 RAM；flash 內容未必是掃頻影像"
    [ -f $SWEEP_RBF ] && echo "  隨附掃頻影像檔：     $SWEEP_RBF（$(date -r $SWEEP_RBF +%F)，sha256 $(sha256sum $SWEEP_RBF | cut -c1-12)…）"
    hr
    echo "${C_B}接負載校正（spurcal）${C_0}"
    cli "spurcal" 2>/dev/null | grep -i "spur" | sed 's/^ */  /' || warn "  無法讀取校正資訊"
    hr
    reset_mux
}

current_devnum() {
    local d
    for d in /sys/bus/usb/devices/*; do
        [ -f "$d/serial" ] && [ "$(cat "$d/serial" 2>/dev/null)" = "$SERIAL" ] && { cat "$d/devnum"; return; }
    done
}

wait_reenumerate() {
    # $1 = 原本的 devnum；等到同序號以新的 devnum 出現
    local old=$1 i d
    say "重新啟動板子，讓它從 flash 載入 FPGA"
    echo "  嘗試以軟體重置（bladerf_device_reset，FX3 重新開機後自動從 flash 載入）..."
    inrun "cd /workspace/$PYDIR && python3 -c \"from bladerf import _bladerf; d=_bladerf.BladeRF('$DEV'); d.device_reset()\"" >/dev/null 2>&1
    for i in $(seq 1 45); do
        sleep 2
        for d in /sys/bus/usb/devices/*; do
            [ -f "$d/serial" ] && [ "$(cat "$d/serial" 2>/dev/null)" = "$SERIAL" ] || continue
            if [ "$(cat "$d/devnum")" != "$old" ]; then
                sleep 3; ok "板子已重新列舉（$(basename "$d")，Dev $(cat "$d/devnum")）"; return 0
            fi
        done
    done
    warn "軟體重置後沒有看到重新列舉。請拔掉再插回此板子的 USB 線（USB 埠 $PORTPATH）。"
    for i in $(seq 1 90); do
        sleep 2
        for d in /sys/bus/usb/devices/*; do
            [ -f "$d/serial" ] && [ "$(cat "$d/serial" 2>/dev/null)" = "$SERIAL" ] || continue
            [ "$(cat "$d/devnum")" != "$old" ] && { sleep 3; ok "板子已重新列舉"; return 0; }
        done
    done
    err "等待逾時；請確認板子有重新接上後再執行「1) bladeRF 資訊」檢查"
    return 1
}

flash_image() {
    # $1 = rbf 路徑, $2 = 說明, $3 = 期望 sweep_capable 結果 (0/1)
    local rbf=$1 desc=$2 expect=$3
    say "燒錄 FPGA 到 flash — $desc"
    echo "  板子：$SERIAL（USB 埠 $PORTPATH），目前 FPGA：$(fpga_version_line)"
    echo "  影像：$rbf（$(stat -c %s "$rbf") bytes，$(date -r "$rbf" +%F)）"
    echo "  只會擦寫 FPGA 影像區，不影響韌體、序號/VCTCXO 校正頁與 spurcal 校正表。"
    yesno "確定要燒錄？" || { warn "已取消"; return 1; }
    local old; old=$(current_devnum)
    inrun "bladeRF-cli -d '$DEV' -L $rbf" || { err "燒錄失敗"; return 1; }
    ok "燒錄完成（已寫入並驗證）"
    wait_reenumerate "$old" || return 1
    local ver; ver=$(fpga_version_line)
    echo "  重新載入後的 FPGA：$ver"
    sweep_capable; local rc=$?
    if [ "$rc" = "$expect" ] && echo "$ver" | grep -q "SPI flash"; then
        ok "驗證通過：$desc 已從 flash 載入"
    else
        err "驗證結果與預期不符（rc=$rc），請用「1) bladeRF 資訊」檢查"; return 1
    fi
    reset_mux
}

flash_sweep() { flash_image $SWEEP_RBF "掃頻影像 sweep $PROJECT_VERSION（無 TX）" 0; }

ram_load_sweep() {
    say "8) RAM 載入掃頻影像（測試用，重新上電即消失）"
    inrun "bladeRF-cli -d '$DEV' -l $SWEEP_RBF" || { err "載入失敗"; return 1; }
    sleep 2
    echo "  FPGA：$(fpga_version_line)"
    sweep_capable && ok "掃頻影像已載入並可用" || { err "載入後仍無掃頻能力"; return 1; }
    reset_mux
}

ensure_sweep_loaded() {
    sweep_capable && return 0
    warn "目前載入的 FPGA 不支援掃頻"
    echo "  a) 燒錄掃頻影像到 flash（永久）   b) 只 RAM 載入（這次測試用）   其他 = 取消"
    case "$(ask "選擇：")" in
        a) flash_sweep;;
        b) ram_load_sweep;;
        *) return 1;;
    esac
}

restore_stock() {
    say "7) 回復原版 FPGA"
    echo "  a) 本專案建置的原廠功能影像 $HOSTED_RBF（同一份原始碼、含 TX、timing 收斂；版本顯示 $PROJECT_VERSION，推薦）"
    echo "  b) 下載 Nuand 官方最新 hostedxA4 影像（$NUAND_URL）"
    echo "  c) 指定自己的 .rbf 檔案路徑"
    local rbf
    case "$(ask "選擇：")" in
        a) rbf=$HOSTED_RBF; [ -f "$rbf" ] || { err "找不到 $rbf"; return 1; };;
        b) say "下載中..."; curl -fL --progress-bar "$NUAND_URL" -o "$NUAND_RBF" || { err "下載失敗"; return 1; }
           ok "已下載 $NUAND_RBF（$(stat -c %s $NUAND_RBF) bytes）"; rbf=$NUAND_RBF;;
        c) rbf=$(ask "rbf 路徑（相對於專案目錄）："); [ -f "$rbf" ] || { err "找不到 $rbf"; return 1; };;
        *) warn "已取消"; return 1;;
    esac
    flash_image "$rbf" "原廠功能影像（hosted，無掃頻）" 1
}

calibrate() {
    say "3) 校正 Sweep（接 50 Ω 負載量測內部雜訊，結果存入 flash）"
    ensure_sweep_loaded || return 1
    echo "  目前校正狀態："; cli "spurcal" | grep -i spur | sed 's/^ */    /'
    hr
    echo "  請輸入要校正的參數（直接 Enter 用預設值；應涵蓋日後實際使用的取樣率與 gain）"
    local rates gains reps chs
    rates=$(ask "  取樣率清單，逗號分隔，可用 M 字尾 [61.44M]：");  rates=${rates:-61.44M}
    gains=$(ask "  RX gain 清單 (dB)，逗號分隔 [30,40,50,60]：");   gains=${gains:-30,40,50,60}
    reps=$(ask  "  每點掃描次數 [12]：");                             reps=${reps:-12}
    chs=$(ask   "  校正通道：both / 1 / 2 [both]：");                 chs=${chs:-both}
    local list
    case "$chs" in both) list="1 2";; 1) list="1";; 2) list="2";; *) err "通道必須是 both、1 或 2"; return 1;; esac
    hr
    echo "  預估（容量不足時會拒絕）："
    cli "spurcal estimate ch=$chs rates=$rates gains=$gains reps=$reps" 2>&1 | grep -v "^\s*$" | sed 's/^ */    /'
    if [ "${PIPESTATUS[0]}" != 0 ]; then err "預估失敗（容量不足或參數錯誤），請減少取樣率 / gain 數量"; return 1; fi
    hr
    echo "  只有一個 50 Ω 負載也沒關係：每個通道量測前都會提示你改接。"
    echo "  校正期間不要在板子附近使用會發射的設備；另一個 RX 不接天線（空接或接負載）。"
    yesno "開始校正？" || { warn "已取消"; return 1; }
    local c
    for c in $list; do
        echo
        say "  >> 請把 50 Ω 負載接到 RX$c（SMA），其他東西不要接。"
        pause
        echo "  校正 RX$c 中..."
        cli "spurcal run ch=$c rates=$rates gains=$gains reps=$reps confirm=no" 2>&1 | grep -v "^\s*$" | sed 's/^/    /'
        if [ "${PIPESTATUS[0]}" != 0 ]; then err "RX$c 校正失敗"; reset_mux; return 1; fi
        ok "RX$c 校正完成並已寫入 flash"
    done
    reset_mux
    hr
    echo "  目前校正狀態："; cli "spurcal" | grep -i spur | sed 's/^ */    /'
    ok "校正完成。之後掃頻預設會套用校正表（spur_filter 含 CAL）。"
}

web_ui() {
    say "5) 開啟 Web UI"
    ensure_sweep_loaded || return 1
    local port gain chan
    port=$(ask "  HTTP 埠 [8080]：");                    port=${port:-8080}
    gain=$(ask "  RX gain (dB) [50]：");                 gain=${gain:-50}
    chan=$(ask "  掃描通道 rx1 / rx2 / both [both]：");  chan=${chan:-both}
    hr
    echo "  瀏覽器開啟："
    echo "    http://localhost:$port/"
    local ip; for ip in $(hostname -I); do echo "    http://$ip:$port/"; done
    echo "  按 Ctrl-C 結束並回到選單。"
    hr
    trap ':' INT
    RUN_PORTS=$port:$port ./run.sh "cd /workspace/$PYDIR && PYTHONPATH=. python3 ../../../examples/python/sweep_web/sweep_web.py --serial $SERIAL --port $port --gain $gain --channel $chan"
    trap - INT
    echo
    reset_mux
    ok "Web UI 已結束"
}

auto_test() {
    say "6) 自動測試（硬體回歸）"
    ensure_sweep_loaded || return 1
    local src="" others
    others=$(other_devices)
    if [ -n "$others" ]; then
        echo "  偵測到其他 bladeRF 2.0，可作為 CW 訊號源（TX1 → 6 dB 衰減器 → 本板 RX1）："
        echo "$others" | sed 's/^/    /'
        if yesno "  已接好訊號源，要包含 CW 驗證（約多 5 分鐘，訊號源會發射 ≤ 40 dB gain 進纜線）？"; then
            src=$(ask "  訊號源序號（可只輸入前 4 碼）[$(echo "$others" | head -1 | cut -c1-4)]：")
            src=${src:-$(echo "$others" | head -1 | cut -c1-4)}
        fi
    else
        echo "  沒有其他 bladeRF，略過 CW 驗證（只做本板的功能與底噪測試）。"
    fi
    mkdir -p logs
    local log="logs/setup_tests_${SHORT}_$(date +%Y%m%d_%H%M%S).log"
    echo "  約 8–15 分鐘，結果同時寫入 $log"
    yesno "開始？" || return 1
    local skip=1; [ -n "$src" ] && skip=0
    trap ':' INT
    ./run.sh "DUT='$DEV' SRC='$src' SKIP_CW=$skip bash tools/v2_hw_tests.sh $SWEEP_RBF" 2>&1 | tee "$log"
    trap - INT
    reset_mux
    hr
    echo "  摘要（summary 行；每行應為 N/N sweeps clean）："
    grep -E "summary:|checks, .* failures|ALL PASS|FAIL|DONE" "$log" | sed 's/^/    /'
    ok "測試結束，完整紀錄：$log"
}

device_menu() {
    check_prereq || return 1
    select_device || return 1
    while true; do
        echo
        say "2) bladeRF 裝置設定 — 目前板子：$SERIAL（USB 埠 $PORTPATH）　專案版本 $PROJECT_VERSION"
        echo "  1) bladeRF 資訊（原版資訊、是否燒錄掃頻 FPGA、版本、日期、是否校正）"
        echo "  2) 燒錄掃頻 FPGA 到 flash"
        echo "  3) 校正 Sweep（接 50 Ω 負載）"
        echo "  4) 燒錄 FPGA 並校正"
        echo "  5) 開啟 Web UI"
        echo "  6) 自動測試"
        echo "  7) 回復原版 FPGA"
        echo "  8) RAM 載入掃頻影像（不燒錄，測試用）"
        echo "  9) 重新選擇 bladeRF"
        echo "  b) 回上層    0) 離開"
        case "$(ask "選擇：")" in
            1) show_info;;
            2) flash_sweep;;
            3) calibrate;;
            4) flash_sweep && calibrate;;
            5) web_ui;;
            6) auto_test;;
            7) restore_stock;;
            8) ram_load_sweep;;
            9) select_device || return 0;;
            b) return 0;;
            0|q) exit 0;;
            *) err "無效的選項";;
        esac
    done
}

main_menu() {
    while true; do
        echo
        say "bladeRF2_sweep_ext 設定工具 — 專案版本 $PROJECT_VERSION"
        echo "  1) 系統韌體 / 軟體設定（主機上的 libbladeRF、bladeRF-cli、驅動；安裝 / 移除）"
        echo "  2) bladeRF 裝置設定（選板子 → 資訊、燒錄、校正、Web UI、測試、回復原版）"
        echo "  0) 離開"
        case "$(ask "選擇：")" in
            1) system_menu;;
            2) device_menu;;
            0|q) exit 0;;
            *) err "無效的選項";;
        esac
    done
}

# 直接執行時進入互動流程；被 source 時只載入函式（供測試或其他腳本使用）
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main_menu
fi

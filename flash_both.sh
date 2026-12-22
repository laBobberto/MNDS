#!/usr/bin/env bash
set -euo pipefail

# Автоматическая прошивка обеих Tang Nano 9K во Flash-память (по умолчанию, с -f):
#   - прошивка сохраняется при отключении питания/USB и стартует автоматически
#   - передайте --sram для быстрой временной загрузки в SRAM
#   - самое раннее подключённое устройство (меньший USB devnum) -> ПЛИС 1 (build/fpga1_master.fs)
#   - самое новое подключённое устройство (больший USB devnum)  -> ПЛИС 2 (build/fpga2_slave_tsr.fs)

MODE="Flash"
FLASH_FLAG="--unprotect-flash -f -r"
if [[ "${1:-}" == "--sram" ]]; then
    MODE="SRAM"
    FLASH_FLAG=""
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW1="${SCRIPT_DIR}/build/fpga1_master.fs"
FW2="${SCRIPT_DIR}/build/fpga2_slave_tsr.fs"

if [[ ! -f "$FW1" || ! -f "$FW2" ]]; then
    echo "Ошибка: не найдены файлы прошивок $FW1 или $FW2" >&2
    exit 1
fi

mapfile -t DEVS < <(
    openFPGALoader --scan-usb | python3 -c '
import sys, re
devs = []
for line in sys.stdin:
    m = re.match(r"^\s*(\d+)\s+(\d+)\s+0x0403:0x6010\b", line)
    if m:
        bus, dev = int(m.group(1)), int(m.group(2))
        devs.append((dev, bus, f"{bus:03d}:{dev:03d}"))
devs.sort()
for _, _, bd in devs:
    print(bd)
'
)

if [[ ${#DEVS[@]} -lt 2 ]]; then
    echo "Ошибка: найдено плат Tang Nano 9K: ${#DEVS[@]} (нужно 2)." >&2
    openFPGALoader --scan-usb || true
    exit 1
fi

DEV_OLDEST="${DEVS[0]}"
DEV_NEWEST="${DEVS[-1]}"

echo "Найдено плат: ${#DEVS[@]} (режим записи: ${MODE})"
echo "  ПЛИС 1 (старое устройство ${DEV_OLDEST}) <- ${FW1}"
echo "  ПЛИС 2 (новое устройство  ${DEV_NEWEST}) <- ${FW2}"

openFPGALoader -b tangnano9k ${FLASH_FLAG} --busdev-num "${DEV_OLDEST}" "${FW1}"
openFPGALoader -b tangnano9k ${FLASH_FLAG} --busdev-num "${DEV_NEWEST}" "${FW2}"

echo "Готово! Обе платы успешно прошиты в ${MODE}."

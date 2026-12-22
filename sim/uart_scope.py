#!/usr/bin/env python3
"""
USB-UART осциллограф для ПЛИС 2 (Tang Nano 9K #2).
Принимает 5-байтные пакеты: [0xAA, phase, {adc[11:8], dac[11:8]}, adc[7:0], dac[7:0]]
на скорости 115200 бод (частота кадров 1 кГц — каждый 5-й отсчёт 5 кГц).

Использование:
  python3 sim/uart_scope.py --port /dev/ttyUSB3 --seconds 3.0
"""

import argparse
import sys
import time
import serial
import numpy as np

PHASE_NAMES = {0: "RECORD", 1: "TSR", 2: "CATCHUP", 3: "FREE_RUN"}


def capture(port: str, baud: int, seconds: float):
    ser = serial.Serial(port, baud, timeout=1.0)
    ser.reset_input_buffer()

    samples = []
    t_end = time.time() + seconds
    buf = bytearray()

    print(f"Слушаю {port} @ {baud} бод в течение {seconds:.1f} с...")
    while time.time() < t_end:
        chunk = ser.read(256)
        if chunk:
            buf.extend(chunk)
        while len(buf) >= 5:
            if buf[0] != 0xAA:
                idx = buf.find(0xAA)
                if idx == -1:
                    buf.clear()
                    break
                del buf[:idx]
                if len(buf) < 5:
                    break
            pkt = buf[:5]
            del buf[:5]
            phase = pkt[1] & 0x07
            adc_u12 = ((pkt[2] >> 4) << 8) | pkt[3]
            dac_u12 = ((pkt[2] & 0x0F) << 8) | pkt[4]
            samples.append((phase, adc_u12, dac_u12))
    ser.close()
    return samples


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True, help="UART порт ПЛИС 2 (например /dev/ttyUSB3)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=2.5)
    parser.add_argument("--out", default="/tmp/uart_capture.png")
    args = parser.parse_args()

    samples = capture(args.port, args.baud, args.seconds)
    print(f"Принято отсчётов: {len(samples)}")
    if not samples:
        print("Нет данных! Проверь порт и что прошивка ПЛИС 2 запущена.")
        sys.exit(1)

    arr = np.array(samples, dtype=np.int32)
    phases, adc, dac = arr[:, 0], arr[:, 1], arr[:, 2]

    print(f"Точка 1 (АЦП MCP3201): min={adc.min()}, max={adc.max()}, mean={adc.mean():.1f}")
    print(f"Точка 2 (ЦАП MCP4921): min={dac.min()}, max={dac.max()}, mean={dac.mean():.1f}")

    for ph in sorted(set(phases)):
        mask = phases == ph
        diff = np.abs(adc[mask] - dac[mask])
        print(f"  Фаза {ph} ({PHASE_NAMES.get(ph, '?')}): {mask.sum()} отсч., "
              f"ср. |Точка1 - Точка2| = {diff.mean():.1f} LSB, min={diff.min()} LSB")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        t = np.arange(len(adc)) / 1000.0
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
        ax1.plot(t, adc, label="Точка 1 (АЦП MCP3201)", lw=1.2)
        ax1.plot(t, dac, label="Точка 2 (Slave -> MCP4921)", lw=1.2, alpha=0.85)
        ax1.set_ylabel("Код (0..4095)")
        ax1.set_title("Снятый тракт ПЛИС1 -> DAC121S101 -> MCP3201 -> ПЛИС2 (TSR)")
        ax1.grid(True, alpha=0.3)
        ax1.legend()

        ax2.plot(t, np.abs(adc - dac), color="tab:red", lw=1.0, label="|Точка 1 - Точка 2| (LSB)")
        ax2.set_ylabel("Ошибка (LSB)")
        ax2.set_xlabel("Время (с)")
        ax2.grid(True, alpha=0.3)
        ax2.legend()

        plt.tight_layout()
        plt.savefig(args.out, dpi=140)
        print(f"График сохранён: {args.out}")
    except Exception as exc:
        print(f"График не построен ({exc}), но данные собраны.")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
График симуляции TSR (Sprott Case B, Q8.24 + 12-бит ЦАП/АЦП):
Показывает фазы:
  0: Запись окна (400 шагов)
  1: Синхронизация TSR (120 итераций Forward+Backward)
  2: Догон времени (249 шагов)
  3: Свободное моделирование (K = 0, 8000 шагов = 40 модельных секунд)
"""

import os
import sys
import random

import matplotlib
matplotlib.use("Qt5Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(__file__))
import sprott_b_tsr_sim as s


def run_and_plot(free_steps=8000, noise_lsb=1, seed=42):
    random.seed(seed)
    norm_shift = 15
    win_size = 400
    tsr_iters = 120
    catchup_steps = 249  # как в аппаратном tb_full_chain при 5 кГц

    # Прогрев Master на аттрактор
    mx, my, mz = s.to_q24(0.1), s.to_q24(0.1), s.to_q24(0.1)
    for _ in range(1000):
        mx, my, mz = s.cd_step_q24(mx, my, mz, 0, 0, False)

    # Начальное рассинхронизированное состояние Slave
    sx, sy, sz = s.to_q24(-1.5), s.to_q24(1.5), s.to_q24(0.5)

    t_list, pt1_list, pt2_list, err_list, phase_list = [], [], [], [], []
    win_adc = []
    t_idx = 0

    def record_point(p):
        nonlocal t_idx
        m_u12 = s.norm_q24_to_u12(my, norm_shift)
        s_u12 = s.norm_q24_to_u12(sy, norm_shift)
        t_list.append(t_idx * 0.005)
        pt1_list.append(m_u12 * 3.3 / 4095.0)
        pt2_list.append(s_u12 * 3.3 / 4095.0)
        err_list.append(abs(m_u12 - s_u12))
        phase_list.append(p)
        t_idx += 1

    # Фаза 0: Запись окна (400 шагов), Slave работает автономно
    for _ in range(win_size):
        mx, my, mz = s.cd_step_q24(mx, my, mz, 0, 0, False)
        sx, sy, sz = s.cd_step_q24(sx, sy, sz, 0, 0, False)
        adc_u12 = s.norm_q24_to_u12(my, norm_shift)
        if noise_lsb > 0:
            adc_u12 = max(0, min(4095, adc_u12 + random.randint(-noise_lsb, noise_lsb)))
        win_adc.append(adc_u12)
        record_point(0)

    # Фаза 1: TSR (Forward + Backward на записанном окне, в реальном времени Master идёт вперёд)
    for _ in range(tsr_iters):
        for k in range(win_size - 1):
            sx, sy, sz = s.cd_step_q24(sx, sy, sz, s.denorm_u12_to_q24(win_adc[k], norm_shift), 0, True)
        for k in range(win_size - 1, 0, -1):
            sx, sy, sz = s.cd_step_q24(sx, sy, sz, s.denorm_u12_to_q24(win_adc[k], norm_shift), 1, True)
    for k in range(win_size - 1):
        sx, sy, sz = s.cd_step_q24(sx, sy, sz, s.denorm_u12_to_q24(win_adc[k], norm_shift), 0, True)

    # Фаза 2: Догон реального времени (Master и Slave догоняют missed = catchup_steps)
    for _ in range(catchup_steps):
        mx, my, mz = s.cd_step_q24(mx, my, mz, 0, 0, False)
        sx, sy, sz = s.cd_step_q24(sx, sy, sz, 0, 0, False)
        record_point(2)

    # Фаза 3: Свободное моделирование (K = 0)
    sync_hold_steps = 0
    broke = False
    for _ in range(free_steps):
        mx, my, mz = s.cd_step_q24(mx, my, mz, 0, 0, False)
        sx, sy, sz = s.cd_step_q24(sx, sy, sz, 0, 0, False)
        record_point(3)
        if not broke:
            if err_list[-1] < 64:
                sync_hold_steps += 1
            else:
                broke = True

    print(f"Симуляция (noise=±{noise_lsb} Отсчет): ошибка на старте фазы 3 = {err_list[win_size + catchup_steps]} Отсчет")
    print(f"Удержание < 64 Отсчет при K=0: {sync_hold_steps} шагов ({sync_hold_steps * 0.005:.2f} модельных секунд)")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 6.8), sharex=True)
    fig.canvas.manager.set_window_title("TSR Симуляция (Q8.24 + 12-бит ЦАП/АЦП)")

    ax1.plot(t_list, pt1_list, color="#0d6efd", lw=1.4, label="Точка 1 (Master)")
    ax1.plot(t_list, pt2_list, color="#dc3545", lw=1.2, ls="--", label="Точка 2 (Slave)")
    ax1.set_ylabel("Напряжение (В)")
    ax1.set_ylim(-0.1, 3.4)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right")
    ax1.set_title("Динамика синхронизации (симуляция Q8.24, K=0 после TSR)")

    ax2.plot(t_list, err_list, color="#6f42c1", lw=1.3, label="Ошибка |Точка 1 - Точка 2| (Отсчет)")
    ax2.axhline(64, color="#198754", ls=":", lw=1.2, label="Порог 64 Отсчет")
    ax2.set_ylabel("Ошибка (Отсчет, из 4096)")
    ax2.set_xlabel("Модельное время (ед., шаг h = 0.005)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right")

    # Подсветка фаз
    colors = {0: "#fff3cd", 2: "#ffe5d0", 3: "#d1e7dd"}
    ax1.axvspan(0, win_size * 0.005, color=colors[0], alpha=0.45)
    ax2.axvspan(0, win_size * 0.005, color=colors[0], alpha=0.45)
    ax1.axvspan(win_size * 0.005, (win_size + catchup_steps) * 0.005, color=colors[2], alpha=0.45)
    ax2.axvspan(win_size * 0.005, (win_size + catchup_steps) * 0.005, color=colors[2], alpha=0.45)
    ax1.axvspan((win_size + catchup_steps) * 0.005, t_list[-1], color=colors[3], alpha=0.25)
    ax2.axvspan((win_size + catchup_steps) * 0.005, t_list[-1], color=colors[3], alpha=0.25)

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    run_and_plot()

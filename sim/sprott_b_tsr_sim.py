#!/usr/bin/env python3
"""
Эталонная модель для аппаратной реализации быстрой временно-обратимой
синхронизации (TSR) системы Sprott Case B методом CD (h = 0.005, tau = 0.0025).

Сравнивает float64 и битово-точную арифметику Q8.24 (эмулирующую Verilog),
проверяет строгую обратимость, подбирает NORM_SHIFT и TSR_ITERS для 12-битного
тракта ЦАП-АЦП-ЦАП, а также генерирует эталонные векторы для тестбенча.
"""

import os
import math
import numpy as np

# Константы Q8.24
FRAC_BITS = 24
SCALE = 1 << FRAC_BITS  # 16777216

ONE_Q24 = 1 * SCALE               # 16777216
TAU_Q24 = round(0.0025 * SCALE)   # 41943
INV_FWD_Q24 = round((1.0 / (1.0 + 0.0025)) * SCALE)  # 16735378
INV_BWD_Q24 = round((1.0 / (1.0 - 0.0025)) * SCALE)  # 16819264


def to_q24(val: float) -> int:
    return int(round(val * SCALE))


def from_q24(val: int) -> float:
    return float(val) / SCALE


def mul_q24(a: int, b: int) -> int:
    """Арифметическое умножение Q8.24 x Q8.24 -> Q8.24 (как в Verilog: (a*b) >>> 24)."""
    return (a * b) >> FRAC_BITS


def cd_step_float(x, y, z, um, direction=0, sync_en=False, K=2.5, channel=1):
    tau = 0.0025 if direction == 0 else -0.0025
    inv_denom = 1.0 / (1.0 + tau)

    us = [x, y, z][channel]
    if sync_en:
        e = um - us
        c_val = K * e if direction == 0 else -K * e
    else:
        c_val = 0.0

    cx = c_val if channel == 0 else 0.0
    cy = c_val if channel == 1 else 0.0
    cz = c_val if channel == 2 else 0.0

    # Подшаг 1
    x_h = x + tau * (y * z + cx)
    y_h = y + tau * (x_h - y + cy)
    z_h = z + tau * (1.0 - x_h * y_h + cz)

    # Подшаг 2
    z_n = z_h + tau * (1.0 - x_h * y_h + cz)
    y_n = (y_h + tau * (x_h + cy)) * inv_denom
    x_n = x_h + tau * (y_n * z_n + cx)

    return x_n, y_n, z_n


def cd_step_q24(x: int, y: int, z: int, um: int, direction: int = 0,
                sync_en: bool = False, K_q24: int = to_q24(2.5), channel: int = 1):
    """Битово-точная копия 10-тактового Verilog-модуля cd_sprott_b_step."""
    tau_s = TAU_Q24 if direction == 0 else -TAU_Q24
    inv_s = INV_FWD_Q24 if direction == 0 else INV_BWD_Q24

    us = (x, y, z)[channel]
    if sync_en:
        e = um - us
        ke = mul_q24(K_q24, e)
        c_val = ke if direction == 0 else -ke
    else:
        c_val = 0

    cx = c_val if channel == 0 else 0
    cy = c_val if channel == 1 else 0
    cz = c_val if channel == 2 else 0

    # ST_YZ0, ST_XH
    p1 = mul_q24(y, z)
    dx0 = p1 + cx
    p2 = mul_q24(tau_s, dx0)
    x_h = x + p2
    dy0 = x_h - y + cy

    # ST_YH
    p3 = mul_q24(tau_s, dy0)
    y_h = y + p3

    # ST_XYH
    p4 = mul_q24(x_h, y_h)
    dz = ONE_Q24 - p4 + cz

    # ST_ZN
    p5 = mul_q24(tau_s, dz)
    z_h = z + p5
    z_n = z_h + p5

    # ST_YN1, ST_YN2
    p6 = mul_q24(tau_s, x_h + cy)
    y_num = y_h + p6
    y_n = mul_q24(y_num, inv_s)

    # ST_YZN, ST_XN
    p7 = mul_q24(y_n, z_n)
    dx1 = p7 + cx
    p8 = mul_q24(tau_s, dx1)
    x_n = x_h + p8

    return x_n, y_n, z_n


def norm_q24_to_u12(u_q24: int, norm_shift: int = 16) -> int:
    shifted = u_q24 >> norm_shift
    if shifted < -2048:
        return 0
    elif shifted > 2047:
        return 4095
    return shifted + 2048


def denorm_u12_to_q24(u12: int, norm_shift: int = 16) -> int:
    return (u12 - 2048) << norm_shift


def main():
    print("=== 1. Проверка границ аттрактора Sprott Case B ===")
    x, y, z = 0.1, 0.1, 0.1
    xs, ys, zs = [], [], []
    for i in range(20000):
        x, y, z = cd_step_float(x, y, z, 0.0, 0, False)
        if i >= 2000:
            xs.append(x)
            ys.append(y)
            zs.append(z)
    print(f"X: [{min(xs):.3f}, {max(xs):.3f}]")
    print(f"Y: [{min(ys):.3f}, {max(ys):.3f}]")
    print(f"Z: [{min(zs):.3f}, {max(zs):.3f}]")
    max_abs_y = max(abs(min(ys)), abs(max(ys)))
    print(f"Max |Y| = {max_abs_y:.3f}")
    # При NORM_SHIFT = 16: 2048 * 2^16 / 2^24 = 8.0 -> диапазон [-8.0, +8.0)
    # При NORM_SHIFT = 15: 2048 * 2^15 / 2^24 = 4.0 -> диапазон [-4.0, +4.0)
    norm_shift = 15 if max_abs_y < 3.9 else 16
    full_scale = 4.0 if norm_shift == 15 else 8.0
    print(f"Выбран NORM_SHIFT = {norm_shift} (полная шкала ЦАП/АЦП [-{full_scale}, +{full_scale}))")

    print("\n=== 2. Проверка строгой обратимости (Q8.24, 400 шагов) ===")
    xq, yq, zq = to_q24(0.1), to_q24(0.1), to_q24(0.1)
    for _ in range(1000):  # прогрев на аттрактор
        xq, yq, zq = cd_step_q24(xq, yq, zq, 0, 0, False)
    x0, y0, z0 = xq, yq, zq

    for _ in range(400):
        xq, yq, zq = cd_step_q24(xq, yq, zq, 0, 0, False)
    for _ in range(400):
        xq, yq, zq = cd_step_q24(xq, yq, zq, 0, 1, False)

    err_rev = math.sqrt((from_q24(xq - x0))**2 + (from_q24(yq - y0))**2 + (from_q24(zq - z0))**2)
    print(f"Ошибка обратимости за 400+400 шагов (Q8.24): {err_rev:.3e} "
          f"(dx={xq-x0} LSB, dy={yq-y0} LSB, dz={zq-z0} LSB)")

    print("\n=== 3. Симуляция 12-битного тракта + TSR + Catch-Up + FREE_RUN (Канал Y, K=2.5) ===")
    N = 400  # WT = 2.0 с при h = 0.005 с
    K_q24 = to_q24(2.5)
    CHANNEL = 1  # Y

    for iters in [20, 40, 80, 120]:
        for noise_lsb in [0, 2]:
            rng = np.random.default_rng(42)
            # Master прогретый
            mx, my, mz = to_q24(0.1), to_q24(0.1), to_q24(0.1)
            for _ in range(1000):
                mx, my, mz = cd_step_q24(mx, my, mz, 0, 0, False)

            # Slave рассинхронизирован
            sx, sy, sz = to_q24(-1.5), to_q24(1.5), to_q24(0.5)

            # 1) RECORD: N отсчетов через ЦАП -> АЦП
            win_u12 = []
            m_hist = []
            for _ in range(N):
                mx, my, mz = cd_step_q24(mx, my, mz, 0, 0, False)
                u12 = norm_q24_to_u12(my, norm_shift)
                if noise_lsb > 0:
                    u12 = int(np.clip(u12 + round(rng.normal(0, noise_lsb)), 0, 4095))
                win_u12.append(u12)
                m_hist.append((mx, my, mz))
                # Slave тоже крутится вхолостую во время записи
                sx, sy, sz = cd_step_q24(sx, sy, sz, 0, 0, False)

            # 2) TSR: Forward + Backward x iters + финальный Forward
            for _ in range(iters):
                for i in range(N - 1):
                    um_q = denorm_u12_to_q24(win_u12[i], norm_shift)
                    sx, sy, sz = cd_step_q24(sx, sy, sz, um_q, 0, True, K_q24, CHANNEL)
                for i in range(N - 1, 0, -1):
                    um_q = denorm_u12_to_q24(win_u12[i], norm_shift)
                    sx, sy, sz = cd_step_q24(sx, sy, sz, um_q, 1, True, K_q24, CHANNEL)
            # Финальный Forward
            for i in range(N - 1):
                um_q = denorm_u12_to_q24(win_u12[i], norm_shift)
                sx, sy, sz = cd_step_q24(sx, sy, sz, um_q, 0, True, K_q24, CHANNEL)

            # Ошибка сразу после TSR (в точке N-1)
            mx_end, my_end, mz_end = m_hist[-1]
            err_after_tsr = math.sqrt(
                from_q24(sx - mx_end)**2 + from_q24(sy - my_end)**2 + from_q24(sz - mz_end)**2
            )

            # 3) CATCH-UP: пусть TSR занял ~130 отсчетов Ts (для 100 итераций)
            catchup_steps = max(1, int(iters * 1.3))
            for _ in range(catchup_steps):
                mx, my, mz = cd_step_q24(mx, my, mz, 0, 0, False)
                sx, sy, sz = cd_step_q24(sx, sy, sz, 0, 0, False)

            err_after_cu = math.sqrt(
                from_q24(sx - mx)**2 + from_q24(sy - my)**2 + from_q24(sz - mz)**2
            )

            # 4) FREE_RUN (K=0): проверяем, сколько шагов ошибка < 0.1
            hold_steps = 0
            for step in range(2000):  # до 0.4 сек реального времени (10 сек модельного)
                mx, my, mz = cd_step_q24(mx, my, mz, 0, 0, False)
                sx, sy, sz = cd_step_q24(sx, sy, sz, 0, 0, False)
                err_f = math.sqrt(
                    from_q24(sx - mx)**2 + from_q24(sy - my)**2 + from_q24(sz - mz)**2
                )
                if err_f < 0.1 and hold_steps == step:
                    hold_steps += 1
            print(f"iters={iters:3d}, noise={noise_lsb} LSB | "
                  f"err_TSR={err_after_tsr:.4e} | err_CU={err_after_cu:.4e} | "
                  f"удержание <0.1: {hold_steps} шагов ({hold_steps/5000.0:.3f} с реального времени)")

    print("\n=== 4. Генерация эталонных векторов для tb_cd_sprott_b.v ===")
    os.makedirs("tb", exist_ok=True)
    xq, yq, zq = to_q24(0.5), to_q24(-0.3), to_q24(0.8)
    with open("tb/golden_cd.hex", "w") as f:
        # 20 шагов Forward (sync=1), затем 20 шагов Backward (sync=0)
        for i in range(40):
            direction = 0 if i < 20 else 1
            sync_en = 1 if i < 20 else 0
            um = to_q24(math.sin(i * 0.1))
            nx, ny, nz = cd_step_q24(xq, yq, zq, um, direction, bool(sync_en), K_q24, CHANNEL)
            # Формат строки hex: dir sync x y z um nx ny nz (в 32-bit unsigned hex)
            vals = [direction, sync_en] + [v & 0xFFFFFFFF for v in (xq, yq, zq, um, nx, ny, nz)]
            f.write(f"{vals[0]:01x} {vals[1]:01x} " + " ".join(f"{v:08x}" for v in vals[2:]) + "\n")
            xq, yq, zq = nx, ny, nz
    print("Сохранено 40 векторов в tb/golden_cd.hex")


if __name__ == "__main__":
    main()

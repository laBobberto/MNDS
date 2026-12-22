#!/usr/bin/env python3
"""Render a large, crisp black-and-white GOST-style electrical schematic (E3) without legend/table."""
import matplotlib.pyplot as plt
import matplotlib.patches as patches

plt.rcParams["font.family"] = "sans-serif"
plt.rcParams["font.sans-serif"] = ["DejaVu Sans", "Liberation Sans"]
plt.rcParams["svg.fonttype"] = "none"  # сохранять текст как редактируемый, а не в кривых

fig, ax = plt.subplots(figsize=(18.0, 8.8), dpi=300)
fig.patch.set_facecolor("#ffffff")
ax.set_facecolor("#ffffff")
ax.set_xlim(-2.6, 36.6)
ax.set_ylim(-2.4, 11.8)
ax.axis("off")

BLACK = "#000000"
GRAY = "#333333"


def ic_box(x, y, w, h, ref, title, subtitle1="", subtitle2=""):
    """Draw a large GOST-style rectangular IC/module symbol."""
    rect = patches.Rectangle((x, y), w, h, facecolor="#ffffff", edgecolor=BLACK, linewidth=2.0, zorder=2)
    ax.add_patch(rect)
    ax.text(x, y + h + 0.22, ref, ha="left", va="bottom", fontsize=12.0, fontweight="bold", color=BLACK, zorder=4)
    ax.text(x + w / 2, y + h - 0.30, title, ha="center", va="top", fontsize=11.5, fontweight="bold", color=BLACK, zorder=4)
    if subtitle1:
        ax.text(x + w / 2, y + h - 0.78, subtitle1, ha="center", va="top", fontsize=9.2, fontweight="bold", color=GRAY, zorder=4)
    if subtitle2:
        ax.text(x + w / 2, y + h - 1.18, subtitle2, ha="center", va="top", fontsize=8.4, color=GRAY, zorder=4)


def pin_left(x_box, y, pin_num, name):
    """Pin stub on the left edge of an IC."""
    ax.plot([x_box - 0.7, x_box], [y, y], color=BLACK, lw=1.3, zorder=3)
    if pin_num:
        ax.text(x_box - 0.16, y + 0.10, str(pin_num), ha="right", va="bottom", fontsize=9.2, fontweight="bold", color=BLACK, zorder=4)
    ax.text(x_box + 0.16, y, name, ha="left", va="center", fontsize=9.5, family="monospace", fontweight="bold", color=BLACK, zorder=4)


def pin_right(x_box, w, y, pin_num, name):
    """Pin stub on the right edge of an IC."""
    xr = x_box + w
    ax.plot([xr, xr + 0.7], [y, y], color=BLACK, lw=1.3, zorder=3)
    if pin_num:
        ax.text(xr + 0.16, y + 0.10, str(pin_num), ha="left", va="bottom", fontsize=9.2, fontweight="bold", color=BLACK, zorder=4)
    ax.text(xr - 0.16, y, name, ha="right", va="center", fontsize=9.5, family="monospace", fontweight="bold", color=BLACK, zorder=4)


def gnd_symbol(x, y):
    """Standard 3-bar GND symbol."""
    ax.plot([x, x], [y, y - 0.32], color=BLACK, lw=1.3, zorder=3)
    ax.plot([x - 0.35, x + 0.35], [y - 0.32, y - 0.32], color=BLACK, lw=1.8, zorder=3)
    ax.plot([x - 0.22, x + 0.22], [y - 0.46, y - 0.46], color=BLACK, lw=1.5, zorder=3)
    ax.plot([x - 0.10, x + 0.10], [y - 0.60, y - 0.60], color=BLACK, lw=1.2, zorder=3)


def vcc_symbol(x, y, label="+3,3 В"):
    """Standard power rail T-symbol."""
    ax.plot([x, x], [y, y + 0.32], color=BLACK, lw=1.3, zorder=3)
    ax.plot([x - 0.28, x + 0.28], [y + 0.32, y + 0.32], color=BLACK, lw=1.8, zorder=3)
    ax.text(x, y + 0.42, label, ha="center", va="bottom", fontsize=9.0, fontweight="bold", color=BLACK, zorder=4)


def wire(pts, lw=1.3):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=BLACK, lw=lw, zorder=2)


def dot(x, y):
    ax.scatter([x], [y], color=BLACK, s=26, zorder=5)


# ==================== 1. ШИНЫ ПИТАНИЯ +3,3 В И GND ====================
wire([(0.3, 10.6), (33.4, 10.6)], lw=1.7)
ax.text(0.3, 10.82, "+3,3 В (общая шина питания)", ha="left", va="bottom", fontsize=10.5, fontweight="bold", color=BLACK)

wire([(0.3, -1.4), (33.4, -1.4)], lw=1.9)
ax.text(33.4, -1.18, "GND (общая земля)", ha="right", va="bottom", fontsize=10.5, fontweight="bold", color=BLACK)
gnd_symbol(16.6, -1.4)

# ==================== 2. DD1: ПЛИС 1 (Master) ====================
ic_box(1.1, 0.3, 4.7, 9.1, "DD1", "Tang Nano 9K", "ПЛИС 1 (Master)", "GW1NR-LV9QN88P, 27 МГц")
pin_left(1.1, 7.9, "17", "oUART_TX")
pin_left(1.1, 7.0, "18", "iUART_RX")
pin_left(1.1, 5.4, "", "3V3")
pin_left(1.1, 1.3, "", "GND")

pin_right(1.1, 4.7, 7.5, "39", "oDIN")
pin_right(1.1, 4.7, 6.4, "25", "oSCLK")
pin_right(1.1, 4.7, 5.3, "38", "oSYNC")
pin_right(1.1, 4.7, 1.9, "28", "oSYNC_TICK")

# USB-C ПК UART1
wire([(0.4, 7.9), (-0.4, 7.9)])
wire([(0.4, 7.0), (-0.4, 7.0)])
ax.text(-0.55, 7.45, "ПК (USB-C)\nUART1\n115200 бод", ha="right", va="center", fontsize=8.8, fontweight="bold", color=GRAY)

# +3V3 и GND для DD1
wire([(0.4, 5.4), (0.3, 5.4), (0.3, 10.6)])
dot(0.3, 10.6)
wire([(0.4, 1.3), (0.3, 1.3), (0.3, -1.4)])
dot(0.3, -1.4)

# ==================== 3. DA1: ЦАП 1 (DAC121S101) ====================
ic_box(7.8, 3.0, 3.8, 6.2, "DA1", "DAC121S101", "ЦАП 1 (12 бит, SPI)", "Выход ведущей системы")
pin_left(7.8, 7.5, "4", "DIN")
pin_left(7.8, 6.4, "5", "SCLK")
pin_left(7.8, 5.3, "6", "SYNC#")
pin_left(7.8, 4.1, "3", "VA")
pin_left(7.8, 3.3, "2", "GND")
pin_right(7.8, 3.8, 5.6, "1", "VOUT")

# Соединения DD1 -> DA1 (SPI ЦАП 1)
wire([(6.5, 7.5), (7.1, 7.5)])
wire([(6.5, 6.4), (7.1, 6.4)])
wire([(6.5, 5.3), (7.1, 5.3)])
ax.text(6.8, 8.05, "SPI (ЦАП 1)", ha="center", va="bottom", fontsize=8.8, fontweight="bold", color=GRAY)

# Питание и земля DA1
vcc_symbol(6.8, 4.1)
wire([(6.8, 4.1), (7.1, 4.1)])
wire([(7.1, 3.3), (6.6, 3.3), (6.6, -1.4)])
dot(6.6, -1.4)

# ==================== 4. DA2: АЦП (MCP3201 / CJMCU-3021) ====================
ic_box(15.2, 2.5, 4.3, 6.7, "DA2", "MCP3201", "АЦП (12 бит, SPI)", "Модуль CJMCU-3021")
pin_left(15.2, 7.3, "8", "VDD (VCC)")
pin_left(15.2, 6.4, "1", "VREF (REF)")
pin_left(15.2, 5.6, "2", "IN+")
pin_left(15.2, 4.2, "3", "IN-")
pin_left(15.2, 3.2, "4", "VSS (GND)")

pin_right(15.2, 4.3, 6.9, "5", "CS#")
pin_right(15.2, 4.3, 5.8, "6", "DOUT")
pin_right(15.2, 4.3, 4.7, "7", "CLK")

# Аналоговый канал DA1.1 (VOUT) -> DA2.2 (IN+)
wire([(12.3, 5.6), (14.5, 5.6)])
ax.text(13.05, 5.82, "Аналоговый\nсигнал\n(X / Y / Z)", ha="center", va="bottom", fontsize=8.2, fontweight="bold", color=BLACK,
        bbox=dict(boxstyle="square,pad=0.12", facecolor="#ffffff", edgecolor="none"))

# Питание и земля DA2
wire([(14.5, 7.3), (14.2, 7.3), (14.2, 10.6)])
dot(14.2, 10.6)
wire([(14.5, 6.4), (14.2, 6.4)])
dot(14.2, 6.4)
wire([(14.5, 4.2), (14.2, 4.2), (14.2, -1.4)])
dot(14.2, -1.4)
wire([(14.5, 3.2), (14.2, 3.2)])
dot(14.2, 3.2)

# ==================== 5. DD2: ПЛИС 2 (Slave + TSR) ====================
ic_box(21.5, 0.3, 4.9, 9.1, "DD2", "Tang Nano 9K", "ПЛИС 2 (Slave + TSR)", "GW1NR-LV9QN88P, 27 МГц")
pin_left(21.5, 6.9, "27", "oADC_CS")
pin_left(21.5, 5.8, "26", "iADC_DOUT")
pin_left(21.5, 4.7, "25", "oADC_SCLK")
pin_left(21.5, 1.9, "28", "iSYNC_TICK")
pin_left(21.5, 1.1, "", "GND")

pin_right(21.5, 4.9, 7.9, "17", "oUART_TX")
pin_right(21.5, 4.9, 7.0, "18", "iUART_RX")
pin_right(21.5, 4.9, 5.6, "39", "oDAC_DIN")
pin_right(21.5, 4.9, 4.5, "37", "oDAC_SCLK")
pin_right(21.5, 4.9, 3.4, "38", "oDAC_SYNC")
pin_right(21.5, 4.9, 1.1, "", "3V3")

# Соединения DA2 -> DD2 (SPI АЦП)
wire([(20.2, 6.9), (20.8, 6.9)])
wire([(20.2, 5.8), (20.8, 5.8)])
wire([(20.2, 4.7), (20.8, 4.7)])
ax.text(20.5, 7.5, "SPI (АЦП)", ha="center", va="bottom", fontsize=8.8, fontweight="bold", color=GRAY)

# Линия тактовой синхронизации выборки DD1.28 -> DD2.28
wire([(6.5, 1.9), (20.8, 1.9)], lw=1.4)
ax.text(17.1, 2.06, "Такт выборки 200 Гц (пин 28 → пин 28)", ha="center", va="bottom", fontsize=8.8, fontweight="bold", color=BLACK,
        bbox=dict(boxstyle="square,pad=0.12", facecolor="#ffffff", edgecolor="none"))

# GND для DD2
wire([(20.8, 1.1), (20.3, 1.1), (20.3, -1.4)])
dot(20.3, -1.4)

# USB-C ПК UART2 и +3V3 для DD2
wire([(27.1, 7.9), (27.8, 7.9)])
wire([(27.1, 7.0), (27.8, 7.0)])
ax.text(27.95, 7.45, "ПК (USB-C)\nUART2\n115200 бод", ha="left", va="center", fontsize=8.8, fontweight="bold", color=GRAY)

vcc_symbol(27.4, 1.1)
wire([(27.1, 1.1), (27.4, 1.1)])

# ==================== 6. DA3: ЦАП 2 (MCP4921) ====================
ic_box(30.2, 1.5, 4.0, 7.5, "DA3", "MCP4921", "ЦАП 2 (12 бит, SPI)", "Выход ведомой системы")
pin_left(30.2, 6.4, "1", "VDD")
pin_left(30.2, 5.6, "4", "SDI")
pin_left(30.2, 4.5, "3", "SCK")
pin_left(30.2, 3.4, "2", "CS#")
pin_left(30.2, 2.5, "6", "VREF")
pin_left(30.2, 1.8, "5, 7", "LDAC#, VSS")

pin_right(30.2, 4.0, 5.0, "8", "VOUT")

# Соединения DD2 -> DA3 (SPI ЦАП 2)
wire([(27.1, 5.6), (29.5, 5.6)])
wire([(27.1, 4.5), (29.5, 4.5)])
wire([(27.1, 3.4), (29.5, 3.4)])
ax.text(28.3, 5.95, "SPI (ЦАП 2)", ha="center", va="bottom", fontsize=8.8, fontweight="bold", color=GRAY)

# Питание и земля DA3
vcc_symbol(29.2, 6.4)
wire([(29.2, 6.4), (29.5, 6.4)])
vcc_symbol(29.2, 2.5)
wire([(29.2, 2.5), (29.5, 2.5)])
wire([(29.5, 1.8), (28.7, 1.8), (28.7, -1.4)])
dot(28.7, -1.4)

# Выход DA3.8 (VOUT)
wire([(34.9, 5.0), (36.1, 5.0)])
ax.text(35.5, 5.25, "Выход\nведомой\nсистемы", ha="center", va="bottom", fontsize=8.8, fontweight="bold", color=BLACK)

plt.tight_layout(pad=0.25)
plt.savefig("docs/tsr_circuit_e3.png", dpi=300, bbox_inches="tight", facecolor="#ffffff")
plt.savefig("docs/tsr_circuit_e3.pdf", bbox_inches="tight", facecolor="#ffffff")
plt.savefig("docs/tsr_circuit_e3.svg", bbox_inches="tight", facecolor="#ffffff")
print("Saved docs/tsr_circuit_e3.{png,pdf,svg}")

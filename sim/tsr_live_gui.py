#!/usr/bin/env python3
"""
Динамический GUI-осциллограф (PyQt5 + Matplotlib) для стенда TSR (Sprott Case B):
  ПЛИС 1 (Master, UART M=XXXX YYYY ZZZZ) -> ЦАП 1 -> АЦП ->
  ПЛИС 2 (Slave+TSR, UART P=X C=X A=XXX D=XXX E=XXX S=XXXX YYYY ZZZZ) -> ЦАП 2

Светлый интерфейс с боковой панелью управления слева и 3 вкладками графиков:
  1. Сигналы X, Y, Z и ошибки (общая легенда Master / Slave + ошибка канала и RMSE)
  2. Фазовые портреты (3 проекции Master, 3 проекции Slave, без стирания)
  3. Зависимость (Slave от Master по X, Y, Z)
"""

import csv
import glob
import math
import os
import re
import sys
import threading
import time
from collections import deque
from datetime import datetime

import serial
import matplotlib as mpl
mpl.use("Qt5Agg")
mpl.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans", "Noto Sans", "Liberation Sans"],
    "font.size": 10.5,
    "axes.labelsize": 11.5,
    "axes.titlesize": 12.5,
    "xtick.labelsize": 10,
    "ytick.labelsize": 10,
    "legend.fontsize": 10,
    "axes.linewidth": 1.0,
    "xtick.direction": "in",
    "ytick.direction": "in",
    "xtick.major.size": 4.0,
    "ytick.major.size": 4.0,
    "grid.linestyle": ":",
    "grid.alpha": 0.65,
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
})
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt5 import QtCore, QtWidgets


PHASE_NAMES = {
    0: "0: Запись окна",
    1: "1: Синхронизация",
    2: "2: Догон времени",
    3: "3: Свободное моделирование",
}

CH_NAMES = {0: "X", 1: "Y", 2: "Z"}

PHASE_COLORS = {
    0: "#fff3cd",
    1: "#cfe2ff",
    2: "#ffe5d0",
    3: "#d1e7dd",
}

RE_M = re.compile(r"^M=([0-9A-Fa-f]{4})\s+([0-9A-Fa-f]{4})\s+([0-9A-Fa-f]{4})$")
RE_S = re.compile(
    r"^P=([0-3])\s+C=([0-2])\s+A=([0-9A-Fa-f]{3})\s+D=([0-9A-Fa-f]{3})\s+E=([0-9A-Fa-f]{3})"
    r"\s+S=([0-9A-Fa-f]{4})\s+([0-9A-Fa-f]{4})\s+([0-9A-Fa-f]{4})$"
)

APP_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #f1f3f5;
    color: #1a1d20;
    font-family: "DejaVu Sans", "Noto Sans", sans-serif;
}
QLabel {
    color: #1a1d20;
    font-size: 13px;
    background-color: transparent;
}
QComboBox {
    background-color: #ffffff;
    color: #1a1d20;
    border: 1px solid #ced4da;
    border-radius: 3px;
    padding: 7px 10px;
    min-height: 22px;
    font-size: 13px;
    font-weight: 600;
}
QComboBox:hover {
    border-color: #868e96;
}
QPushButton {
    background-color: #ffffff;
    color: #1a1d20;
    border: 1px solid #ced4da;
    border-radius: 3px;
    padding: 10px 12px;
    font-size: 13.5px;
    font-weight: 700;
    text-align: center;
}
QPushButton:hover {
    background-color: #f8f9fa;
    border-color: #868e96;
}
QPushButton:pressed {
    background-color: #e9ecef;
}
QTabWidget::pane {
    border: 1px solid #ced4da;
    background-color: #ffffff;
    border-radius: 3px;
    top: -1px;
}
QTabBar::tab {
    background-color: #f8f9fa;
    color: #495057;
    border: 1px solid #ced4da;
    border-top-left-radius: 3px;
    border-top-right-radius: 3px;
    padding: 9px 16px;
    margin-right: 4px;
    font-size: 13.5px;
    font-weight: 700;
}
QTabBar::tab:last {
    margin-right: 0px;
}
QTabBar::tab:hover {
    background-color: #e9ecef;
    color: #1a1d20;
}
QTabBar::tab:selected {
    background-color: #ffffff;
    color: #1a1d20;
    border: 1px solid #ced4da;
    border-bottom: 1px solid #ffffff;
}
"""


def style_light_ax(ax):
    ax.set_facecolor("#ffffff")
    ax.tick_params(colors="#343a40", labelsize=9, direction="in", length=3.5)
    ax.xaxis.label.set_color("#212529")
    ax.yaxis.label.set_color("#212529")
    ax.title.set_color("#212529")
    for sp in ax.spines.values():
        sp.set_color("#adb5bd")
        sp.set_linewidth(0.9)
    ax.grid(True, color="#ced4da", linestyle=":", alpha=0.7)


def hex4_to_float(h: str) -> float:
    v = int(h, 16)
    if v >= 0x8000:
        v -= 0x10000
    return v / 4096.0


def detect_ports():
    """Автопоиск портов ПЛИС 1 (M=...) и ПЛИС 2 (P=... C=... S=...)."""
    ports = sorted(glob.glob("/dev/ttyUSB*"))
    p_master = None
    p_slave = None
    for port in ports:
        try:
            with serial.Serial(port, 115200, timeout=0.08) as s:
                t0 = time.time()
                while time.time() - t0 < 0.18:
                    raw = s.readline().decode("ascii", errors="ignore").strip()
                    if not raw:
                        continue
                    if RE_M.match(raw):
                        p_master = port
                        break
                    if RE_S.match(raw):
                        p_slave = port
                        break
        except Exception:
            pass
    return ports, p_master, p_slave


class TSRLiveWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("TSR")
        self.resize(1340, 860)
        self.setStyleSheet(APP_STYLESHEET)

        self.lock = threading.Lock()
        self.paused = False
        self.dirty_main = False
        self.dirty_phase = False
        self.dirty_xy = False
        self.span_tick = 0
        self.last_phase = -1
        self.t_start = time.time()

        self.max_pts = 1000
        self.s_t = deque(maxlen=self.max_pts)
        self.s_a = deque(maxlen=self.max_pts)
        self.s_d = deque(maxlen=self.max_pts)
        self.s_e = deque(maxlen=self.max_pts)
        self.s_rmse = deque(maxlen=self.max_pts)
        self.s_p = deque(maxlen=self.max_pts)
        self.mx_buf = deque(maxlen=self.max_pts)
        self.my_buf = deque(maxlen=self.max_pts)
        self.mz_buf = deque(maxlen=self.max_pts)
        self.sx_buf = deque(maxlen=self.max_pts)
        self.sy_buf = deque(maxlen=self.max_pts)
        self.sz_buf = deque(maxlen=self.max_pts)

        # Нестираемая история для фазовых портретов и вкладки "Зависимость"
        self.ph_mx, self.ph_my, self.ph_mz = [], [], []
        self.ph_sx, self.ph_sy, self.ph_sz = [], [], []

        self.m_xyz = (0.0, 0.0, 0.0)
        self.s_xyz = (0.0, 0.0, 0.0)
        self.has_m = False
        self.cur_ch = 1

        self.hist_s = []  # (t, p, ch, a_lsb, d_lsb, e_unit, rmse, xm, ym, zm, xs, ys, zs)
        self.is_recording = False
        self.rec_rows = []

        self.ser_m = None
        self.ser_s = None
        self.stop_threads = threading.Event()

        self._build_ui()
        self._auto_connect()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._update_plot)
        self.timer.start(33)

    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main_hbox = QtWidgets.QHBoxLayout(central)
        main_hbox.setContentsMargins(10, 10, 10, 10)
        main_hbox.setSpacing(10)

        # --- Левая панель управления ---
        sidebar = QtWidgets.QFrame()
        sidebar.setObjectName("sidebar")
        sidebar.setFixedWidth(265)
        sidebar.setStyleSheet(
            "#sidebar { background-color: #ffffff; border: 1px solid #ced4da; border-radius: 3px; }"
        )
        sb_layout = QtWidgets.QVBoxLayout(sidebar)
        sb_layout.setContentsMargins(14, 14, 14, 14)
        sb_layout.setSpacing(8)
        main_hbox.addWidget(sidebar)

        def section_lbl(txt):
            lbl = QtWidgets.QLabel(txt)
            lbl.setStyleSheet(
                "background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; "
                "border-radius: 3px; padding: 4px 8px; font-weight: 700; font-size: 11px; "
                "letter-spacing: 0.5px; margin-top: 6px;"
            )
            return lbl

        sb_layout.addWidget(section_lbl("ПОДКЛЮЧЕНИЕ ПЛИС"))
        sb_layout.addWidget(QtWidgets.QLabel("ПЛИС 1 (Master):"))
        self.cb_m = QtWidgets.QComboBox()
        sb_layout.addWidget(self.cb_m)

        sb_layout.addWidget(QtWidgets.QLabel("ПЛИС 2 (Slave + TSR):"))
        self.cb_s = QtWidgets.QComboBox()
        sb_layout.addWidget(self.cb_s)

        btn_reconn = QtWidgets.QPushButton("Переподключить порты")
        btn_reconn.setToolTip("Заново найти ПЛИС 1 и ПЛИС 2 на USB-портах")
        btn_reconn.clicked.connect(self._auto_connect)
        sb_layout.addWidget(btn_reconn)

        sb_layout.addWidget(section_lbl("СИНХРОНИЗАЦИЯ TSR"))
        sb_layout.addWidget(QtWidgets.QLabel("Канал связи (АЦП):"))
        self.cb_ch = QtWidgets.QComboBox()
        self.cb_ch.addItems(["Канал X", "Канал Y", "Канал Z"])
        self.cb_ch.setCurrentIndex(1)
        self.cb_ch.setToolTip("Переключить передаваемый канал на обеих ПЛИС и запустить TSR")
        self.cb_ch.currentIndexChanged.connect(self._change_channel)
        sb_layout.addWidget(self.cb_ch)

        self.btn_sync = QtWidgets.QPushButton("Запустить TSR ('s')")
        self.btn_sync.setToolTip("Записать окно 2.0 с и выполнить TSR-синхронизацию")
        self.btn_sync.setStyleSheet(
            "QPushButton { background-color: #e8f5e9; color: #0f5132; border: 1px solid #198754; "
            "border-radius: 3px; font-size: 13.5px; font-weight: 700; padding: 10px 12px; }"
            "QPushButton:hover { background-color: #d1e7dd; }"
        )
        self.btn_sync.clicked.connect(self._send_sync)
        sb_layout.addWidget(self.btn_sync)

        self.free_hold = False
        self.btn_k = QtWidgets.QPushButton("После TSR: K = 0")
        self.btn_k.setToolTip("Переключить связь после TSR: K = 0 или заданное K")
        self.btn_k.setCheckable(True)
        self.btn_k.clicked.connect(self._toggle_k)
        sb_layout.addWidget(self.btn_k)

        k_row = QtWidgets.QHBoxLayout()
        k_row.setSpacing(6)
        self.spin_k = QtWidgets.QDoubleSpinBox()
        self.spin_k.setRange(0.0, 63.75)
        self.spin_k.setSingleStep(0.25)
        self.spin_k.setDecimals(2)
        self.spin_k.setValue(15.0)
        self.spin_k.setPrefix("K = ")
        self.spin_k.setToolTip("Коэффициент связи K (0.00 .. 63.75, шаг 0.25)")
        self.spin_k.setStyleSheet(
            "QDoubleSpinBox { background-color: #ffffff; color: #1a1d20; border: 1px solid #ced4da; "
            "border-radius: 3px; padding: 6px 8px; font-size: 13px; font-weight: 700; }"
        )
        k_row.addWidget(self.spin_k, stretch=1)

        btn_set_k = QtWidgets.QPushButton("Задать")
        btn_set_k.setToolTip("Отправить выбранное значение K в ПЛИС 2")
        btn_set_k.clicked.connect(self._apply_k)
        k_row.addWidget(btn_set_k)
        sb_layout.addLayout(k_row)

        self.auto_tsr = False
        self.btn_auto = QtWidgets.QPushButton("Авто-TSR: ВЫКЛ")
        self.auto_tsr_tip = "Автоматически перезапускать TSR при росте ошибки > 80 отсчётов"
        self.btn_auto.setToolTip(self.auto_tsr_tip)
        self.btn_auto.setCheckable(True)
        self.btn_auto.clicked.connect(self._toggle_auto_tsr)
        sb_layout.addWidget(self.btn_auto)

        sb_layout.addWidget(section_lbl("ГРАФИК"))
        self.btn_rec = QtWidgets.QPushButton("Запись графика")
        self.btn_rec.setCheckable(True)
        self.btn_rec.setToolTip("Нажмите для начала записи; при отжатии сохранится график текущей вкладки (PNG, 300 DPI)")
        self.btn_rec.clicked.connect(self._toggle_record)
        sb_layout.addWidget(self.btn_rec)

        self.btn_pause = QtWidgets.QPushButton("Пауза")
        self.btn_pause.clicked.connect(self._toggle_pause)
        sb_layout.addWidget(self.btn_pause)

        btn_clear = QtWidgets.QPushButton("Очистить графики")
        btn_clear.clicked.connect(self._clear_data)
        sb_layout.addWidget(btn_clear)

        sb_layout.addWidget(section_lbl("ЦВЕТА ФАЗ НА ГРАФИКЕ"))
        phase_legend = [
            ("#fff3cd", "#856404", "0: Запись окна (2.0 с)"),
            ("#cfe2ff", "#084298", "1: Синхронизация (TSR)"),
            ("#ffe5d0", "#984c0c", "2: Догон времени"),
            ("#d1e7dd", "#0f5132", "3: Свободное моделирование"),
        ]
        for bg, fg, ptxt in phase_legend:
            pl = QtWidgets.QLabel(ptxt)
            pl.setStyleSheet(
                f"background-color: {bg}; color: {fg}; border: 1px solid #ced4da; "
                "border-radius: 3px; padding: 4px 8px; font-size: 12px; font-weight: 600;"
            )
            sb_layout.addWidget(pl)

        sb_layout.addStretch()

        # --- Правая область (Статус + Вкладки) ---
        right_vbox = QtWidgets.QVBoxLayout()
        right_vbox.setSpacing(8)
        main_hbox.addLayout(right_vbox, stretch=1)

        stat_frame = QtWidgets.QFrame()
        stat_frame.setObjectName("stat_frame")
        stat_frame.setStyleSheet(
            "#stat_frame { background-color: #ffffff; border: 1px solid #ced4da; border-radius: 3px; }"
        )
        stat_v = QtWidgets.QVBoxLayout(stat_frame)
        stat_v.setContentsMargins(12, 8, 12, 8)
        stat_v.setSpacing(6)
        right_vbox.addWidget(stat_frame)

        stat1 = QtWidgets.QHBoxLayout()
        stat1.setSpacing(8)
        stat_v.addLayout(stat1)
        self.lbl_phase = QtWidgets.QLabel("Фаза: —")
        self.lbl_phase.setStyleSheet(
            "font-weight: 700; font-size: 13.5px; color: #084298; background-color: #cfe2ff; "
            "border: 1px solid #ced4da; padding: 5px 10px; border-radius: 3px;"
        )
        stat1.addWidget(self.lbl_phase)
        self.lbl_vals = QtWidgets.QLabel("АЦП (A): —   |   ЦАП 2 (D): —   |   Ошибка: —   |   RMSE: —")
        self.lbl_vals.setStyleSheet(
            "font-size: 13.5px; font-weight: 600; color: #1a1d20; background-color: #f8f9fa; "
            "border: 1px solid #ced4da; border-radius: 3px; padding: 5px 10px;"
        )
        stat1.addWidget(self.lbl_vals, stretch=1)

        stat2 = QtWidgets.QHBoxLayout()
        stat_v.addLayout(stat2)
        self.lbl_xyz = QtWidgets.QLabel("Master (X, Y, Z): —   |   Slave (X, Y, Z): —")
        self.lbl_xyz.setStyleSheet(
            "font-size: 13px; font-weight: 600; color: #1a1d20; background-color: #f8f9fa; "
            "border: 1px solid #ced4da; border-radius: 3px; padding: 4px 10px;"
        )
        stat2.addWidget(self.lbl_xyz, stretch=1)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.setDocumentMode(True)
        self.tabs.tabBar().setExpanding(True)
        self.tabs.tabBar().setUsesScrollButtons(False)
        tb_font = self.tabs.tabBar().font()
        tb_font.setPointSize(11)
        tb_font.setBold(True)
        self.tabs.tabBar().setFont(tb_font)
        right_vbox.addWidget(self.tabs, stretch=1)

        # --- Вкладка 1: Сигналы X, Y, Z и ошибки ---
        tab_main = QtWidgets.QWidget()
        l_main = QtWidgets.QVBoxLayout(tab_main)
        l_main.setContentsMargins(4, 4, 4, 4)
        self.fig_main = Figure(figsize=(10.5, 7.2), dpi=100, facecolor="#ffffff")
        self.ax_x = self.fig_main.add_subplot(411)
        self.ax_y = self.fig_main.add_subplot(412, sharex=self.ax_x)
        self.ax_z = self.fig_main.add_subplot(413, sharex=self.ax_x)
        self.ax_e = self.fig_main.add_subplot(414, sharex=self.ax_x)
        self.fig_main.subplots_adjust(hspace=0.24, left=0.065, right=0.975, top=0.91, bottom=0.07)

        for ax in (self.ax_x, self.ax_y, self.ax_z, self.ax_e):
            style_light_ax(ax)

        self.line_mx, = self.ax_x.plot([], [], color="#0d6efd", lw=1.6, label="Master (ПЛИС 1)")
        self.line_sx, = self.ax_x.plot([], [], color="#dc3545", lw=1.4, ls="--", label="Slave (ПЛИС 2)")
        self.ax_x.set_ylabel("X", fontweight="bold")
        self.ax_x.set_ylim(-6.0, 5.5)

        self.line_my, = self.ax_y.plot([], [], color="#0d6efd", lw=1.6)
        self.line_sy, = self.ax_y.plot([], [], color="#dc3545", lw=1.4, ls="--")
        self.ax_y.set_ylabel("Y", fontweight="bold")
        self.ax_y.set_ylim(-3.8, 3.5)

        self.line_mz, = self.ax_z.plot([], [], color="#0d6efd", lw=1.6)
        self.line_sz, = self.ax_z.plot([], [], color="#dc3545", lw=1.4, ls="--")
        self.ax_z.set_ylabel("Z", fontweight="bold")
        self.ax_z.set_ylim(-5.8, 5.2)

        self.fig_main.legend(
            [self.line_mx, self.line_sx],
            ["Master (ПЛИС 1)", "Slave (ПЛИС 2)"],
            loc="upper center",
            bbox_to_anchor=(0.5, 0.985),
            ncol=2,
            frameon=True,
            facecolor="#ffffff",
            edgecolor="#ced4da",
            fontsize=10,
        )

        self.line_e, = self.ax_e.plot([], [], color="#6f42c1", lw=1.4, label="Ошибка канала |A - D|")
        self.ax_e.axhline(0.125, color="#198754", ls=":", lw=1.2, label="Порог (0.125)")
        self.line_rmse, = self.ax_e.plot([], [], color="#d97706", lw=1.7, label="RMSE")
        self.ax_e.set_yscale("log")
        self.ax_e.set_ylabel("Ошибка (log)", fontweight="bold")
        self.ax_e.set_xlabel("Время (с)")
        self.ax_e.set_ylim(1e-3, 10.0)
        self.ax_e.legend(
            loc="upper right", ncol=3, fontsize=8.5,
            facecolor="#ffffff", edgecolor="#ced4da",
        )

        self.phase_spans = []
        self.canvas_main = FigureCanvas(self.fig_main)
        l_main.addWidget(self.canvas_main)
        self.tabs.addTab(tab_main, "Сигналы X, Y, Z и ошибки")

        # --- Вкладка 2: Фазовые портреты ---
        tab_phase = QtWidgets.QWidget()
        l_phase = QtWidgets.QVBoxLayout(tab_phase)
        l_phase.setContentsMargins(4, 4, 4, 4)
        self.fig_phase = Figure(figsize=(10.5, 7.2), dpi=100, facecolor="#ffffff")
        self.fig_phase.subplots_adjust(hspace=0.30, wspace=0.24, left=0.08, right=0.98, top=0.92, bottom=0.08)

        self.fig_phase.text(0.02, 0.72, "Master", rotation=90, va="center", ha="center",
                            fontsize=13, fontweight="bold", color="#0d6efd")
        self.fig_phase.text(0.02, 0.27, "Slave", rotation=90, va="center", ha="center",
                            fontsize=13, fontweight="bold", color="#dc3545")

        pairs = [
            ("X", "Y", (-6.0, 5.5), (-3.8, 3.5)),
            ("X", "Z", (-6.0, 5.5), (-5.8, 5.2)),
            ("Y", "Z", (-3.8, 3.5), (-5.8, 5.2)),
        ]
        self.ph_lines_m = []
        self.ph_dots_m = []
        self.ph_lines_s = []
        self.ph_dots_s = []

        for idx, (lx, ly, xlim, ylim) in enumerate(pairs):
            axm = self.fig_phase.add_subplot(2, 3, idx + 1)
            style_light_ax(axm)
            lm, = axm.plot([], [], color="#0d6efd", lw=1.0, alpha=0.85)
            dm, = axm.plot([], [], "o", color="#084298", ms=5)
            axm.set_title(f"{lx} — {ly}", fontsize=11, fontweight="bold")
            axm.set_xlabel(lx)
            axm.set_ylabel(ly)
            axm.set_xlim(*xlim)
            axm.set_ylim(*ylim)
            self.ph_lines_m.append(lm)
            self.ph_dots_m.append(dm)

            axs = self.fig_phase.add_subplot(2, 3, idx + 4)
            style_light_ax(axs)
            ls_, = axs.plot([], [], color="#dc3545", lw=1.0, alpha=0.85)
            ds_, = axs.plot([], [], "o", color="#842029", ms=5)
            axs.set_xlabel(lx)
            axs.set_ylabel(ly)
            axs.set_xlim(*xlim)
            axs.set_ylim(*ylim)
            self.ph_lines_s.append(ls_)
            self.ph_dots_s.append(ds_)

        self.canvas_phase = FigureCanvas(self.fig_phase)
        l_phase.addWidget(self.canvas_phase)
        self.tabs.addTab(tab_phase, "Фазовые портреты")

        # --- Вкладка 3: Зависимость ---
        tab_xy = QtWidgets.QWidget()
        l_xy = QtWidgets.QVBoxLayout(tab_xy)
        l_xy.setContentsMargins(4, 4, 4, 4)
        self.fig_xy = Figure(figsize=(10.5, 7.2), dpi=100, facecolor="#ffffff")
        self.fig_xy.subplots_adjust(wspace=0.25, left=0.06, right=0.98, top=0.95, bottom=0.10)

        xy_cfg = [
            ("X", (-6.0, 5.5)),
            ("Y", (-3.8, 3.5)),
            ("Z", (-5.8, 5.2)),
        ]
        self.xy_lines = []
        self.xy_dots = []
        for idx, (cname, lim) in enumerate(xy_cfg):
            axx = self.fig_xy.add_subplot(1, 3, idx + 1)
            style_light_ax(axx)
            axx.plot(lim, lim, color="#198754", ls="--", lw=1.1, alpha=0.8)
            lx_, = axx.plot([], [], color="#6f42c1", lw=1.1, alpha=0.9)
            dx_, = axx.plot([], [], "o", color="#dc3545", ms=5.5)
            axx.set_xlabel(f"Master {cname}")
            axx.set_ylabel(f"Slave {cname}")
            axx.set_xlim(*lim)
            axx.set_ylim(*lim)
            axx.set_aspect("equal", adjustable="box")
            self.xy_lines.append(lx_)
            self.xy_dots.append(dx_)

        self.canvas_xy = FigureCanvas(self.fig_xy)
        l_xy.addWidget(self.canvas_xy)
        self.tabs.addTab(tab_xy, "Зависимость")

    def _close_ports(self):
        self.stop_threads.set()
        for ser in (self.ser_m, self.ser_s):
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
        self.ser_m = None
        self.ser_s = None

    def _auto_connect(self):
        self._close_ports()
        self.stop_threads.clear()

        ports, p_m, p_s = detect_ports()
        self.cb_m.clear()
        self.cb_s.clear()
        self.cb_m.addItems(ports)
        self.cb_s.addItems(ports)
        if p_m:
            self.cb_m.setCurrentText(p_m)
        if p_s:
            self.cb_s.setCurrentText(p_s)

        if p_m:
            try:
                self.ser_m = serial.Serial(p_m, 115200, timeout=0.1)
                threading.Thread(target=self._reader_master, daemon=True).start()
            except Exception as e:
                QtWidgets.QMessageBox.warning(self, "ПЛИС 1", f"Не удалось открыть {p_m}: {e}")

        if p_s:
            try:
                self.ser_s = serial.Serial(p_s, 115200, timeout=0.1)
                threading.Thread(target=self._reader_slave, daemon=True).start()
            except Exception as e:
                QtWidgets.QMessageBox.warning(self, "ПЛИС 2", f"Не удалось открыть {p_s}: {e}")

    def _reader_master(self):
        while not self.stop_threads.is_set() and self.ser_m is not None:
            try:
                raw = self.ser_m.readline().decode("ascii", errors="ignore").strip()
                m = RE_M.match(raw)
                if m and not self.paused:
                    xm = hex4_to_float(m.group(1))
                    ym = hex4_to_float(m.group(2))
                    zm = hex4_to_float(m.group(3))
                    with self.lock:
                        self.m_xyz = (xm, ym, zm)
                        self.has_m = True
            except Exception:
                break

    def _push_slave_sample(self, t, p, c, a, d, e, xs, ys, zs):
        with self.lock:
            self.cur_ch = c
            self.s_xyz = (xs, ys, zs)
            if self.has_m:
                xm, ym, zm = self.m_xyz
                rmse = math.sqrt(((xm - xs) ** 2 + (ym - ys) ** 2 + (zm - zs) ** 2) / 3.0)
            else:
                xm, ym, zm = 0.0, 0.0, 0.0
                rmse = 0.0
            e_unit = e * (8.0 / 4096.0)  # NORM_SHIFT=15: [-4.0, +4.0) <-> [0..4095]
            self.s_t.append(t)
            self.s_a.append(a * 3.3 / 4095.0)
            self.s_d.append(d * 3.3 / 4095.0)
            self.s_e.append(e_unit)
            self.s_rmse.append(rmse)
            self.s_p.append(p)
            self.mx_buf.append(xm)
            self.my_buf.append(ym)
            self.mz_buf.append(zm)
            self.sx_buf.append(xs)
            self.sy_buf.append(ys)
            self.sz_buf.append(zs)

            self.ph_mx.append(xm)
            self.ph_my.append(ym)
            self.ph_mz.append(zm)
            self.ph_sx.append(xs)
            self.ph_sy.append(ys)
            self.ph_sz.append(zs)

            self.hist_s.append((t, p, c, a, d, e_unit, rmse, xm, ym, zm, xs, ys, zs))
            if self.is_recording:
                self.rec_rows.append((t, p, c, a, d, e_unit, rmse, xm, ym, zm, xs, ys, zs))
            self.dirty_main = True
            self.dirty_phase = True
            self.dirty_xy = True

    def _reader_slave(self):
        while not self.stop_threads.is_set() and self.ser_s is not None:
            try:
                raw = self.ser_s.readline().decode("ascii", errors="ignore").strip()
                m = RE_S.match(raw)
                if m and not self.paused:
                    p = int(m.group(1))
                    c = int(m.group(2))
                    a = int(m.group(3), 16)
                    d = int(m.group(4), 16)
                    e = int(m.group(5), 16)
                    xs = hex4_to_float(m.group(6))
                    ys = hex4_to_float(m.group(7))
                    zs = hex4_to_float(m.group(8))
                    t = time.time() - self.t_start
                    self._push_slave_sample(t, p, c, a, d, e, xs, ys, zs)
            except Exception:
                break

    def _change_channel(self, idx: int):
        cmd = [b"x", b"y", b"z"][idx]
        if self.ser_m is not None:
            try:
                self.ser_m.write(cmd)
            except Exception:
                pass
        if self.ser_s is not None:
            try:
                self.ser_s.write(cmd + b"s")
            except Exception as ex:
                QtWidgets.QMessageBox.critical(self, "Ошибка UART", str(ex))

    def _send_sync(self):
        if self.ser_s is None:
            QtWidgets.QMessageBox.critical(self, "Ошибка", "ПЛИС 2 не подключена!")
            return
        try:
            self.ser_s.write(b"s")
        except Exception as ex:
            QtWidgets.QMessageBox.critical(self, "Ошибка UART", str(ex))

    def _send_k_value(self, k_val: float):
        k_byte = max(0, min(255, int(round(k_val * 4.0))))
        k_real = k_byte * 0.25
        self.free_hold = (k_byte > 0)
        self.btn_k.setChecked(self.free_hold)
        if self.free_hold:
            self.btn_k.setText(f"После TSR: K = {k_real:.2f}")
            self.btn_k.setStyleSheet(
                "QPushButton { background-color: #cfe2ff; color: #084298; border: 1px solid #0d6efd; "
                "border-radius: 3px; font-size: 13.5px; font-weight: 700; padding: 10px 12px; }"
            )
            cmd = b"v" + bytes([k_byte])
        else:
            self.btn_k.setText("После TSR: K = 0")
            self.btn_k.setStyleSheet("")
            cmd = b"0"
        if self.ser_s is not None:
            try:
                self.ser_s.write(cmd)
            except Exception as ex:
                QtWidgets.QMessageBox.critical(self, "Ошибка UART", str(ex))

    def _toggle_k(self):
        if self.btn_k.isChecked():
            val = self.spin_k.value()
            if val <= 0.0:
                val = 15.0
                self.spin_k.setValue(val)
            self._send_k_value(val)
        else:
            self._send_k_value(0.0)

    def _apply_k(self):
        self._send_k_value(self.spin_k.value())

    def _toggle_auto_tsr(self):
        self.auto_tsr = self.btn_auto.isChecked()
        if self.auto_tsr:
            self.btn_auto.setText("Авто-TSR: ВКЛ")
            self.btn_auto.setStyleSheet(
                "QPushButton { background-color: #ffe5d0; color: #984c0c; border: 1px solid #fd7e14; "
                "border-radius: 3px; font-size: 13.5px; font-weight: 700; padding: 10px 12px; }"
            )
            cmd = b"e"
        else:
            self.btn_auto.setText("Авто-TSR: ВЫКЛ")
            self.btn_auto.setStyleSheet("")
            cmd = b"d"
        if self.ser_s is not None:
            try:
                self.ser_s.write(cmd)
            except Exception as ex:
                QtWidgets.QMessageBox.critical(self, "Ошибка UART", str(ex))

    def _toggle_pause(self):
        self.paused = not self.paused
        self.btn_pause.setText("Продолжить" if self.paused else "Пауза")

    def _toggle_record(self):
        if self.btn_rec.isChecked():
            with self.lock:
                self.rec_rows.clear()
                self.is_recording = True
            self.btn_rec.setText("● Идёт запись...")
            self.btn_rec.setStyleSheet(
                "QPushButton { background-color: #f8d7da; color: #842029; border: 1px solid #dc3545; "
                "border-radius: 3px; font-size: 13.5px; font-weight: 700; padding: 10px 12px; }"
            )
            return

        with self.lock:
            self.is_recording = False
            rows = list(self.rec_rows)
            self.rec_rows.clear()

        self.btn_rec.setText("Запись графика")
        self.btn_rec.setStyleSheet("")

        if len(rows) < 2:
            QtWidgets.QMessageBox.information(
                self, "Запись графика", "Слишком мало точек для сохранения графика."
            )
            return

        os.makedirs("logs", exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        tab_idx = self.tabs.currentIndex()

        rt = [r[0] for r in rows]
        rp = [r[1] for r in rows]
        re_u = [max(r[5], 1e-3) for r in rows]
        rrmse = [max(r[6], 1e-3) for r in rows]
        rmx = [r[7] for r in rows]
        rmy = [r[8] for r in rows]
        rmz = [r[9] for r in rows]
        rsx = [r[10] for r in rows]
        rsy = [r[11] for r in rows]
        rsz = [r[12] for r in rows]

        if tab_idx == 0:
            out_path = os.path.join("logs", f"rec_{stamp}_signals.png")
            fig = Figure(figsize=(10.5, 7.2), dpi=300, facecolor="#ffffff")
            ax_x = fig.add_subplot(411)
            ax_y = fig.add_subplot(412, sharex=ax_x)
            ax_z = fig.add_subplot(413, sharex=ax_x)
            ax_e = fig.add_subplot(414, sharex=ax_x)
            fig.subplots_adjust(hspace=0.24, left=0.07, right=0.975, top=0.91, bottom=0.07)

            for ax in (ax_x, ax_y, ax_z, ax_e):
                style_light_ax(ax)

            seg_start = 0
            for i in range(1, len(rt)):
                if rp[i] != rp[seg_start] or i == len(rt) - 1:
                    col = PHASE_COLORS.get(rp[seg_start], "#ffffff")
                    for ax in (ax_x, ax_y, ax_z, ax_e):
                        ax.axvspan(rt[seg_start], rt[i], color=col, alpha=0.35, zorder=0)
                    seg_start = i

            lm, = ax_x.plot(rt, rmx, color="#0d6efd", lw=1.5, label="Master (ПЛИС 1)")
            ls, = ax_x.plot(rt, rsx, color="#dc3545", lw=1.3, ls="--", label="Slave (ПЛИС 2)")
            ax_x.set_ylabel("X", fontweight="bold")
            ax_x.set_ylim(-6.0, 5.5)

            ax_y.plot(rt, rmy, color="#0d6efd", lw=1.5)
            ax_y.plot(rt, rsy, color="#dc3545", lw=1.3, ls="--")
            ax_y.set_ylabel("Y", fontweight="bold")
            ax_y.set_ylim(-3.8, 3.5)

            ax_z.plot(rt, rmz, color="#0d6efd", lw=1.5)
            ax_z.plot(rt, rsz, color="#dc3545", lw=1.3, ls="--")
            ax_z.set_ylabel("Z", fontweight="bold")
            ax_z.set_ylim(-5.8, 5.2)

            fig.legend(
                [lm, ls], ["Master (ПЛИС 1)", "Slave (ПЛИС 2)"],
                loc="upper center", bbox_to_anchor=(0.5, 0.985), ncol=2,
                frameon=True, facecolor="#ffffff", edgecolor="#ced4da", fontsize=10,
            )

            ax_e.plot(rt, re_u, color="#6f42c1", lw=1.4, label="Ошибка канала |A - D|")
            ax_e.axhline(0.125, color="#198754", ls=":", lw=1.2, label="Порог (0.125)")
            ax_e.plot(rt, rrmse, color="#d97706", lw=1.6, label="RMSE")
            ax_e.set_yscale("log")
            ax_e.set_ylabel("Ошибка (log)", fontweight="bold")
            ax_e.set_xlabel("Время (с)")
            max_val = max(max(re_u), max(rrmse))
            ax_e.set_ylim(1e-3, max(1.0, min(20.0, max_val * 1.5)))
            ax_e.legend(loc="upper right", ncol=3, fontsize=8.5, facecolor="#ffffff", edgecolor="#ced4da")
            ax_x.set_xlim(rt[0], rt[-1])

        elif tab_idx == 1:
            out_path = os.path.join("logs", f"rec_{stamp}_phases.png")
            fig = Figure(figsize=(10.5, 6.8), dpi=300, facecolor="#ffffff")
            fig.subplots_adjust(wspace=0.28, hspace=0.34, left=0.10, right=0.97, top=0.91, bottom=0.08)
            titles = ["X – Y", "X – Z", "Y – Z"]
            xlbls = ["X", "X", "Y"]
            ylbls = ["Y", "Z", "Z"]
            lims = [((-6.2, 5.5), (-3.8, 3.5)), ((-6.2, 5.5), (-5.8, 5.2)), ((-3.8, 3.5), (-5.8, 5.2))]
            m_pairs = [(rmx, rmy), (rmx, rmz), (rmy, rmz)]
            s_pairs = [(rsx, rsy), (rsx, rsz), (rsy, rsz)]
            for r_i, (pairs, col, row_lbl) in enumerate([
                (m_pairs, "#0d6efd", "Master"), (s_pairs, "#dc3545", "Slave")
            ]):
                for c_i in range(3):
                    ax = fig.add_subplot(2, 3, r_i * 3 + c_i + 1)
                    style_light_ax(ax)
                    px, py = pairs[c_i]
                    ax.plot(px, py, color=col, lw=0.9, alpha=0.85)
                    ax.plot([px[-1]], [py[-1]], marker="o", ms=5, color=col)
                    if r_i == 0:
                        ax.set_title(titles[c_i], fontsize=10.5, fontweight="bold")
                    ax.set_xlabel(xlbls[c_i])
                    ax.set_ylabel(ylbls[c_i])
                    ax.set_xlim(*lims[c_i][0])
                    ax.set_ylim(*lims[c_i][1])
                fig.text(
                    0.025, 0.70 if r_i == 0 else 0.28, row_lbl,
                    rotation=90, va="center", ha="center",
                    fontsize=12.5, fontweight="bold", color=col,
                )

        else:
            out_path = os.path.join("logs", f"rec_{stamp}_dependency.png")
            fig = Figure(figsize=(10.5, 4.4), dpi=300, facecolor="#ffffff")
            fig.subplots_adjust(wspace=0.28, left=0.07, right=0.97, top=0.90, bottom=0.14)
            xy_pairs = [(rmx, rsx), (rmy, rsy), (rmz, rsz)]
            xy_lims = [(-6.0, 5.5), (-3.8, 3.5), (-5.8, 5.2)]
            xy_names = ["X", "Y", "Z"]
            for idx in range(3):
                ax = fig.add_subplot(1, 3, idx + 1)
                style_light_ax(ax)
                lo, hi = xy_lims[idx]
                ax.plot([lo, hi], [lo, hi], color="#198754", ls="--", lw=1.2, alpha=0.75)
                px, py = xy_pairs[idx]
                ax.plot(px, py, color="#6f42c1", lw=1.0, alpha=0.85)
                ax.plot([px[-1]], [py[-1]], marker="o", ms=5, color="#dc3545")
                ax.set_xlabel(f"Master {xy_names[idx]}")
                ax.set_ylabel(f"Slave {xy_names[idx]}")
                ax.set_xlim(lo, hi)
                ax.set_ylim(lo, hi)
                ax.set_aspect("equal", adjustable="box")

        fig.savefig(out_path, dpi=300, bbox_inches="tight", facecolor="#ffffff")
        dur = rt[-1] - rt[0]
        QtWidgets.QMessageBox.information(
            self, "График сохранён",
            f"Записано {len(rows)} точек ({dur:.2f} с).\nСохранено в:\n{out_path}",
        )

    def _clear_data(self):
        with self.lock:
            self.t_start = time.time()
            self.has_m = False
            for q in (
                self.s_t, self.s_a, self.s_d, self.s_e, self.s_rmse, self.s_p,
                self.mx_buf, self.my_buf, self.mz_buf,
                self.sx_buf, self.sy_buf, self.sz_buf,
                self.ph_mx, self.ph_my, self.ph_mz,
                self.ph_sx, self.ph_sy, self.ph_sz,
            ):
                q.clear()
            self.hist_s.clear()
            self.dirty_main = True
            self.dirty_phase = True
            self.dirty_xy = True

    def _save_data(self):
        os.makedirs("logs", exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join("logs", f"tsr_{stamp}.csv")
        png_main = os.path.join("logs", f"tsr_{stamp}_signals.png")
        png_phase = os.path.join("logs", f"tsr_{stamp}_phases.png")
        png_xy = os.path.join("logs", f"tsr_{stamp}_dependency.png")
        with self.lock:
            hs = list(self.hist_s)
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow([
                "time_s", "phase", "ch", "adc_pt1_lsb", "dac2_pt2_lsb", "err_lsb", "rmse",
                "xm", "ym", "zm", "xs", "ys", "zs",
            ])
            for row in hs:
                t, p, c, a, d, e, rmse, xm, ym, zm, xs, ys, zs = row
                w.writerow([
                    f"{t:.4f}", p, CH_NAMES.get(c, c), a, d, e, f"{rmse:.5f}",
                    f"{xm:.4f}", f"{ym:.4f}", f"{zm:.4f}",
                    f"{xs:.4f}", f"{ys:.4f}", f"{zs:.4f}",
                ])
        self.fig_main.savefig(png_main, dpi=300, bbox_inches="tight")
        self.fig_phase.savefig(png_phase, dpi=300, bbox_inches="tight")
        self.fig_xy.savefig(png_xy, dpi=300, bbox_inches="tight")
        QtWidgets.QMessageBox.information(
            self, "Сохранено",
            f"Сохранено {len(hs)} точек:\n- {csv_path}\n- {png_main}\n- {png_phase}\n- {png_xy}",
        )

    def _update_plot(self):
        tab_idx = self.tabs.currentIndex()
        with self.lock:
            if tab_idx == 0 and not self.dirty_main:
                return
            if tab_idx == 1 and not self.dirty_phase:
                return
            if tab_idx == 2 and not self.dirty_xy:
                return
            if tab_idx == 0:
                self.dirty_main = False
            elif tab_idx == 1:
                self.dirty_phase = False
            else:
                self.dirty_xy = False

            st = list(self.s_t)
            sa = list(self.s_a)
            sd = list(self.s_d)
            se = list(self.s_e)
            srmse = list(self.s_rmse)
            sp = list(self.s_p)
            mx = list(self.mx_buf)
            my = list(self.my_buf)
            mz = list(self.mz_buf)
            sx = list(self.sx_buf)
            sy = list(self.sy_buf)
            sz = list(self.sz_buf)

            pmx = list(self.ph_mx)
            pmy = list(self.ph_my)
            pmz = list(self.ph_mz)
            psx = list(self.ph_sx)
            psy = list(self.ph_sy)
            psz = list(self.ph_sz)

            ch = self.cur_ch
            mxyz = self.m_xyz
            sxyz = self.s_xyz
            has_m = self.has_m

        if len(st) >= 2:
            last_p = sp[-1]
            last_a = int(round(sa[-1] * 4095.0 / 3.3))
            last_d = int(round(sd[-1] * 4095.0 / 3.3))
            last_e = se[-1]
            last_rmse = srmse[-1]
            ch_str = CH_NAMES.get(ch, str(ch))
            badge_colors = {
                0: ("#fff3cd", "#856404"),
                1: ("#cfe2ff", "#084298"),
                2: ("#ffe5d0", "#984c0c"),
                3: ("#d1e7dd", "#0f5132"),
            }
            bg, fg = badge_colors.get(last_p, ("#e9ecef", "#212529"))
            self.lbl_phase.setStyleSheet(
                f"font-weight: 700; font-size: 13.5px; color: {fg}; background-color: {bg}; "
                "border: 1px solid #ced4da; padding: 5px 10px; border-radius: 3px;"
            )
            self.lbl_phase.setText(f"{PHASE_NAMES.get(last_p, str(last_p))}  [Канал {ch_str}]")
            err_col = "#198754" if last_e <= 0.02 else ("#fd7e14" if last_e <= 0.12 else "#dc3545")
            self.lbl_vals.setText(
                f"АЦП (A): <span style='font-family:\"DejaVu Sans Mono\",monospace; font-weight:700;'>{last_a:03X}</span> "
                f"<span style='color:#495057;'>({sa[-1]:.2f} В)</span>"
                f" &nbsp;|&nbsp; ЦАП 2 (D): <span style='font-family:\"DejaVu Sans Mono\",monospace; font-weight:700;'>{last_d:03X}</span> "
                f"<span style='color:#495057;'>({sd[-1]:.2f} В)</span>"
                f" &nbsp;|&nbsp; Ошибка: <span style='color:{err_col}; font-weight:700;'>{last_e:.4f}</span>"
                f" &nbsp;|&nbsp; RMSE: <span style='color:#0d6efd; font-weight:700;'>{last_rmse:.4f}</span>"
            )
            m_txt = f"({mxyz[0]:+.3f}, {mxyz[1]:+.3f}, {mxyz[2]:+.3f})" if has_m else "нет UART1"
            s_txt = f"({sxyz[0]:+.3f}, {sxyz[1]:+.3f}, {sxyz[2]:+.3f})"
            self.lbl_xyz.setText(
                f"<span style='color:#0d6efd; font-weight:700;'>Master (X, Y, Z):</span> "
                f"<span style='font-family:\"DejaVu Sans Mono\",monospace; font-weight:700; color:#212529;'>{m_txt}</span>"
                f" &nbsp;&nbsp;|&nbsp;&nbsp; "
                f"<span style='color:#dc3545; font-weight:700;'>Slave (X, Y, Z):</span> "
                f"<span style='font-family:\"DejaVu Sans Mono\",monospace; font-weight:700; color:#212529;'>{s_txt}</span>"
            )

        if tab_idx == 0:
            self.line_mx.set_data(st, mx if has_m else [])
            self.line_sx.set_data(st, sx)
            self.line_my.set_data(st, my if has_m else [])
            self.line_sy.set_data(st, sy)
            self.line_mz.set_data(st, mz if has_m else [])
            self.line_sz.set_data(st, sz)
            self.line_e.set_data(st, [max(v, 1e-3) for v in se])
            self.line_rmse.set_data(st, [max(v, 1e-3) for v in srmse])

            if len(st) >= 2:
                self.span_tick += 1
                if (sp[-1] != self.last_phase) or (self.span_tick % 4 == 0):
                    self.last_phase = sp[-1]
                    for span in self.phase_spans:
                        span.remove()
                    self.phase_spans.clear()
                    seg_start = 0
                    for i in range(1, len(st)):
                        if sp[i] != sp[seg_start] or i == len(st) - 1:
                            col = PHASE_COLORS.get(sp[seg_start], "#ffffff")
                            for ax in (self.ax_x, self.ax_y, self.ax_z, self.ax_e):
                                self.phase_spans.append(ax.axvspan(st[seg_start], st[i], color=col, alpha=0.35, zorder=0))
                            seg_start = i

                xmax = st[-1]
                xmin = max(0.0, xmax - 8.0)
                if xmax < 8.0:
                    xmax = 8.0
                self.ax_x.set_xlim(xmin, xmax)

                max_val = max(max(se) if se else 0.5, max(srmse) if srmse else 0.5)
                self.ax_e.set_ylim(1e-3, max(1.0, min(20.0, max_val * 1.5)))

            self.canvas_main.draw_idle()

        elif tab_idx == 1:
            if len(psx) >= 1:
                m_pairs = [(pmx, pmy), (pmx, pmz), (pmy, pmz)]
                s_pairs = [(psx, psy), (psx, psz), (psy, psz)]
                for i in range(3):
                    if has_m:
                        self.ph_lines_m[i].set_data(m_pairs[i][0], m_pairs[i][1])
                        self.ph_dots_m[i].set_data([m_pairs[i][0][-1]], [m_pairs[i][1][-1]])
                    else:
                        self.ph_lines_m[i].set_data([], [])
                        self.ph_dots_m[i].set_data([], [])
                    self.ph_lines_s[i].set_data(s_pairs[i][0], s_pairs[i][1])
                    self.ph_dots_s[i].set_data([s_pairs[i][0][-1]], [s_pairs[i][1][-1]])
            self.canvas_phase.draw_idle()

        else:
            if len(psx) >= 1 and has_m:
                xy_pairs = [(pmx, psx), (pmy, psy), (pmz, psz)]
                for i in range(3):
                    self.xy_lines[i].set_data(xy_pairs[i][0], xy_pairs[i][1])
                    self.xy_dots[i].set_data([xy_pairs[i][0][-1]], [xy_pairs[i][1][-1]])
            else:
                for i in range(3):
                    self.xy_lines[i].set_data([], [])
                    self.xy_dots[i].set_data([], [])
            self.canvas_xy.draw_idle()

    def closeEvent(self, event):
        self._close_ports()
        super().closeEvent(event)


def main():
    app = QtWidgets.QApplication(sys.argv)
    win = TSRLiveWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()

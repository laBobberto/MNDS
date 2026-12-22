# Аппаратная реализация быстрой временно-обратимой синхронизации (TSR) системы Sprott Case B на двух ПЛИС Tang Nano 9K

Проект реализует метод **Fast Time-Reversible Synchronization (TSR)** с использованием симметричного полунеявного метода интегрирования **CD (Composition Diagonal)** в формате фиксированной точки **Q8.24** на двух отладочных платах **Sipeed Tang Nano 9K** (`GW1NR-LV9QN88PC6/I5`) с физическим аналоговым каналом:

```text
ПЛИС 1 (Master) ──► ЦАП 1 (DAC121S101) ──► [Точка 1] ──► АЦП (MCP3201) ──► ПЛИС 2 (Slave + TSR) ──► ЦАП 2 (MCP4921) ──► [Точка 2]
        │                                                                            ▲
        └─────────────────────── пин 28 (oSYNC_TICK -> iSYNC_TICK, 200 Гц) ──────────┘
```

---

## 1. Структура проекта

```text
├── rtl/
│   ├── common/
│   │   ├── cd_sprott_b_step.v   # 10-тактовое ядро метода CD (Q8.24, прямой/обратный ход, K=2.5 / K=15.0)
│   │   ├── norm_q8_24.v         # Нормализация Q8.24 -> 12-бит беззнаковый код [0..4095]
│   │   ├── denorm_q8_24.v       # Денормализация 12-бит [0..4095] -> Q8.24
│   │   ├── dac_ctrl.v           # SPI-контроллер ЦАП (DAC121S101 / MCP4921)
│   │   ├── adc_ctrl.v           # SPI-контроллер АЦП (MCP3201)
│   │   ├── uart_tx.v            # Передатчик UART 8N1 (115200 бод при 27 МГц)
│   │   └── uart_rx.v            # Приёмник UART 8N1 (115200 бод при 27 МГц)
│   ├── fpga1_master/
│   │   ├── top_master.v         # Топ-модуль ПЛИС 1 (Master + ЦАП 1 + oSYNC_TICK + UART M=XXX)
│   │   └── fpga1_master.cst     # Привязка пинов ПЛИС 1
│   └── fpga2_slave_tsr/
│       ├── simple_ram.v         # Блочная память BSRAM (1024 × 12 бит) для окна записи
│       ├── tsr_controller.v     # Конечный автомат TSR (RECORD -> TSR -> CATCHUP -> FREE_RUN)
│       ├── top_slave_tsr.v      # Топ-модуль ПЛИС 2 (АЦП + TSR + ЦАП 2 + UART RX/TX + LED)
│       └── fpga2_slave_tsr.cst  # Привязка пинов ПЛИС 2
├── sim/
│   ├── sprott_b_tsr_sim.py      # Эталонная Python-симуляция (float64 и битово-точный Q8.24) + генерация tb/golden_cd.hex
│   ├── plot_tsr_sim.py          # График симуляции Q8.24 + 12-бит ЦАП/АЦП (Matplotlib)
│   ├── tsr_live_gui.py          # Интерактивный GUI (PyQt5 + Matplotlib): стенд по UART + симулятор iverilog
│   └── uart_scope.py            # Консольный мониторинг UART
├── tb/
│   ├── golden_cd.hex            # 40 эталонных векторов для проверки ядра CD
│   ├── spi_models.v             # Поведенческие Verilog-модели DAC121S101, MCP3201 и MCP4921
│   ├── tb_cd_sprott_b.v         # Юнит-тест ядра cd_sprott_b_step.v (битовая точность и обратимость)
│   ├── tb_full_chain.v          # Сквозной тестбенч всей цепочки ПЛИС 1 -> ЦАП 1 -> АЦП -> ПЛИС 2 -> ЦАП 2
│   └── tb_live_stream.v         # Потоковый тестбенч для запуска симуляции из tsr_live_gui.py
├── build/                       # Собранные битстримы (.fs) и промежуточные файлы синтеза (.json)
├── WIRING.md                    # Подробная пошаговая схема подключения проводов стенда
└── MATH_MODEL_AND_CONVERGENCE.md# Математическая модель Sprott Case B, формулы CD и параметры сходимости
```

---

## 2. Основные параметры текущей конфигурации

- **Система:** Sprott Case B ($\dot{x}=yz,\ \dot{y}=x-y,\ \dot{z}=1-xy$), формат **Q8.24** (`1.0 = 16777216`).
- **Метод CD:** $h = 0.005$ ($\tau = \pm 0.0025$).
- **Канал синхронизации:** `Y` (`SYNC_CHANNEL = 1`), масштаб `NORM_SHIFT = 15` (диапазон $[-4.0, +4.0)$).
- **Тактовая частота ПЛИС:** `27 МГц` (`iCLK` пин `52`).
- **Частота дискретизации стенда:** `200 Гц` (`SAMPLE_DIV = 135000`, синхронизация шагов по проводу `пин 28 -> пин 28`, при обрыве провода включается резервный внутренний таймер).
- **Окно записи (`WIN_SIZE`):** `400` отсчётов (`2.0 с` реального времени).
- **Итерации TSR (`TSR_ITERS`):** `120` полных циклов Forward + Backward (+ финальный Forward).
- **Автопроверка сходимости:** если ошибка по последнему отсчёту окна `> 4` отсчётов, окно перезаписывается автоматически (до `5` попыток).
- **Коэффициенты связи:**
  - `K = 2.5` — во время итераций TSR (`P=1`);
  - `K = 0` — во время записи (`P=0`), догона (`P=2`) и в фазе `3: Свободное моделирование` по умолчанию;
  - `K = 15.0` — в режиме удержания (включается по UART командой `'k'`), с медленным PI-интегратором смещения `offset_q24`.
- **Событийный авто-TSR:** при включении командой `'e'`, если в `K = 0` ошибка `|A - D| > 80` держится дольше `25` отсчётов, автоматически запускается ресинхронизация из текущего состояния.

---

## 3. Сборка и прошивка ПЛИС (Yosys + nextpnr-himbaechel + apycula)

### Сборка ПЛИС 1 (Master)
```bash
yosys -p "read_verilog rtl/common/cd_sprott_b_step.v rtl/common/norm_q8_24.v rtl/common/dac_ctrl.v rtl/common/uart_tx.v rtl/common/uart_rx.v rtl/fpga1_master/top_master.v; synth_gowin -top top_master -json build/top_master.json"
nextpnr-himbaechel --json build/top_master.json --write build/top_master_pnr.json --device GW1NR-LV9QN88PC6/I5 --vopt family=GW1N-9C --vopt cst=rtl/fpga1_master/fpga1_master.cst
gowin_pack -d GW1N-9C -o build/fpga1_master.fs build/top_master_pnr.json
```

### Сборка ПЛИС 2 (Slave + TSR)
```bash
yosys -p "read_verilog rtl/common/cd_sprott_b_step.v rtl/common/norm_q8_24.v rtl/common/denorm_q8_24.v rtl/common/dac_ctrl.v rtl/common/adc_ctrl.v rtl/common/uart_tx.v rtl/common/uart_rx.v rtl/fpga2_slave_tsr/simple_ram.v rtl/fpga2_slave_tsr/tsr_controller.v rtl/fpga2_slave_tsr/top_slave_tsr.v; synth_gowin -top top_slave_tsr -json build/top_slave_tsr.json"
nextpnr-himbaechel --json build/top_slave_tsr.json --write build/top_slave_tsr_pnr.json --device GW1NR-LV9QN88PC6/I5 --vopt family=GW1N-9C --vopt cst=rtl/fpga2_slave_tsr/fpga2_slave_tsr.cst
gowin_pack -d GW1N-9C -o build/fpga2_slave_tsr.fs build/top_slave_tsr_pnr.json
```

### Прошивка во Flash-память (энергонезависимая) и SRAM
Для автоматической прошивки обеих плат во внутреннюю **Flash-память** (прошивка сохраняется после отключения питания/USB) используйте:
```bash
./flash_both.sh
```
*(Для быстрой временной загрузки в SRAM используйте `./flash_both.sh --sram`.)*

Либо вручную по `bus:dev` (`openFPGALoader --scan-usb`):
```bash
openFPGALoader -b tangnano9k --unprotect-flash -f -r --busdev-num <BUS:DEV_1> build/fpga1_master.fs
openFPGALoader -b tangnano9k --unprotect-flash -f -r --busdev-num <BUS:DEV_2> build/fpga2_slave_tsr.fs
```
Подключение проводов описано в [`WIRING.md`](WIRING.md) и на схеме [`photo/full_wiring_diagram.png`](photo/full_wiring_diagram.png) (актуальная распиновка: `oDIN`/`oDAC_DIN` на пине `39`, `oSCLK` на ПЛИС 1 на пине `25`, синхропровод `oSYNC_TICK`/`iSYNC_TICK` на пине `28`).

---

## 4. Симуляции и интерактивный GUI

### Юнит-тест и сквозная симуляция Verilog (`iverilog`)
```bash
# Проверка ядра CD (40 эталонных векторов + обратимость)
iverilog -g2012 -o /tmp/tb_cd.vvp rtl/common/cd_sprott_b_step.v rtl/common/norm_q8_24.v rtl/common/denorm_q8_24.v tb/tb_cd_sprott_b.v && vvp /tmp/tb_cd.vvp

# Сквозная симуляция всей цепи (ПЛИС 1 -> DAC121S101 -> MCP3201 -> ПЛИС 2 -> MCP4921)
iverilog -g2012 -o /tmp/tb_full_chain.vvp rtl/common/cd_sprott_b_step.v rtl/common/norm_q8_24.v rtl/common/denorm_q8_24.v rtl/common/dac_ctrl.v rtl/common/adc_ctrl.v rtl/common/uart_tx.v rtl/common/uart_rx.v rtl/fpga1_master/top_master.v rtl/fpga2_slave_tsr/simple_ram.v rtl/fpga2_slave_tsr/tsr_controller.v rtl/fpga2_slave_tsr/top_slave_tsr.v tb/spi_models.v tb/tb_full_chain.v && vvp /tmp/tb_full_chain.vvp
```

### Python-симуляция и графики
```bash
python3 sim/sprott_b_tsr_sim.py   # Эталонный расчёт и проверка параметров
python3 sim/plot_tsr_sim.py       # Статический график симуляции Q8.24
python3 sim/tsr_live_gui.py       # Интерактивный GUI (графики X/Y/Z, 6 фазовых портретов, 3D-ошибка, симулятор iverilog)
```

### Команды управления по UART (`115200` бод, 8N1)
- `x` / `y` / `z` (ПЛИС 1 и ПЛИС 2) — переключение канала синхронизации (`X`, `Y` или `Z`).
- `s` / `S` / `r` / `R` (ПЛИС 2) — перезапуск окна записи и TSR (сброс в `(-1.5, +1.5, +0.5)`).
- `0` / `a` / `A` (ПЛИС 2) — режим `K = 0` после TSR (свободное моделирование, по умолчанию).
- `k` / `K` / `1` — режим `K = 15.0` после TSR (непрерывное удержание + PI-интегратор смещения).
- `e` / `E` — включить событийный авто-TSR; `d` / `D` — выключить авто-TSR.

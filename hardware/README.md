# Kamaz Leveler — аппаратная часть (PCB)

Плата контроллера пневмоподвески КАМАЗ. **В дереве одна плата** — `variants/esp32s3_ruichi158`
(60,0 × 85,5 мм, корпус RUICH 15-8, модуль ESP32-S3-DevKitC-1). Проект KiCad 10.0.7.
Ранее выпускавшиеся проекты удалены 15.11.2026 — перечень и причины в `HANDOFF.md`.

## Актуальное состояние (проверено 15.11.2026)

| Параметр | Значение |
|---|---|
| Проект | `variants/esp32s3_ruichi158/kamaz_leveler_ruichi158.kicad_pro` |
| Схема | `kamaz_leveler_ruichi158.kicad_sch` — ERC 0 ошибок / 0 предупреждений |
| Плата | `kamaz_leveler_ruichi158.kicad_pcb` — **60,0 × 85,5 мм**, 2 слоя, 1,6 мм |
| Модуль | **U7** — ESP32-S3-DevKitC-1 N16R8 в сокете 2×22 (`kamaz_leveler:ESP32-S3-DevKitC-1_Socket_2x22_P2.54mm`) |
| Корпус | **RUICH 15-8**; крепёж — 4 боковых паза R3,75 (центры ±27; ±29), углы R3; отдельных монтажных отверстий нет |
| Футпринты | **115** (63 сверху / 52 снизу; 10 THT, 104 SMD, 1 без атрибута), 403 пада |
| Медь | 1033 отрезка, **326 переходных отверстий**, 5 зон заливки, 101 цепь в нетлисте |
| DRC | **0 нарушений всех типов**, 2 неподключённых элемента (изолированные острова заливки), parity 0 |
| ERC | 0 / 0 |
| Производство | `variants/esp32s3_ruichi158/production/` — 14 файлов Gerber + 4 Excellon, `pos.csv`, `board.step`, `board.pdf`, `board_stats.txt`, `schematic.pdf`, `BOM.csv` (46 строк) |

DRC снят командой `kicad-cli pcb drc --severity-all --schematic-parity` по самой плате; полный
чекап железа (карта GPIO, карта U6, разъёмы, силовая часть) — `docs/CHECKUP_v3.md`.

**Статус: плата разведена и проверена, готова к заказу.** Остаточные 2 «неподключённых» — это
изолированные острова заливки GND_F и +3V3 (F↔B), на электрику не влияют. Открытая работа —
прошивка: `hw_map.h` описывает прежнюю плату, карта GPIO снята с этой (см. `docs/CHECKUP_v3.md` §2 и §7).

### Два решения заказчика

| Узел | Решение | Как это читать |
|---|---|---|
| Предохранитель 24 В | **F1 — внешний** (в жгуте/держателе вне платы) | На плате F1 нет и не будет. Это не дефект и не риск платы — так задумано. |
| Защита входа D1 | **SMBJ36CA** (SMB / DO-214AA, 600 Вт) | Деталь на плате — `D1`, футпринт `Diode_SMD:D_SMB`. |

## Структура

```
hardware/
├── README.md            ← этот файл
├── HANDOFF.md           ← журнал работ; сверху — актуальное состояние, ниже история
├── AGENT_HANDOFF.md     ← контекст для следующего агента (правила, грабли, инструменты)
├── scripts/             ← export_prod.py, render_board.py, render_routed.py
├── docs/                ← CHECKUP_v3.md (текущий чекап), SOURCING.md, CALCULATIONS.md,
│                          DESIGN_OPTIONS_pcf8575.md, ТЗ на прошивку;
│                          исторические документы помечены шапкой «ИСТОРИЯ»
└── variants/
    └── esp32s3_ruichi158/          ← единственная плата
        ├── kamaz_leveler_ruichi158.kicad_pro / .kicad_pcb / .kicad_sch
        ├── kamaz_leveler_hw.kicad_dru        кастомные правила DRC
        ├── fp-lib-table, sym-lib-table       локальные библиотеки (${KIPRJMOD})
        ├── kamaz.pretty/, kamaz_leveler_hw.pretty/, kamaz_leveler.kicad_sym
        ├── 3dmodels/                         STEP-модели компонентов
        ├── production/                       выходные файлы для завода
        ├── plots/                            рендеры платы (board_card.html, place_*.png)
        ├── PLACEMENT_DECISIONS.md            решения и отклонения по расстановке
        └── U6_PORTMAP.md                     карта портов PCAL9555A
```

## Как открыть

1. KiCad 10.0.7 → **File → Open Project** → `hardware/variants/esp32s3_ruichi158/kamaz_leveler_ruichi158.kicad_pro`.
2. Библиотеки подключаются сами: `${KIPRJMOD}` указывает на каталог варианта, таблицы
   `fp-lib-table` / `sym-lib-table` лежат рядом с проектом.
3. DRC: `Inspect → Design Rules Checker`; правила — `kamaz_leveler_hw.kicad_dru`.
4. Из командной строки:

   ```bash
   KC="C:/Program Files/KiCad/10.0/bin/kicad-cli.exe"
   cd hardware/variants/esp32s3_ruichi158
   "$KC" pcb drc --format json --severity-all --schematic-parity -o drc.json kamaz_leveler_ruichi158.kicad_pcb
   "$KC" sch erc --format json -o erc.json kamaz_leveler_ruichi158.kicad_sch
   ```

   Норма: DRC 0 нарушений / 2 неподключённых / parity 0, ERC 0/0.

## Как перегенерировать производство

```bash
"C:\Program Files\KiCad\10.0\bin\python.exe" hardware\scripts\export_prod.py
```

Скрипт берёт `variants/esp32s3_ruichi158/kamaz_leveler_ruichi158.kicad_pcb` и `.kicad_sch` и кладёт
в `variants/esp32s3_ruichi158/production/`: Gerber (2 слоя, без Protel-расширений), Excellon + карты
сверловки, `pos.csv`, `board.step`, `board.pdf`, `board_stats.txt`, `schematic.pdf`, `BOM.csv`.

Рендеры (нужен `pcbnew` из KiCad и PIL):

```bash
"C:\Program Files\KiCad\10.0\bin\python.exe" hardware\scripts\render_board.py   # plots/BOARD_placement.png
"C:\Program Files\KiCad\10.0\bin\python.exe" hardware\scripts\render_routed.py  # plots/BOARD_routed.png
```

## Зависимости

| Что | Где |
|---|---|
| KiCad 10.0.7 (`kicad-cli`, `pcbnew` Python) | `C:\Program Files\KiCad\10.0\` |
| Python с `pcbnew` | `C:\Program Files\KiCad\10.0\bin\python.exe` |
| FreeRouting 2.5.0 + JRE 25 | `C:\my\freerouting\` |
| PIL (для рендеров) | системный Python |

## Известные ограничения / waivers

- **2 изолированных острова заливки** (GND_F, +3V3 F↔B) — на электрику не влияет, влияние на EMI косметическое.
- **U7 — сокет, а не пайка**: вибрационная стойкость ниже, чем у паяного модуля; для автомобиля
  рекомендуется фиксация модуля.
- **F1 на плате нет** — см. «Два решения заказчика»: предохранитель внешний.
- **Q1 IRF9540N (TO-220)** при 2–3 А рассеивает до 1,5–1,8 Вт — для 24 В/2 А допустимо, для 5 А нужен радиатор.

## История

Журнал работ со всеми прежними проектами, бэкапами и замерами — `HANDOFF.md` (ниже раздела
«Актуальное состояние» помечено как история). Документы `docs/HARDWARE.md`, `docs/PLACEMENT_TABLE.md`,
`docs/ROUTE_PLAN_9NETS.md`, `docs/D1_RELOCATION.md` относятся к прежним платам и помечены как история;
актуальные данные — `docs/CHECKUP_v3.md`, `variants/esp32s3_ruichi158/PLACEMENT_DECISIONS.md`, `U6_PORTMAP.md`.

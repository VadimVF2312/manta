# Manta — рабочее состояние проекта (handoff)

Дата: 2026-12-30. Версия: **0.1.0** (ранний прототип). Репозиторий опубликован:
https://github.com/VadimVF2312/manta (ветка `main`).

## Текущий статус (30.12.2026)

- **Прогресс загрузки**: розничный образ *The Getaway: Black Monday* (USA) на PC-сборке
  проходит `SYSTEM.CNF` → `SCUS_974.08`, HLE-ядро, SIF HLE, handshake PFS-клиента и
  47 реальных чтений PFS через `PACK_EE` (последнее — `menu\tex\dl_eng.gim`). После этого
  новых RPC-чтений нет: игра остаётся в цикле синхронизации кадров (VBlank/GS IRQ,
  семафоры 41/42/43) и повторно рисует только текст.
- **Графика**: исправлены TTE и тег-цепочки DMAC, VIF DIRECT, GIF IMAGE/TRX, IMR/SIGNAL/
  FINISH, ADC-пропуск XYZ2, сброс примитива по PRIM, `gs_reset`/`gs_present` (640×448),
  раскладка CLUT (8×2, stride 256 байт при DBW=1) и интерполяция U/V для спрайтов и
  не-gouraud треугольников. В кадрах 230–600 видны 4 строки текста (bbox 117..625 ×
  171..250, 6525 ненулевых пикселей, серый/жёлтый) вместо magenta-мусора. Фон и 3D-сцена
  пока не рисуются.
- **Проверки**: PC MSVC собирается; `tests/e2e.py` — 14/14 PASS; `tests/jit_parity.py` —
  19/19 PASS (после переименования локального `tests/dis.py`, который перекрывал
  стандартный модуль `dis`); Switch NRO собирается devkitA64 (EXIT=0), но свежая сборка
  на консоли не проверялась.
- **Следующие шаги**: выяснить, почему после загрузки меню нет новых чтений/фона и не
  появляется 3D-сцена (инструменты: `pcsample`, `pchist`, `watch`, `rundump` в
  `tests/diag_getaway.cpp`), проверить выбор display/draw framebuffer (`FRAME_1` vs
  `DISPFB1`), добавить на Switch периодический сброс `manta.log` и статус/ошибки на экране,
  пересобрать NRO и проверить на консоли, затем убрать временные `[dbg]`/`[trx]`/`[px]`
  логи.

## Что готово (базовая версия 0.1.0)

- **Ядро EE (R5900)**: эталонный интерпретатор (`src/ee/step.cpp`, `mmi.cpp`, `cop2.cpp`)
  и статический рекомпилятор MIPS → AArch64 (`src/ee/translate.cpp`): базовые блоки,
  открытая хеш-таблица `PC → смещение`, инлайн целочисленных ALU/сдвигов/ветвлений/
  загрузок-сохранений RDRAM, C++-хелперы для FPU/MMI/COP2/сисколлов, сцепление блоков
  через `ee_jit_next`.
- **Память и периферия**: RDRAM 32 МБ, scratchpad, VU0/VU1, BIOS aperture; DMAC
  (VIF0/VIF1/GIF/SPR, заглушки IPU, SIF HLE), VIF UNPACK (S/V2/V3/V4, включая V4-5, маски,
  STCYCL), GIF (PACKED/REGLIST/IMAGE, A+D), GS (программный растеризатор точек/линий/
  спрайтов/треугольников, текстуры, alpha/depth-тесты, blend, scissor, вывод кадра),
  интерпретатор микрокода VU0/VU1 (`src/vu.cpp`).
- **HLE ядра**: потоки и семафоры, INTC (включая DMAC-обработчики), возврат из
  обработчика через `ExceptionEpilogue` (syscall 5), 4 таймера EE, VBlank, простой с
  «прыжком» времени, deadlock-детект, `_LoadExecPS2`/`_ExecPS2`, `KExit`, `FlushCache`,
  `_print` и др. (см. `src/system.cpp`).
- **Загрузчики**: ELF32 MIPS LE (`src/loader/elf.cpp`), образы дисков ISO9660 и UDF 1.02/2.01
  (`src/loader/iso.cpp`): обычные 2048-байтовые `.iso` и raw 2352 (Mode 1 +16 / Mode 2 Form 1
  +24), гибридный fallback ISO↔UDF, разбор `SYSTEM.CNF` (`BOOT2`/`BOOT`), логирование `[iso]`
  в общий лог; папка распакованного диска (в обоих фронтендах).
- **PC-фронтенд** (`pc/main.cpp`, `pc/build.bat`): headless-режим, скриншоты BMP,
  логи, статистика, опциональное окно Win32, аргументы гостя после `--`. Ошибки `--iso`
  печатаются в stderr с текстом причины и сбрасывают ранние `[iso]`-строки в `--log`.
  На x86-64 JIT не исполняется — работает эталонный интерпретатор.
- **Switch-фронтенд** (`switch/main.cpp`, `switch/Makefile`, `switch/font8x8.h`):
  - JIT-хуки через libnx (`jitCreate`, `jitGetRwAddr/RxAddr`, `jitTransitionToWritable/
    Executable`, `armDCacheFlush`, `armICacheInvalidate`); поддержаны оба типа JIT
    (`JitType_CodeMemory` и `JitType_SetProcessMemoryPermission`), буфер 16 МБ.
  - Меню 1280×720 RGBA_8888 со сканированием `sdmc:/manta/games/` (`.elf`, `.iso`/`.img`/
    `.bin`, папки с `SYSTEM.CNF`), прокруткой, статусом JIT и результатом последнего запуска.
  - Запуск выбранной программы, вывод кадра с сохранением пропорций (nearest neighbor),
    темп ~60 Гц, `+` — вернуться в меню, `appletMainLoop`, лог в `sdmc:/manta/manta.log`
    (включая строки `[iso] ...` и причину ошибки загрузки образа).
  - NRO собирается с `NROFLAGS = --nacp=$(OUTPUT).nacp --icon=$(APP_ICON)`: внутрь встроены
    NACP с названием «Manta» / автором / версией и иконка libnx по умолчанию, поэтому hbmenu
    показывает название программы, а не только имя файла `manta.nro`.
- **Документация**: `README.md` (рус.), `docs/design.md` (архитектура и отклонения),
  `LICENSE` (EUPL-1.2), `THIRD_PARTY_LICENSES.md`, `.gitignore`.

## Проверено

| Проверка | Результат |
|---|---|
| `pc\build.bat msvc` (MSVC x64, `/W3`) | собирается, предупреждений нет |
| `python tests\e2e.py` | **14/14 PASS** (8 базовых + 6 по образам дисков) |
| Чтение ISO9660/UDF/raw 2352 | проверено на синтетических образах `tests/disc_images.py` |
| Реальные розничные образы PS2 | **НЕ ПРОВЕРЯЛИСЬ** — образов игр в окружении нет |
| `tests/jit_harness.exe` + `tests/jit_parity.py` (Unicorn ARM64) | **19 passed, 0 failed**; каждый сценарий в двух режимах: одиночные вызовы блоков и сцепленная цепочка блоков через `ee_jit_next` |
| `make -j4` в `switch/` (devkitA64/libnx, чистый build) | собирается без предупреждений, `manta.nro` ≈ 0.96 МБ; NACP «Manta» и иконка встроены (проверено поиском байтов в NRO) |
| Запуск `manta.nro` на Nintendo Switch | пользователь запустил на консоли: меню и чтение ISO работают; после краша в JIT-цепочке (`Bus::write128`, `manta+0x8578`) исправлен эпилог, повторный запуск ещё не подтверждён (консоли в среде разработки нет) |

Артефакты в рабочей папке: `build_pc/manta.exe`, `switch/manta.nro` (также `manta.elf`,
`manta.nacp`). Они перечислены в `.gitignore`.

## Как пересобрать и прогнать тесты

Из PowerShell в корне репозитория:

```powershell
# PC (MSVC)
& C:\Windows\System32\cmd.exe /c "pc\build.bat msvc"

# E2E
python tests\e2e.py

# JIT parity (после правок src/ee/translate.cpp, step.cpp, mmi.cpp, cop2.cpp, cpu.h, bus.cpp)
g++ -std=c++17 -O1 -I src tests/jit_harness.cpp `
    src/ee/step.cpp src/ee/mmi.cpp src/ee/cop2.cpp src/ee/translate.cpp src/bus.cpp `
    -o tests/jit_harness.exe
<python с пакетом unicorn> tests/jit_parity.py
```

Switch (через MSYS2 bash из devkitPro; PowerShell плохо передаёт `export` в `-lc`):

```bash
export DEVKITPRO=/opt/devkitpro
export DEVKITA64=/opt/devkitpro/devkitA64
export PATH=/opt/devkitpro/devkitA64/bin:/opt/devkitpro/tools/bin:$PATH
cd /path/to/repo/switch
make -j4
```

Скрипт можно сохранить в файл и запускать через `C:\devkitPro\msys2\usr\bin\bash.exe <путь>`.
`make clean` удаляет `build/`, `manta.elf`, `manta.nacp`, `manta.nro`.

## Важные особенности реализации

- `Thread` из `src/system.h` переименован в `GuestThread`, чтобы не конфликтовать с
  `struct Thread` из libnx (`switch/kernel/thread.h`) при сборке Switch-фронтенда.
- На Switch `__builtin___clear_cache` в `translate.cpp` отключён (`#if !defined(__SWITCH__)`):
  обслуживание кэшей делает `manta_jit_publish()` (CodeMemory: `armDCacheFlush(rw)` +
  `armICacheInvalidate(rx)`; SetProcessMemoryPermission: копит диапазон и инвалидирует I-кэш
  в `manta_jit_writable(false)` после `jitTransitionToExecutable`).
- `exec_ps2()` сбрасывает кэш блоков JIT (`ee_jit_flush()`), чтобы `_LoadExecPS2`/`_ExecPS2`
  не исполняли старые блоки по тем же PC. Фронтенд Switch дополнительно вызывает
  `ee_jit_reset()` (сброс `used` буфера) перед каждым запуском из меню; между играми живых
  кадров JIT нет.
- `EeCpu` хранит `LO/HI` как 128-битные (`u64 lo[2], hi[2]`), GPR — `u64 gpr[32][2]`.
  Скалярные операции пишут только `gpr[r][0]` (32-битный результат знак-расширен), старшие
  64 бита меняют только 128-битные операции (LQ/SQ/MMI). Логические AND/OR/XOR/NOR — 64-битные.
- `EeTimer::last_count` — `u64` (как и `System::counter`).
- GS `gs.out` — буфер представления, `0x00RRGGBB` на пиксель; Switch конвертирует в
  `RGBA_8888` (R в младшем байте). `gs_present()` при нулевых DISPLAY-регистрах падает на
  FRAME_1 640×448.
- В `gs_reset()` `prmodecont = 0` (в PCSX2, возможно, по умолчанию AC=1 — не проверено на
  реальных программах; e2e-тест задаёт `PRMODECONT=1` явно).
- `System` занимает ~40 МБ — создавать только в куче (`std::make_unique<System>()`).
- MSYS2 `g++` в PATH даёт бинарники с Cygwin-рантаймом, которые падают на старте; для
  harness это исторически работало, для PC-раннера используйте MSVC.
- **Образы дисков (`src/loader/iso.cpp`)**:
  - Открытие: три пробы — 2048/0, raw 2352/16 (Mode 1), raw 2352/24 (Mode 2 Form 1). Если у
    первого сектора есть CD sync (`00 FF×10 00`), сначала пробуется режим из байта mode (+15),
    затем blind-пробы +16/+24. Логический размер raw-образа = `(size / 2352) * 2048`.
  - ISO9660: скан volume descriptors с сектора 16 до терминатора (0xFF) или 64 записей; PVD
    (тип 1), logical block size = 2048, корневой каталог из PVD +156; версии `;1` срезаются,
    имена сравниваются без учёта регистра; записи читаются с переходом на следующую 2048-байтовую
    границу при length=0.
  - UDF: AVDP ищется в 256, N−256, N−1; проверяются tag ident/version/checksum/CRC-16-CCITT и
    tagLocation (для VDS/AVDP — абсолютный блок, для FSD/FE/EFE/AED — блок внутри раздела).
    Основная VDS при ошибке отвергается и пробуется резервная VDS из AVDP (с логами). Из LVD
    берутся только Type 1 partition maps (физические разделы); FSD — блок 0 раздела; root ICB,
    FE (база 176) и EFE (база 216); AD-типы 0/1/2, inline-тип 3, AED-продолжение (до глубины 8),
    sparse/allocated-not-recorded экстенты заполняются нулями, inline-данные лежат в области AD.
    FID: проверка тега/CRC, `descCRCLength == padded−16`, запрет пересечения границы блока,
    пропуск deleted/parent/metadata, имена OSTA compression ID 8/16 (не-ASCII → `?`).
  - Гибрид: `load_file` сначала пробует первичную ФС (ISO9660, если она есть, иначе UDF), при
    неудаче — вторую; в ошибке предпочитается конкретная причина, а не «not found».
  - Лимиты: файл ≤ 64 МБ, каталог ≤ 16 МБ, ICB ≤ 256 КБ, VDS ≤ 1024 блоков. Нет multi-extent
    ISO9660, Rock Ridge/Joliet, Type 2 (virtual/sparable/metadata) maps, VAT, сжатых/зашифрованных
    образов. Не проверялось на реальных образах PS2 — только на синтетике.
  - Лог: `IsoImage::set_log` → `sys.log` (`[iso] ...`), фронтенды подключают его до `open()`;
    PC дополнительно сбрасывает ранние строки в `--log` при ошибке до основного цикла.
- **Switch NACP**: `NROFLAGS` в `switch/Makefile` передаёт `--nacp=$(OUTPUT).nacp` и
  `--icon=$(APP_ICON)` в `elf2nro` (без этого NRO не содержал NACP/иконки и в hbmenu не было
  названия программы).
- **JIT-цепочка блоков (исправлено по крашу на Switch)**: эпилог `emit_epilogue_br` после
  `ee_jit_next` делал `cbnz x0, +8; ret; br x0`, передавая в `x0` адрес следующего блока,
  хотя пролог блока считает `x0` указателем `EeCpu*` (`mov x19, x0`). При сцепке блоков
  `x19`/`x20` становились адресом кода/мусором, и первая же медленная инструкция вызывала
  `ee_jit_slow` с фиктивным `EeCpu*` → Data Abort в `Bus::write128` (`manta+0x8578`,
  `x19 = 0x724ae46560` внутри JIT-буфера). Теперь эпилог сохраняет адрес блока в `x16`,
  `EeCpu*` из `x19` в `x17`, восстанавливает кадр и при ненулевом `x16` делает
  `mov x0, x17; br x16`. В `tests/jit_parity.py` добавлен второй (цепочный) режим прогона
  каждого теста, который воспроизводит ошибку на старом коде; все 19/19 проходят.
- **SD-карта (Switch)**: libnx уже инициализирует `fs` и монтирует `sdmc` до входа в `main()`
  (`__libnx_init`). Раньше `switch/main.cpp` вызывал `fsInitialize()` и `fsdevMountSdmc()`
  повторно — второй mount возвращал ошибку «already mounted», и меню показывало
  «SD card mount failed: sdmc:/ is not available.» даже при рабочей SD. Теперь ручного
  mount/exit нет: создаются `sdmc:/manta` и `sdmc:/manta/games`, доступность проверяется
  через `opendir("sdmc:/")` (`sd_available()`), а ресурсами fs управляют хуки libnx.

## Что делать дальше (обновлено 30.12.2026)

1. **Довести загрузку *The Getaway***: выяснить, что ждёт главный поток после
   `menu\tex\dl_eng.gim` (нет новых RPC-чтений; активность — VBlank/GS IRQ, семафоры
   41/42/43, циклы `0x30680c..` и `0x437c80..`), почему не рисуются фон и 3D-сцена и какой
   framebuffer должен выводиться (`FRAME_1` vs `DISPFB1`). Инструменты: `pcsample`,
   `pchist`, `watch`, `rundump` в `tests/diag_getaway.cpp`.
2. **Switch**: добавить периодический сброс `manta.log` и статус/ошибки на экране,
   пересобрать NRO, проверить на консоли свежую сборку с GS/CLUT-исправлениями; затем
   проброс ввода с геймпада в гостя.
3. **Звук и IOP**: SPU2/аудио пока отсутствуют; проверить достаточность синтетических
   ответов PAD/CDVD/LOADFILE/PFS, при необходимости расширить HLE.
4. **GS**: подтвердить/уточнить CLUT для PSMT8 и 32bpp, depth-test, alpha/blend, проверить
   `PRMODECONT` по умолчанию, SYNC/CSR/VSYNC; в перспективе — swizzle-раскладка VRAM.
5. **Образы дисков**: проверить другие розничные ISO/UDF-образы; при необходимости —
   multi-extent ISO9660, Rock Ridge/Joliet, UDF Type 2/virtual/sparable/metadata, VAT,
   `.cso/.chd`, CDVD/TOC.
6. **Ядро/CPU**: инвалидация трансляций при самопереписывании кода, больше сисколлов,
   `_ExecPS2`/`LoadExecPS2` (в т.ч. argv), кэши/MMU/TLB, точность таймеров.
7. **VIF/VU/DMAC**: покрыть тестами остальные форматы UNPACK, маски, MPG/DIRECT,
   обратные направления DMA, VU-конвейерные задержки; SIF/IPU.
8. **Фронтенд Switch**: не-ASCII имена (сейчас `?`), настройки, FPS, безопасное
   завершение.
9. **Тесты и чистка**: добавить e2e/регрессии на DMAC TTE и VIF DIRECT, GIF IMAGE/TRX,
   PACKED XYZ2/ST/RGBA/UV, CLUT, SIF/RPC/IRQ, PFS-отложенное завершение; убрать временные
   `[dbg]`/`[trx]`/`[px]`-логи перед стабильным релизом.

## Карта файлов

- `src/system.h` / `src/system.cpp` — машина, HLE ядра, потоки, INTC, таймеры, VBlank,
  сисколлы, часть GS-логики (растеризатор, регистры, present).
- `src/ee/cpu.h`, `step.cpp`, `mmi.cpp`, `cop2.cpp`, `translate.cpp` — EE CPU, эталонный
  интерпретатор, MMI/COP2, JIT-транслятор и кэш.
- `src/bus.h/.cpp`, `src/a64.h`, `src/vu.cpp`, `src/common.h`, `src/version.h`.
- `src/hw/dmac.cpp`, `vif.cpp`, `gif.cpp`, `gs.cpp` — периферия и GS-часть.
- `src/loader/elf.*`, `iso.*` — загрузчики ELF32 и образов ISO9660/UDF/raw 2352 с логированием.
- `pc/main.cpp`, `pc/build.bat` — PC-раннер и сборка.
- `switch/main.cpp`, `switch/Makefile`, `switch/font8x8.h` — Switch-фронтенд и шрифт.
- `tests/e2e.py`, `tests/mips_asm.py`, `tests/disc_images.py`, `tests/jit_harness.cpp`,
  `tests/jit_parity.py`.
- `README.md`, `docs/design.md`, `LICENSE`, `THIRD_PARTY_LICENSES.md`.
- `build_pc/manta.exe`, `switch/manta.nro` (также `manta.elf`, `manta.nacp`) — артефакты сборки.

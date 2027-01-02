# Manta — рабочее состояние проекта (handoff)

Дата: 2026-12-30 (обновлено 31.12.2026). Версия: **0.1.0** (ранний прототип). Репозиторий опубликован:
https://github.com/VadimVF2312/manta (ветка `main`).

## Обновление 02.01.2027 (прорыв по 3D-графике, геймплею, универсальному звуку и NRO)

- **EE CPU (R5900) / COP1 / COP2 / COP0 (`src/ee/step.cpp`, `src/ee/cop2.cpp`, `src/system.cpp`, `src/system.h`)**:
  - Исправлены 4 критические ошибки FPU (COP1): `SQRT.S fd, ft` (брался `fs` вместо `ft`), `RSQRT.S fd, fs, ft` (`fs / sqrt(|ft|)` вместо `1 / sqrt(fs)`), `MSUB.S`/`MSUBA.S` (`ACC - fs*ft` вместо `fs*ft - ACC`) и `CVT.W.S` (усечение к нулю по стандарту R5900 и насыщение `±2^31`), плюс очистка денормалов/NaN.
  - В `CFC2` исправлено знаковое расширение 16-битных регистров `VI0..VI15`.
  - Реализован глобальный аппаратный счётчик **`COP0 Count` (`$9`, 294.912 МГц)**, общий для всех потоков и идентичный в PC-интерпретаторе и AArch64 статическом рекомпиляторе (исправил нулевой `DeltaTime` в Unreal Engine 2 / *Splinter Cell*).
  - Реализованы `SetVCommonHandler` (`syscall 0x0E`) и диспетчеризация `kStopTrap` (ExcCode 13) с возвратом через `ERET`.
  - В `PADMAN` исправлен порядок режимов `PAD_MODETABLE` (`0 -> 4` цифровой, `1 -> 7` аналоговый).
  - Начальная версия ROM IOP `iop_version` приведена к `"...."` (как на реальном BIOS PS2 до перезагрузки `IOPRP*.IMG`); добавлен отложенный коллбэк `PFS rpc 9 -> EE rpc 10`.
- **GS (`src/hw/gs.cpp`)**:
  - Откачены ошибочные незакоммиченные правки блендинга альфы (на железе PS2 GS альфа назначения не блендится, пишется `As`) и полярности `PABE` (бленд при бите 7 `As == 1`, сверено с `GSDrawScanline.cpp` PCSX2).
  - Добавлены аппаратная **билинейная фильтрация текстур (`TEX1.MMAG`/`MMIN`)** с 4-битными весами `lerp16_4` и сдвигом `-0.5` текселя (исчезли квадраты лайтмапов и bloom), **16-битный дизеринг `DTHE`/`DIMX`** и ограничение `zval >= 0`.
- **Универсальная подсистема звука PS2 (`src/audio.h`, `src/audio.cpp`, `pc/audio_out.h`, `pc/audio_out.cpp`, `src/system.cpp`, `pc/main.cpp`, `pc/autotest.cpp`, `switch/main.cpp`)**:
  - В программное ядро SPU2 добавлены **AutoDMA** (`sceSdBlockTrans`, чередование блоков 512Б L / 512Б R, 48 кГц стерео PCM) и универсальный слой `libsd` (`audio::sd_*`).
  - Добавлено 4 МБ зеркало `sif.iop_ram` для всех EE→IOP SIF DMA, точное тактирование `audio::render` на каждом VBlank и стандартный сервис **`SDRDRV` (`SID 0x80000701`)**.
  - Поверх общего `audio::sd_*` подключены `SOUNDSYS` (*The Getaway*) и `DARE_RE.IRX` (*Splinter Cell*: исправлена ошибка `put_u32` со смещением 64 на `rpc 0`/`2`/`5`, возврат 24 голосов на `rpc 2`, 1 МБ на `rpc 5`, стек из 8 команд `rpc 6`/`7` + 292-байтный статус `g_stVoicesDataReturned`, загрузка в SPU2 `0x80010006` и потоковый звук видеороликов `ssMov*`).
  - Подключён вывод 48 кГц стерео PCM в реальном времени на PC (`Win32 waveOut` / `winmm.lib`) и на Nintendo Switch (`libnx audout`), а также `--audio-dump <wav>` и аудио-метрики в `manta_autotest`.
- **Инструменты и исправления (`pc/main.cpp`, `pc/autotest.cpp`, `tests/e2e.py`)**:
  - Убран модальный `MessageBoxW` при `--no-window` (исправил таймаут `disc_image_errors`).
  - В `manta_autotest` добавлена поддержка аналоговых стиков (`lx/ly/rx/ry`) в `--pads`.
  - В `tests/e2e.py` добавлен регрессионный тест `r5900_fpu_cop0_trap`.
- **Проверенные результаты**:
  - Сборка PC (`pc/build.bat msvc`: `manta.exe`, `Manta.exe`, `manta_autotest.exe`) — ок; сборка Nintendo Switch (`switch/manta.nro`, AArch64 static recompiler) — ок (`6.93 МБ`).
  - `tests/e2e.py`: **15/15 PASS**.
  - ***Splinter Cell*** (`sc_play_count`, 8305 кадров, 31.1 fps): 3D-графика Сэма, ангара, крыши, лайтмапов и bloom полностью починена; ожили `DeltaTime`, радиодиалог («LAMBERT - Alright Sam…» → «FISHER - Hi there.» → калибровка камеры) и управление правым стиком (`diff = 87.33%` / `86.58%`); звук: 5 065 767 ненулевых сэмплов, `peak = 14 919`, `lag1 = 0.9857`, `stereo = 0.9823`.
  - ***The Getaway: Black Monday*** (`gbm_audio1`, 2005 кадров, 28.4 fps): белый экран первой 3D-сцены исчез — полноценная 3D-катсцена (балкон, тени, оружие, здания, до 21 747 цветов); звук AutoDMA: 423 928 ненулевых сэмплов, `peak = 10 404`, `lag1 = 0.9989`, `stereo = 0.9776`.
  - ***The Getaway (USA)*** (`getaway5`): пройден `TRAP` на кадре 0, пройдена загрузка `SIO2MAN.IRX`, загружены `PACK_EE.PAK`, `groups.dat`, `menusound1.pak` (`PFS rpc 9`); следующий шаг — ответ 512-байтного буфера `SID 0x00012345` в потоке 6 (`0x00267b60`).

## Обновление 02.01.2027 (ранняя диагностика)

- **GS: альфа-блендинг**: результат альфы теперь считается той же формулой, что и цвет
  (`Ad' = ((A - B) * C >> 7) + D` с As/Ad вместо Cs/Cd), а не копируется из источника. Сверено с
  `GSDrawScanline.cpp` (PCSX2). Раньше альфа назначения не менялась при blend, что ломало
  цепочки, читающие альфу буфера (пост-обработка, многослойные бленды).
- **GS: PABE** был инвертирован: по железу при PABE=1 пиксели с битом 7 альфы источника = 1 пишутся
  без бленда; теперь так во всех путях (общий, `fill_flat`, `sprite_fast`, `sprite_decal`).
-   Зеркало `tests/research/replay.py` обновлено так же; на трассе кадра 7495 Splinter Cell кадр
  не изменился (эта игра в этой сцене не зависит от альфы назначения).
- **Проверки**: PC-сборка (`pc/build.bat msvc`) — ок; e2e 14/14; Splinter Cell (автотест, 15000 кадров,
  `tests/research/gfx3`): брифинг → двор с Сэмом и HUD (кадр 7500) → главное меню/LOAD GAME/пауза
  (9000–11000) → возврат в сцену (12000+) — как и до правки, попиксельно совпадает с `gfx2`.
- **Диагностика кадра 7500 (02.01.2027)**: снят живой VRAM из автотеста (`--vram`, `tests/research/v75`,
  `tests/research/v495`). Проверено: `gs_present` верно берёт PSM из DISPFB (5 бит, 0x0A = CT16S),
  показ идёт из буфера базы 0 (CT16S), а сцена рисуется в 0x80000 и копируется в базу 0 (R00).
  Буфер 0x80000 после копирования перезаписывается загрузками текстур (в дампе на 7495/7500 там
  мусор), а CLUT8-текстуры (стены, дымка) грузятся внутри кадра — поэтому оффлайн-replay этой
  трассы даёт «шахматку» вместо стен (не хватает состояния VRAM на момент отрисовки).
  Оффлайн-выводы по дымке/крыше из replay считать недействительными; показываемый кадр —
  настоящий рендер живого GS (тёмный верх и Сэм спереди — реальный дефект нашей эмуляции).
- **Открыто**: модель Сэма в первой сцене (развёрнут/искажён относительно эталона PCSX2), тёмный верх
  кадра вместо светлой крыши ангара, нет радиодиалога «FISHER - Hi there.». Следующий шаг —
  дамп VRAM на момент отрисовки (хук по PRIM/вызову draw перед первым примитивом кадра) либо
  трассировка входов/выходов VU1-программы скининга персонажа (entry 0x13) и сверка с эталоном.

## Обновление 31.12.2026

- **Splinter Cell**: загрузка через DI-архив (`DARE`), ролик и выход к титрам на PC (см. `tests/research/auto_verify/`).
- **Цветопередача**: исправлен синий канал в 16-битном `gs_present` (`>> 7` вместо `>> 9`).
- **Скорость**: быстрые пути спрайтов/треугольников GS, оптимизации IPU, NEON-сглаживание, `-O3 -flto` в NRO.
- **Управление на Switch**: раскладка по умолчанию «по букве» (A = Cross/подтверждение, B = Circle/отмена);
  старые `settings.ini` без версии автоматически переводятся на неё; ввод принимается с любого слота
  контроллера (`padInitializeAny`), в лог пишется состояние подключения и раскладка.
- **OpenGL-рендереры вывода**: на PC добавлен WGL/OpenGL backend (`pc/gl_renderer.cpp`)
  с аппаратным масштабированием/фильтрацией кадра GS, выбором в меню Video → Renderer,
  опцией `--renderer software|opengl` и сохранением в `manta.ini`; на Switch добавлен
  EGL/OpenGL ES 2 backend (`switch/gl_renderer.cpp`) с рендером текстурированного квада
  и fps-оверлея; оба автоматически откатываются на программный вывод при недоступности
  OpenGL. Внутренний растеризатор GS остаётся программным; OpenGL отвечает за показ кадра.
- **NRO**: `switch/manta.nro` пересобран 31.12.2026; проверка на физической консоли — за пользователем.

## Текущий статус (30.12.2026)

- **Прогресс**: *The Getaway: Black Monday* (USA) на PC проигрывает вступительный ролик, открывает
  главное меню, принимает ввод и запускает новую игру. Первая сцена на движке отправляет примитивы
  (к кадру 1650 — 379 тыс.), но кадр полностью белый.
- **Последние исправления**: VU1 — переключение TOP/TOPS/DBF по MSCAL/MSCNT, `OFFSET` ставит
  TOPS=BASE, XGKICK разбирает FLG (2 бита) и NREG (4 бита) и идёт до EOP. До этого пакет с событием
  GS терялся, и игра вечно ждала в цикле `0x251140`.
- **Сделано раньше в этой версии**: IPU, новый GS с реальной раскладкой VRAM, ввод, настройки PC и
  Switch, протокол звукового модуля, индекс паков `SceeWhPk`, период VBlank 2 460 060 циклов.
- **Проверки (30.12.2026)**: сборка PC; e2e 14/14; JIT parity 19/19; `frontend_test` проходит; NRO
  собирается. На консоли текущая сборка не запускалась.

### Где остановились и как продолжить

Работа приостановлена на белом кадре первой сцены.

**Что известно** (кадр 1400, New Game):

- Сцена рисует только 5 групп треугольников одного объекта, фона нет. В первых четырёх группах
  (546, 650, 514 и 282 примитива) все вершины попадают в один пиксель (400,-218), цвет везде 10,10,10.
- Кадр очищается цветом 120,122,139, а bloom несколько раз усиливает и прибавляет его, поэтому всё
  становится белым. То есть белый цвет, вероятно, следствие пустой сцены, а не ошибка bloom.
- Матрицы, позиция объекта и целочисленные вершины приходят в VU1 ненулевыми.
- В `src/vu.cpp` добавлена модель конвейера (FMAC, FDIV, EFU, флаги, чтение регистров парой, VI в
  ветвлениях). Отрисовку кадра 1400 она не изменила; отдельных тестов на неё пока нет.

**Что проверить дальше:**

1. Микропрограмма VU1 по адресу 0: масштаб вершин `vf12` читается из TOP+1 (3.9e-5, 2.49e-4,
   3.12e-4), умножение на матрицу идёт в 0x1D–0x23, цикл вершин — 0xAB–0xC6. Проверить диапазон
   вершин (V3-16, TOP+0x92) и решить, объект действительно мал или масштаб неверен.
2. Почему не рисуется остальная сцена: команды отсечения в начале программы (`FMAND` + `IBGTZ`) или
   игра сама её не отправляет (камера, данные катсцены, позиция потока звука).
3. Сравнить кадры 1400–1700: меняются ли камера и набор объектов.

**Инструменты** лежат в `tests/research/session/` (папка в `.gitignore`, только на этом компьютере):
`multi.bat` и `gsdbg.bat` собирают диагностику, `gsdbg` с `GSF=1400` пишет `draws.txt`, `vif.txt` и
`vu1_NN.bin`; `vudis.py` — дизассемблер VU, `eedis.py` — EE, `msheet.py` — лист кадров. Сценарий кнопок
для New Game: `MANTA_PAD_SCRIPT=1000-1006:0008;1100-1106:4000;1200-1206:4000;1300-1306:4000`.

## Что готово (базовая версия 0.1.0)

- **Ядро EE (R5900)**: эталонный интерпретатор (`src/ee/step.cpp`, `mmi.cpp`, `cop2.cpp`)
  и статический рекомпилятор MIPS → AArch64 (`src/ee/translate.cpp`): базовые блоки,
  открытая хеш-таблица `PC → смещение`, инлайн целочисленных ALU/сдвигов/ветвлений/
  загрузок-сохранений RDRAM, C++-хелперы для FPU/MMI/COP2/сисколлов, сцепление блоков
  через `ee_jit_next`.
- **Память и периферия**: RDRAM 32 МБ, scratchpad, VU0/VU1, BIOS aperture; DMAC
  (VIF0/VIF1/GIF/SPR/IPU, SIF HLE), VIF UNPACK (S/V2/V3/V4, включая V4-5, маски,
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
    темп ~60 Гц, `+` и `−` вместе — вернуться в меню, `X` в меню — настройки, `appletMainLoop`, лог в `sdmc:/manta/manta.log`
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
| Реальные розничные образы PS2 | *The Getaway: Black Monday* (USA): ролик, меню, запуск новой игры; первая сцена белая |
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
- В `gs_reset()` `prmodecont = 1`: атрибуты берутся из PRIM, пока программа не выберет PRMODE.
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

1. **Первая сцена *The Getaway***: выяснить, почему кадр белый, и дойти до игрового процесса.
   Инструменты: `tests/diag_getaway.cpp` (`stopframe`, `pcsample`, `watch`, `rundump`).
2. **Switch**: проверить на консоли текущую сборку, ввод, экран настроек и скорость.
3. **Звук**: SPU2 и вывод звука. Сейчас команды SOUNDSYS и 989snd только отслеживаются.
4. **Карта памяти и GS**: сохранения; mipmap, DIMX, SCANMSK; рендер в повышенном разрешении.
5. **Образы дисков**: проверить другие розничные ISO/UDF-образы; при необходимости —
   multi-extent ISO9660, Rock Ridge/Joliet, UDF Type 2/virtual/sparable/metadata, VAT,
   `.cso/.chd`, CDVD/TOC.
6. **Ядро/CPU**: инвалидация трансляций при самопереписывании кода, больше сисколлов,
   `_ExecPS2`/`LoadExecPS2` (в т.ч. argv), кэши/MMU/TLB, точность таймеров.
7. **VIF/VU/DMAC**: покрыть тестами остальные форматы UNPACK, маски, MPG/DIRECT,
   обратные направления DMA, VU-конвейерные задержки; SIF/IPU.
8. **Фронтенд Switch**: не-ASCII имена (сейчас `?`), безопасное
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
- `src/hw/dmac.cpp`, `vif.cpp`, `gif.cpp`, `gs.cpp`, `ipu.cpp` — периферия, GS и IPU.
- `src/frontend.h` — настройки и масштабирование; `src/pfs_pack.h` — индекс паков.
- `src/loader/elf.*`, `iso.*` — загрузчики ELF32 и образов ISO9660/UDF/raw 2352 с логированием.
- `pc/main.cpp`, `pc/window.*`, `pc/build.bat` — PC-раннер, окно с настройками и сборка.
- `switch/main.cpp`, `switch/Makefile`, `switch/font8x8.h` — Switch-фронтенд и шрифт.
- `tests/e2e.py`, `tests/mips_asm.py`, `tests/disc_images.py`, `tests/jit_harness.cpp`,
  `tests/jit_parity.py`, `tests/frontend_test.cpp`.
- `README.md`, `docs/design.md`, `LICENSE`, `THIRD_PARTY_LICENSES.md`.
- `build_pc/manta.exe`, `switch/manta.nro` (также `manta.elf`, `manta.nacp`) — артефакты сборки.

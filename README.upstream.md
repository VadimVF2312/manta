# Основа проекта: PS2 Web Recomp

Manta развивается на основе идей и архитектуры открытого проекта **PS2 Web Recomp**.

- Автор: **Samir Nuri**
- Репозиторий: <https://github.com/snuri00/ps2-web-recomp>
- Лицензия: **MIT** (Copyright © 2026 Samir Nuri). Полный текст лицензии сохранён в
  [`third_party/ps2-web-recomp/LICENSE`](third_party/ps2-web-recomp/LICENSE).

## Что взято из PS2 Web Recomp

- Архитектурная основа и ориентир: статическая рекомпиляция кода Emotion Engine, HLE
  ядра и периферии PS2, программный рендер Graphics Synthesizer, HLE-модель IPU и SPU2,
  организация аудиовыхода.
- Таблицы VLC видеодекодера IPU (`src/hw/ipu_tables.hpp`) адаптированы из
  `runtime/src/ipu/tables.hpp` PS2 Web Recomp. В самом PS2 Web Recomp эти таблицы, в свою
  очередь, взяты из эмулятора Play! под лицензией BSD-2-Clause (уведомление сохранено в
  [`third_party/ps2-web-recomp/runtime/src/ipu/NOTICE`](third_party/ps2-web-recomp/runtime/src/ipu/NOTICE)).
- Идеи по работе VU/рекомпилятора и организации аудиовыхода.

На данный момент из исходников PS2 Web Recomp в Manta перенесены только таблицы VLC IPU
(через них — с сохранением уведомления Play!); остальной код Manta написан самостоятельно.
В частности, адаптированное ядро SPU2 из PS2 Web Recomp в текущую версию Manta ещё не
включено.

Manta не является форком веб-сборки и не использует её браузерный стек (WebAssembly,
WebGPU, AudioWorklet): ядро Manta по-прежнему статически транслирует MIPS R5900 в
AArch64 **на самой консоли** и запускает собственные файлы пользователя с SD-карты.

## Уведомление Play! (таблицы видеодекодера)

Таблицы VLC видеодекодера IPU (`src/hw/ipu_tables.hpp`) взяты из эмулятора **Play!**
(Copyright © 2006–2026 Jean-Philip Desjardins) под лицензией BSD-2-Clause — через
`runtime/src/ipu/tables.hpp` проекта PS2 Web Recomp. Уведомление сохранено в исходном
виде в [`third_party/ps2-web-recomp/runtime/src/ipu/NOTICE`](third_party/ps2-web-recomp/runtime/src/ipu/NOTICE).

## Лицензия Manta

Собственный код Manta распространяется по лицензии **EUPL-1.2** — см. [`LICENSE`](LICENSE).
Сторонние компоненты сохраняют свои лицензии; сводка приведена в
[`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md).

## Правовая оговорка

Manta — независимый homebrew-проект. Он **не связан с Sony Interactive Entertainment,
Sony Corporation или правообладателями каких-либо игр**, не одобрен и не спонсируется ими.
В репозитории нет игр, BIOS, ключей, образов дисков или кода PlayStation 2; пользователь
запускает только собственные файлы. «PlayStation 2» и связанные товарные знаки принадлежат
их правообладателям.

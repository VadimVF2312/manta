# Сторонние материалы и лицензии

Manta распространяется по лицензии **EUPL-1.2** (полный текст — в файле [`LICENSE`](LICENSE)).
Ниже перечислены сторонние материалы, упомянутые в репозитории или используемые при сборке.

## PS2 Web Recomp (MIT)

Идейная и архитектурная основа Manta — проект
[PS2 Web Recomp](https://github.com/snuri00/ps2-web-recomp) (Copyright © 2026 Samir Nuri),
распространяемый по лицензии MIT. Из его исходников в Manta адаптированы таблицы VLC
видеодекодера IPU (`src/hw/ipu_tables.hpp`); остальной код Manta самостоятельный. Текст
лицензии и описание заимствований сохранены в
[`third_party/ps2-web-recomp/LICENSE`](third_party/ps2-web-recomp/LICENSE) и
[`README.upstream.md`](README.upstream.md).

```
MIT License

Copyright (c) 2026 Samir Nuri

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## Таблицы IPU из Play! (BSD-2-Clause)

Таблицы VLC видеодекодера (`src/hw/ipu_tables.hpp`) взяты из эмулятора Play!
(Copyright © 2006–2026 Jean-Philip Desjardins) по лицензии BSD-2-Clause — через
`runtime/src/ipu/tables.hpp` проекта PS2 Web Recomp. Исходное уведомление сохранено в
[`third_party/ps2-web-recomp/runtime/src/ipu/NOTICE`](third_party/ps2-web-recomp/runtime/src/ipu/NOTICE):

```
Copyright (c) 2006-2026, Jean-Philip Desjardins
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice,
   this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
```

## Шрифт `switch/font8x8.h`

Файл `switch/font8x8.h` сгенерирован из `font8x8_basic.h` проекта
[font8x8](https://github.com/dhepper/font8x8) (Daniel Hepper, `daniel@hepper.net`),
основанного на общедоступных шрифтах IBM VGA 8×8 Марсела Сондаара (Marcel Sondaar).
Автор проекта font8x8 посвятил свои файлы в общественное достояние (**Public Domain**).
В Manta массив переименован в `kFont8x8` и приведён к виду `static const unsigned char
kFont8x8[128][8]`; сами начертания не изменялись.

## libnx

Switch-сборка (`switch/manta.nro`) компонуется с библиотекой
[libnx](https://github.com/switchbrew/libnx) (Copyright 2017–2018 libnx Authors).
libnx распространяется по лицензии ISC (текст приведён ниже). Исходный код libnx в
репозиторий Manta не входит и берётся из установленного devkitPro.

```
Copyright 2017-2018 libnx Authors

Permission to use, copy, modify, and/or distribute this software for any purpose with or
without fee is hereby granted, provided that the above copyright notice and this permission
notice appear in all copies.

THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES WITH REGARD TO
THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS. IN NO EVENT
SHALL THE AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR
ANY DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF
CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE
OR PERFORMANCE OF THIS SOFTWARE.
```

## devkitPro / devkitA64

Для сборки NRO используются devkitPro, devkitA64 (GCC для AArch64), newlib и switch-tools.
Они не входят в исходники Manta; условия распространения смотрите в самих пакетах
devkitPro. Аналогично PC-сборка использует MSVC (Visual Studio) и стандартную библиотеку
Windows.

## Идеи и справочные материалы

- [Cachalote](https://github.com/Olmectron/cachalote) (Olmectron) — идейный вдохновитель
  проекта (статическая рекомпиляция консольного кода для запуска на самой консоли).
  Код Cachalote в Manta не копировался.
- [ps2tek](https://psi-rockin.github.io/ps2tek/) (PSI-Rockin) — публичная документация по
  оборудованию PlayStation 2.
- [PCSX2](https://github.com/PCSX2/pcsx2) и [ps2sdk](https://github.com/ps2dev/ps2sdk) —
  открытые реализации, использованные как справочник по наблюдаемому поведению
  оборудования и ядра (GIF, VIF, GS, таймеры, потоки, сисколлы). Исходный код Manta
  написан с нуля (clean-room) и не содержит скопированных файлов этих проектов.

PlayStation 2 и связанные товарные знаки принадлежат их правообладателям. Manta не
содержит игр, BIOS, ключей или образов PlayStation 2; пользователь запускает только свои
файлы.

# Сторонние материалы и лицензии

Manta распространяется по лицензии **EUPL-1.2** (полный текст — в файле [`LICENSE`](LICENSE)).
Ниже перечислены сторонние материалы, упомянутые в репозитории или используемые при сборке.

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

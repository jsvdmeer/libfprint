# libfprint with Goodix 53xd support

[![CI](https://github.com/jsvdmeer/libfprint/actions/workflows/ci.yml/badge.svg?branch=goodix53xd)](https://github.com/jsvdmeer/libfprint/actions/workflows/ci.yml?query=branch%3Agoodix53xd)
[![License: LGPL v2.1+](https://img.shields.io/badge/license-LGPL--2.1%2B-blue)](COPYING)

[libfprint](https://fprint.freedesktop.org/) with a working driver for the
**Goodix 53xd** fingerprint sensor (`27c6:538d`, e.g. in Dell and HP laptops),
packaged for Ubuntu 24.04 / Linux Mint 22.

## Features

- Reliable finger detection: no phantom touches, finger-off detected.
- A correlation matcher made for the small 53xd sensor (the standard NBIS
  matcher cannot match it).
- Works with the normal `fprintd`, `libpam-fprintd` and
  [fingerprint-unlock](https://github.com/jsvdmeer/fingerprint-unlock).
- Also contains the other community goodixtls drivers (511, 52xd).

## Install

```bash
sudo add-apt-repository ppa:jsvdmeer/fingerprint
sudo apt install libfprint-2-2 fprintd
```

Then enroll again (`fprintd-enroll` or the
[fingerprint-unlock](https://github.com/jsvdmeer/fingerprint-unlock) app):
prints from other drivers do not work with this matcher.

Not for laptops that need a proprietary "TOD" driver (`libfprint-2-tod1-*`):
this build cannot load those.

## Build from source

```bash
sudo apt install build-essential debhelper devscripts equivs
sudo mk-build-deps --install --remove debian/control
dpkg-buildpackage -us -uc -b
sudo apt install ../libfprint-2-2_*.deb ../gir1.2-fprint-2.0_*.deb
```

Or just the library: `meson setup build && ninja -C build && meson test -C build --suite unit-tests`.

## Branches

- `goodix53xd`: driver + Debian packaging (this branch)
- `fix/53xd-finger-detect`: only the driver changes, on top of
  [djnz00/libfprint](https://github.com/djnz00/libfprint)

Upstream libfprint documentation: [README-libfprint.md](README-libfprint.md).

## License

[LGPL-2.1-or-later](COPYING)

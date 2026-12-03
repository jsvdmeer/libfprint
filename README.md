# libfprint with Goodix 53xd support

[![CI](https://github.com/jsvdmeer/libfprint/actions/workflows/ci.yml/badge.svg?branch=goodix53xd)](https://github.com/jsvdmeer/libfprint/actions/workflows/ci.yml?query=branch%3Agoodix53xd)
[![License: LGPL v2.1+](https://img.shields.io/badge/license-LGPL--2.1%2B-blue)](COPYING)

[libfprint](https://fprint.freedesktop.org/) with a driver for the
**Goodix 53xd** fingerprint sensor (`27c6:538d`), packaged for Ubuntu 24.04 /
Linux Mint 22.

## Features

- Goodix 53xd finger detection and matching
- Works with `fprintd`, `libpam-fprintd` and [fingerprint-unlock](https://github.com/jsvdmeer/fingerprint-unlock)
- Includes the goodixtls 511 and 52xd drivers

## Install

```bash
sudo add-apt-repository ppa:jsvdmeer/fingerprint
sudo apt install libfprint-2-2 fprintd
```

Enroll your fingers again after installing.

Not compatible with TOD drivers (`libfprint-2-tod1-*`).

## Build from source

```bash
sudo apt install build-essential debhelper devscripts equivs
sudo mk-build-deps --install --remove debian/control
dpkg-buildpackage -us -uc -b
sudo apt install ../libfprint-2-2_*.deb ../gir1.2-fprint-2.0_*.deb
```

Or just the library: `meson setup build && ninja -C build && meson test -C build --suite unit-tests`.

## Branches

- `goodix53xd`: driver and Debian packaging
- `fix/53xd-finger-detect`: driver only, based on [djnz00/libfprint](https://github.com/djnz00/libfprint)

Upstream README: [README-libfprint.md](README-libfprint.md)

## License

[LGPL-2.1-or-later](COPYING)

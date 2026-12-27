// SPDX-License-Identifier: GPL-3.0-or-later
// Version of the receivers for ESP-01S, D1 mini and ESP32. It is defined only here; the tag in git has the same name. See ../doc/releases.md
#pragma once
#define ELRS_RX_VERSION "hx-1.0.0"                       // "hx-1.0.0-rc1" for a release candidate
// What follows it is written by ../tools/version.py in a PlatformIO build: nothing for a release, or the commit
#if __has_include("build/version_suffix.h")
#include "build/version_suffix.h"
#else
#define ELRS_RX_SUFFIX "-source"
#endif

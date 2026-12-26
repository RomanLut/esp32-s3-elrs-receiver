# SPDX-License-Identifier: GPL-3.0-or-later
"""gen_tables.py : writes lora_tables.h (SF6 chirp, 64-point FFT twiddles)."""
import os
import numpy as np
c = np.exp(-1j * np.pi * (np.arange(64)**2 / 64 - np.arange(64))); w = np.exp(-2j * np.pi * np.arange(48) / 64)
r = lambda a: ",".join(str(int(v)) for v in a)
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lora_tables.h"), "w") as f:
    f.write("// SPDX-License-Identifier: GPL-3.0-or-later\n// made by gen_tables.py\n#pragma once\n#include <stdint.h>\n#ifndef L_FLASH\n#define L_FLASH\n#define L_FLASH16(p) (*(p))\n#endif\n")
    for n, a in (("L_CH", c), ("L_TW", w)):
        f.write(f"static const int16_t {n}[{len(a)}][2] = {{" + ",".join(f"{{{round(v.real * 4096)},{round(v.imag * 4096)}}}" for v in a) + "};\n")
    f.write("static const int16_t L_UP[8][64][2] = {" + ",\n    ".join("{" + ",".join(f"{{{round(v.real * 4096)},{round(v.imag * 4096)}}}" for v in c * np.exp(-2j * np.pi * r / 8 * np.arange(64) / 64)) + "}" for r in range(8)) + "};   // with r/8 bin removed\n")
    f.write("static const uint8_t L_REV[64] = {" + r([int(f"{i:06b}"[::-1], 2) for i in range(64)]) + "};\n")
    f.write("static const int16_t L_SIN[257] L_FLASH = {" + r(np.round(4096 * np.sin(2 * np.pi * np.arange(257) / 1024))) + "};      // a quarter of a turn\n")

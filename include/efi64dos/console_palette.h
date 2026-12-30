// SPDX-License-Identifier: MIT
#pragma once

static const unsigned kVgaPalette[16] = {
    0x00000000, // 0: Black
    0x000000AA, // 1: Blue
    0x0000AA00, // 2: Green
    0x0000AAAA, // 3: Cyan
    0x00AA0000, // 4: Red
    0x00AA00AA, // 5: Magenta
    0x00AA5500, // 6: Brown
    0x00AAAAAA, // 7: Light Gray
    0x00555555, // 8: Dark Gray
    0x005555FF, // 9: Light Blue
    0x0055FF55, // 10: Light Green
    0x0055FFFF, // 11: Light Cyan
    0x00FF5555, // 12: Light Red
    0x00FF55FF, // 13: Light Magenta
    0x00FFFF55, // 14: Yellow
    0x00FFFFFF  // 15: White
};

// Fixed console palette, in logical RGB order before hardware conversion.
static inline unsigned EdosConsoleRGB(unsigned char index) {
    // ANSI orders red before blue. VGA uses the opposite order.
    static const unsigned char vga[] = {0, 4, 2, 6, 1, 5, 3, 7};
    static const unsigned char cube[] = {0, 95, 135, 175, 215, 255};
    unsigned rgb;
    if (index < 16) rgb = kVgaPalette[vga[index & 7] | (index & 8)];
    else if (index < 232) {
        index -= 16;
        rgb = (cube[index / 36] << 16) | (cube[index / 6 % 6] << 8) | cube[index % 6];
    } else rgb = (8 + 10 * (index - 232)) * 0x010101;
    return rgb;
}

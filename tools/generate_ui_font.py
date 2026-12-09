"""Generate 2-bit coverage ASCII fonts. Requires Pillow and matplotlib.

The generated glyphs derive from DejaVu Sans Mono; see the license in User/tft_graphics.h.
Run from any directory. Only the marked UI font region in tft_graphics.h is
replaced; the legacy font and handwritten rasterizer are preserved.
Firmware builds use the checked-in header directly.
"""
from pathlib import Path
import matplotlib
from PIL import Image, ImageDraw, ImageFont

root = Path(__file__).resolve().parents[1]
fonts = Path(matplotlib.get_data_path()) / 'fonts' / 'ttf'
target = root / 'User' / 'tft_graphics.h'
begin = '/* BEGIN GENERATED UI FONTS */'
end = '/* END GENERATED UI FONTS */'
source = target.read_text(encoding='utf-8')
if source.count(begin) != 1 or source.count(end) != 1:
    raise SystemExit('Expected exactly one UI font region in tft_graphics.h')
prefix, remainder = source.split(begin, 1)
_, suffix = remainder.split(end, 1)
lines = ['/* Generated from DejaVu Sans Mono; license above.',
         ' * 2-bit coverage, four pixels per byte. */']
for name, width, height, size, face in [
    ('small', 12, 16, 16, 'DejaVuSansMono.ttf'),
    ('large', 20, 32, 28, 'DejaVuSansMono.ttf'),
    ('compact', 10, 16, 13, 'DejaVuSansMono.ttf'),
    ('small_bold', 12, 16, 16, 'DejaVuSansMono-Bold.ttf'),
    ('large_bold', 20, 32, 28, 'DejaVuSansMono-Bold.ttf'),
]:
    font = ImageFont.truetype(str(fonts / face), size)
    stride = (width + 3) // 4
    lines.append(f'static const uint8_t tft_ui_{name}[95][{stride * height}] = {{')
    for code in range(32, 127):
        image = Image.new('L', (width, height))
        draw = ImageDraw.Draw(image)
        draw.text(((width - font.getlength(chr(code))) / 2, 0 if size == 13 else -2),
                  chr(code), font=font, fill=255)
        data = []
        for y in range(height):
            for group in range(stride):
                byte = 0
                for bit in range(4):
                    x = group * 4 + bit
                    level = (image.getpixel((x, y)) * 3 + 127) // 255 if x < width else 0
                    byte |= level << (6 - bit * 2)
                data.append(byte)
        lines.append('    {' + ','.join(f'0x{x:02x}' for x in data) + '},')
    lines.append('};')
target.write_text(prefix + begin + '\n' + '\n'.join(lines) + '\n' + end + suffix,
                  encoding='utf-8', newline='\n')

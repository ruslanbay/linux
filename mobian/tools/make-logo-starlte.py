#!/usr/bin/python3 -I
# SPDX-License-Identifier: GPL-2.0
"""make-logo-starlte.py SVG STOCK_LOGO_JPG OUT: the Galaxy S9's boot pictures, after VibeOS's
image/splash/vibeos/make-boot.py (the same librsvg rendering of vibeos-logo.svg, nothing redrawn).

  OUT/boot.png   Plymouth's panel picture (vibeos theme), 1440x2960: the logo on black, centred on the panel
  OUT/logo.png   the logo alone, on black, in a box of whole pixels round its ink (the theme's other-panel fallback)
  OUT/logo.jpg   UP_PARAM's power-on picture: boot.png's own pixels where S-Boot draws logo.jpg, in the stock
                 picture's size, so the logo stays in one place from power-on to the shell

Measured on the SM-G960F (U-Boot's copy of S-Boot's framebuffer): S-Boot draws the 1079x1747 logo.jpg 1:1 at
(180, 1028), centred across but not down; the panel's centre (720, 1480) lies inside it. Size: the S10e's
(VibeOS's choice): its ink is 190 px tall at 1080 px across a 5.8" 2280-line panel (0.05839 mm a pixel); the S9's
5.8" 2960x1440 panel has 0.04476 mm pixels, so 190 x 1.3045 = 248 px.
"""
import io
import sys

import gi

gi.require_version('Rsvg', '2.0')
from gi.repository import Rsvg  # noqa: E402
import cairo  # noqa: E402
from PIL import Image  # noqa: E402

SVG, STOCK, OUT = sys.argv[1:4]
W, H = 1440, 2960
CX, CY = 720, 1480
HEIGHT = 248
JX, JY = 180, 1028                 # where S-Boot puts logo.jpg on the panel
JW, JH = Image.open(STOCK).size
assert (JW, JH) == (1079, 1747), (JW, JH)
assert JX <= CX - 200 and JY <= CY - 200 and JX + JW >= CX + 200 and JY + JH >= CY + 200


def draw_logo(cr, cx, cy, height):
    h = Rsvg.Handle.new_from_file(SVG)
    _, w, hh = h.get_intrinsic_size_in_pixels()
    vp = Rsvg.Rectangle()
    vp.x, vp.y, vp.width, vp.height = 0, 0, w, hh
    ok, r, _ = h.get_geometry_for_layer(None, vp)
    assert ok
    s = height / r.height
    vp = Rsvg.Rectangle()
    vp.width, vp.height = w * s, hh * s
    vp.x = cx - (r.x + r.width / 2) * s
    vp.y = cy - (r.y + r.height / 2) * s
    h.render_document(cr, vp)
    return r.width * s


def to_pil(surf):
    buf = io.BytesIO()
    surf.write_to_png(buf)
    return Image.open(io.BytesIO(buf.getvalue())).convert('RGB')


surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
cr = cairo.Context(surf)
cr.set_source_rgb(0, 0, 0)
cr.paint()
lw = draw_logo(cr, CX, CY, HEIGHT)
im = to_pil(surf)
im.save(f'{OUT}/boot.png', optimize=True)
bw, bh = int(lw) + 4, HEIGHT + 4
ls = cairo.ImageSurface(cairo.FORMAT_RGB24, bw, bh)
lc = cairo.Context(ls)
lc.set_source_rgb(0, 0, 0)
lc.paint()
draw_logo(lc, bw / 2, bh / 2, HEIGHT)
to_pil(ls).save(f'{OUT}/logo.png', optimize=True)
im.crop((JX, JY, JX + JW, JY + JH)).save(f'{OUT}/logo.jpg', 'JPEG', quality=100, subsampling=0,
                                           progressive=False, optimize=False)
g = im.convert('L'); px = g.load()
ys = [y for y in range(H) if any(px[x, y] > 40 for x in range(0, W))]
xs = [x for x in range(W) if any(px[x, y] > 40 for y in range(ys[0], ys[-1] + 1))]
print(f'boot.png {W}x{H}: ink x {xs[0]}..{xs[-1]}, y {ys[0]}..{ys[-1]} (centre {(xs[0] + xs[-1]) / 2:.1f}, '
      f'{(ys[0] + ys[-1]) / 2:.1f}); logo.png {bw}x{bh}; logo.jpg {JW}x{JH} = boot.png at ({JX},{JY})')

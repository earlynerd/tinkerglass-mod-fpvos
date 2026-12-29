"""Bakes assets/osd_fpvos.bin: the flight controller's OSD as fpvOS draws it (gehee/fpvOS kestrel-gnd,
msp/betaflight_glyphs.cpp, GPL-3.0). Their file is compiled against the recording cairo.h here, and its calls are drawn
with pycairo; letters come from the outlines of Chakra Petch SemiBold.

    g++ -std=c++17 -I. -I<kestrel-gnd> -include cmath -o glyphs main.cpp <kestrel-gnd>/msp/betaflight_glyphs.cpp
    python bake.py glyphs        (with --wsl <distro> before it when glyphs is a WSL program)
"""
import gzip
import os, struct, subprocess, sys, cairo
TTF = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'service', 'hud_font', 'ChakraPetch-SemiBold.ttf')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'assets', 'osd_fpvos.bin')
cmd = ['wsl', '-d', sys.argv[2], '-e', sys.argv[3]] if sys.argv[1] == '--wsl' else [sys.argv[1]]
from fontTools.ttLib import TTFont
from fontTools.pens.basePen import BasePen
# cairo does not see a private Windows font, so the text is drawn from the TTF's own outlines
F = TTFont(TTF)
G, CMAP, UPM = F.getGlyphSet(), F.getBestCmap(), F['head'].unitsPerEm
class Path(BasePen):
    def __init__(s, c, x, y, k): BasePen.__init__(s, G); s.c, s.x, s.y, s.k = c, x, y, k
    def pt(s, p): return s.x + p[0] * s.k, s.y - p[1] * s.k
    def _moveTo(s, p): s.c.move_to(*s.pt(p))
    def _lineTo(s, p): s.c.line_to(*s.pt(p))
    def _curveToOne(s, a, b, c): s.c.curve_to(*s.pt(a), *s.pt(b), *s.pt(c))
    def _closePath(s): s.c.close_path()
size = {}
def extents(i, t):
    from fontTools.pens.boundsPen import BoundsPen
    k = size[i] / UPM; x = 0; box = None
    for ch in t:
        g = G[CMAP[ord(ch)]]; bp = BoundsPen(G); g.draw(bp)
        if bp.bounds:
            x0, y0, x1, y1 = bp.bounds; x0 += x; x1 += x
            box = (x0, y0, x1, y1) if not box else (min(box[0], x0), min(box[1], y0), max(box[2], x1), max(box[3], y1))
        x += g.width
    x0, y0, x1, y1 = box or (0, 0, 0, 0)
    return x0 * k, -y1 * k, (x1 - x0) * k, (y1 - y0) * k, x * k, 0.0
def show(c, i, t):
    k = size[i] / UPM; x, y = c.get_current_point() if c.has_current_point() else (0, 0)
    c.new_path()
    for ch in t:
        g = G[CMAP[ord(ch)]]; g.draw(Path(c, x, y, k)); x += g.width * k
    c.fill()
p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
surf, cr, cells = {}, {}, {}
for line in p.stdout:
    a = line.split()
    if a[0] == 'S':
        i = int(a[1]); surf[i] = cairo.ImageSurface(cairo.FORMAT_ARGB32, int(a[2]), int(a[3])); cr[i] = cairo.Context(surf[i])
    elif a[0] == 'E':
        e = extents(int(a[1]), bytes.fromhex(a[2]).decode('latin1') if len(a) > 2 else '')
        p.stdin.write('%f %f %f %f %f %f\n' % tuple(e)); p.stdin.flush()
    elif a[0] == 'D':
        cells[int(a[2])] = (surf[int(a[1])], int(a[3]), float(a[4]))
    else:
        c, op, v = cr[int(a[1])], a[2], a[3:]
        if op == 'show_text': show(c, int(a[1]), bytes.fromhex(v[0]).decode('latin1') if v else '')
        elif op == 'select_font_face': pass
        elif op == 'set_font_size': size[int(a[1])] = float(v[0])
        elif op == 'set_operator': c.set_operator(cairo.OPERATOR_CLEAR if v[0] == '0' else cairo.OPERATOR_OVER)
        elif op == 'set_dash': c.set_dash([float(x) for x in v[1:]], float(v[0]))
        else: getattr(c, op)(*[float(x) for x in v])
p.wait()
print('cells', len(cells), 'exit', p.returncode)

assert p.returncode == 0 and len(cells) == 255
# "FOSD", cell height, then per code 0..255: width, advance in 1/64 pixel, first pixel; then the pixels as ARGB4444
index, pixels = [], bytearray()
for code in range(256):
    s, w, adv = cells.get(code, (None, 0, 0))
    index.append(struct.pack('<HHI', w, round(adv * 64), len(pixels) // 2))
    if s is None:
        continue
    s.flush(); d = s.get_data(); stride = s.get_stride()
    for y in range(54):
        for x in range(w):
            b, g, r, a = d[y * stride + 4 * x:y * stride + 4 * x + 4]
            if a:   # cairo's colours are premultiplied
                r, g, b = (min(255, c * 255 // a) for c in (r, g, b))
            q = [(c * 15 + 127) // 255 for c in (a, r, g, b)]
            pixels += struct.pack('<H', q[0] << 12 | q[1] << 8 | q[2] << 4 | q[3] if q[0] else 0)
open(OUT, 'wb').write(gzip.compress(b'FOSD' + struct.pack('<I', 54) + b''.join(index) + pixels, 9, mtime=0))  # read through zlib
print(len(cells), 'cells,', os.path.getsize(OUT), 'bytes')

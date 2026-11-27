# -*- coding: utf-8 -*-
"""Render board placement + tracks to PNG.

Плата единственная — variants/esp32s3_ruichi158. Геометрия и счётчики берутся из платы.
"""
import io, os, sys
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')
import pcbnew
from PIL import Image, ImageDraw, ImageFont

VAR = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + r'\variants\esp32s3_ruichi158'
PCB = os.path.join(VAR, 'kamaz_leveler_ruichi158.kicad_pcb')
OUT = os.path.join(VAR, 'plots', 'BOARD_routed.png')
b = pcbnew.LoadBoard(PCB)
bb = b.GetBoardEdgesBoundingBox()
X0, Y0 = pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY())
BW, BH = pcbnew.ToMM(bb.GetWidth()), pcbnew.ToMM(bb.GetHeight())
S, PAD = 12.0, 1.0
img = Image.new('RGB', (int((BW + 2 * PAD) * S), int((BH + 2 * PAD) * S + 8 * S)), (255, 255, 255))
d = ImageDraw.Draw(img)
X = lambda v: int((v - X0 + PAD) * S)
Y = lambda v: int((v - Y0 + PAD) * S)
try:
    font = ImageFont.truetype(r'C:\Windows\Fonts\segoeui.ttf', 11)
    fs = ImageFont.truetype(r'C:\Windows\Fonts\segoeui.ttf', 9)
except Exception:
    font = fs = None
COL = {'F': (200, 30, 30), 'B': (30, 80, 200)}


def crt(fp):
    layer = pcbnew.F_CrtYd if fp.GetLayer() == pcbnew.F_Cu else pcbnew.B_CrtYd
    try:
        bx = fp.GetCourtyard(layer).BBox()
        if bx.GetWidth() > 0:
            return (pcbnew.ToMM(bx.GetX()), pcbnew.ToMM(bx.GetY()),
                    pcbnew.ToMM(bx.GetX() + bx.GetWidth()), pcbnew.ToMM(bx.GetY() + bx.GetHeight()))
    except Exception:
        pass
    bx = fp.GetBoundingBox(False, False)
    return (pcbnew.ToMM(bx.GetX()), pcbnew.ToMM(bx.GetY()),
            pcbnew.ToMM(bx.GetX() + bx.GetWidth()), pcbnew.ToMM(bx.GetY() + bx.GetHeight()))


def label_fps():
    # подписи только для крупных посадок (>= 3 мм по обеим осям) — список не держим руками
    n = 0
    for fp in b.GetFootprints():
        x0, y0, x1, y1 = crt(fp)
        if (x1 - x0) >= 3.0 and (y1 - y0) >= 3.0 or fp.GetReference() == 'U7':
            d.text((X(x0) + 2, Y(y0) - 2), fp.GetReference(), fill=COL['F' if fp.GetLayer() == pcbnew.F_Cu else 'B'], font=fs)
            n += 1
    return n

for t in b.GetTracks():
    if t.Type() == pcbnew.PCB_TRACE_T:
        s, e = t.GetStart(), t.GetEnd()
        col = (255, 160, 160) if t.GetLayer() == pcbnew.F_Cu else (160, 190, 255)
        d.line([X(pcbnew.ToMM(s.x)), Y(pcbnew.ToMM(s.y)),
                X(pcbnew.ToMM(e.x)), Y(pcbnew.ToMM(e.y))], fill=col, width=1)
    elif t.Type() == pcbnew.PCB_VIA_T:
        p = t.GetPosition()
        r = 2
        d.ellipse([X(pcbnew.ToMM(p.x)) - r, Y(pcbnew.ToMM(p.y)) - r,
                   X(pcbnew.ToMM(p.x)) + r, Y(pcbnew.ToMM(p.y)) + r], outline=(120, 120, 120))

d.rectangle([X(X0), Y(Y0), X(X0 + BW), Y(Y0 + BH)], outline=(0, 0, 0), width=2)
for fp in b.GetFootprints():
    x0, y0, x1, y1 = crt(fp)
    d.rectangle([X(x0), Y(y0), X(x1), Y(y1)], outline=COL['F' if fp.GetLayer() == pcbnew.F_Cu else 'B'], width=1)
label_fps()

segs = sum(1 for t in b.GetTracks() if t.Type() == pcbnew.PCB_TRACE_T)
vias = sum(1 for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T)
fps = len(b.GetFootprints())
d.text((X(X0), Y(Y0 + BH) + 10),
       'Плата %.1f×%.1f мм: %d футпринтов, %d отрезков + %d переходов (2 слоя).' % (BW, BH, fps, segs, vias),
       fill=(60, 60, 60), font=font)
img.save(OUT)
print('saved', OUT, img.size, 'fps', fps, 'segments', segs, 'vias', vias)

# -*- coding: utf-8 -*-
"""Production export for the Kamaz Leveler board (2 layers, user placement).

Единственная плата проекта — variants/esp32s3_ruichi158 (60 x 85,5, RUICH 15-8).
Пути считаются от расположения скрипта, чтобы не держать устаревшие абсолютные пути.
"""
import io
import os
import subprocess
import sys
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')
KC = r'C:\Program Files\KiCad\10.0\bin\kicad-cli.exe'
HW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VAR = os.path.join(HW, 'variants', 'esp32s3_ruichi158')
PCB = os.path.join(VAR, 'kamaz_leveler_ruichi158.kicad_pcb')
SCH = os.path.join(VAR, 'kamaz_leveler_ruichi158.kicad_sch')
OUT = os.path.join(VAR, 'production')
for sub in ('gerber', 'drill'):
    os.makedirs(os.path.join(OUT, sub), exist_ok=True)

LAYERS2 = 'F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts'


def run(args):
    r = subprocess.run(args, capture_output=True, text=True, encoding='utf-8', errors='replace')
    ok = r.returncode == 0
    print(('OK  ' if ok else 'FAIL') + ' ' + os.path.basename(args[2] if len(args) > 2 else args[0]))
    if not ok:
        print('   ', (r.stderr or r.stdout)[-400:])
    return ok


run([KC, 'pcb', 'export', 'gerbers', '-o', os.path.join(OUT, 'gerber'),
     '--layers', LAYERS2, '--no-protel-ext', PCB])
run([KC, 'pcb', 'export', 'drill', '-o', os.path.join(OUT, 'drill'), '--format', 'excellon',
     '--drill-origin', 'absolute', '--excellon-units', 'mm', '--excellon-separate-th',
     '--generate-map', '--map-format', 'pdf', PCB])
run([KC, 'pcb', 'export', 'pos', '-o', os.path.join(OUT, 'pos.csv'), '--format', 'csv',
     '--units', 'mm', '--side', 'both', '--use-drill-file-origin', PCB])
run([KC, 'pcb', 'export', 'step', '-o', os.path.join(OUT, 'board.step'), PCB])
run([KC, 'pcb', 'export', 'pdf', '-o', os.path.join(OUT, 'board.pdf'), '--layers', LAYERS2, PCB])
run([KC, 'pcb', 'export', 'stats', '-o', os.path.join(OUT, 'board_stats.txt'), PCB])
run([KC, 'sch', 'export', 'pdf', '-o', os.path.join(OUT, 'schematic.pdf'), SCH])
run([KC, 'sch', 'export', 'bom', '-o', os.path.join(OUT, 'BOM.csv'), SCH])
print('\n--- files ---')
for root, dirs, files in os.walk(OUT):
    for f in sorted(files):
        p = os.path.join(root, f)
        print('%-42s %9d' % (os.path.relpath(p, OUT), os.path.getsize(p)))

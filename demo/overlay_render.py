import cairocffi as cairo, os, re

OFF = 8.70          # video time of `b s` (from motor-start sound)
FPS = 30
DUR = 26.304
W, H = 940, 330
FONT = "Noto Sans CJK TC"

def t(s):
    h, m, x = s.split(':'); return int(h)*3600 + int(m)*60 + float(x)

L = open('../logs/2026-12-25/MVP_H6b_VIB_20261225.log', encoding='utf-8').read().splitlines()
T0 = t('03:24:59.009')
live = {}; wins = []; bs = []
for l in L:
    if '| A2,LIVE,' in l:
        d = dict(p.split('=', 1) for p in l.split('| ', 1)[1].split(',') if '=' in p)
        tt = t(l[:12]) - T0
        if 0 < tt < 30: live[d['a2_window']] = (tt, d['decision'])
    elif 'B| REAL_PI_H6B' in l:
        tt = t(l[:12]) - T0
        if -1 < tt < 30:
            d = dict(p.split('=', 1) for p in l.split('| ', 1)[1].split(',') if '=' in p)
            bs.append((tt, int(d['state']), float(d['rpm'])))
for l in L:
    if '| #OF,' in l:
        p = l.split('| ', 1)[1].split(',')
        if p[1] in live:
            tt, dec = live[p[1]]
            wins.append((tt, float(p[2]), float(p[3]), float(p[4]), dec))
wins.sort()

DERATE, FAULT, ALARM = 11.05, 13.61, 20.0 - OFF
X0, X1, YMAX = 8.5, DUR - OFF, 0.8
LIVE = 8.79
RMAX = 300.0
px0, px1, py0, py1 = 62, W - 20, 104, H - 58   # plot area

def xp(tl): return px0 + (tl - X0) / (X1 - X0) * (px1 - px0)
def yp(v): return py1 - min(v, YMAX) / YMAX * (py1 - py0)
def yr(r): return py1 - min(r, RMAX) / RMAX * (py1 - py0)

COL = {'X': (1.0, 0.42, 0.42), 'Y': (0.45, 0.9, 0.45), 'Z': (0.35, 0.7, 1.0)}
STATE = {0: '待機', 1: '啟動中', 2: '正常運轉', 3: '正常運轉（觀察中）', 4: '降載運轉', 5: '保護停機'}
DEC = {'NORMAL': '正常', 'PENDING_WARNING': '疑似異常', 'WARNING': '異常', 'UNKNOWN': '—（未運轉）'}

def text(c, s, x, y, size, rgb=(1, 1, 1), bold=False):
    c.select_font_face(FONT, cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    c.set_font_size(size); c.set_source_rgb(*rgb); c.move_to(x, y); c.show_text(s)

def frame(tv, path):
    tl = tv - OFF
    s = cairo.ImageSurface(cairo.FORMAT_ARGB32, W, H); c = cairo.Context(s)
    if tl < 0:
        s.write_to_png(path); return
    c.set_source_rgba(0, 0, 0, 0.66); c.rectangle(0, 0, W, H); c.fill()
    text(c, '三軸振動 RMS（m/s²）', 18, 38, 30, bold=True)
    b = [x for x in bs if x[0] <= tl]
    st, rpm = (b[-1][1], b[-1][2]) if b else (0, 0.0)
    if st == 5 and rpm < 5: rpm = 0.0
    scol = (1, 0.45, 0.45) if st == 5 else (1, 0.8, 0.3) if st == 4 else (1, 1, 1)
    text(c, f'馬達：{STATE.get(st, "")}  {rpm:5.1f} rpm', 18, 78, 24, scol)
    wv = [w for w in wins if w[0] <= tl]
    if wv:
        last = wv[-1]
        dcol = (1, 0.45, 0.45) if last[4] == 'WARNING' else (1, 0.8, 0.3) if last[4] == 'PENDING_WARNING' else (0.85, 0.85, 0.85)
        text(c, f'診斷：{DEC.get(last[4], last[4])}', 560, 78, 24, dcol)
        for i, k in enumerate('XYZ'):
            text(c, f'{k} {last[1 + i]:.3f}', 420 + i * 170, 38, 26, COL[k], bold=True)
    else:
        text(c, '診斷：等待 LIVE', 560, 78, 24, (0.85, 0.85, 0.85))
    # axes
    c.set_source_rgba(1, 1, 1, 0.35); c.set_line_width(1)
    for v in (0, 0.2, 0.4, 0.6, 0.8):
        c.move_to(px0, yp(v)); c.line_to(px1, yp(v)); c.stroke()
        text(c, f'{v:.1f}', 18, yp(v) + 7, 18, (0.8, 0.8, 0.8))
    for sec in range(9, int(X1) + 1, 2):
        text(c, f'{sec}s', xp(sec) - 12, py1 + 24, 18, (0.8, 0.8, 0.8))
    # event markers
    for te, lab, col in ((DERATE, '降載', (1, 0.8, 0.3)), (ALARM, '鬧鐘響', (0.8, 0.6, 1.0)), (FAULT, '停機', (1, 0.45, 0.45))):
        if tl >= te:
            c.set_source_rgba(*col, 0.9); c.set_line_width(1.5); c.set_dash([5, 4])
            c.move_to(xp(te), py0); c.line_to(xp(te), py1); c.stroke(); c.set_dash([])
            text(c, lab, xp(te) - (70 if lab == '切LIVE' else 46 if lab == '降載' else -6), (py1 - 10) if lab == '切LIVE' else (py0 + 20), 20, col)
    # rpm line (Board B telemetry)
    bv = []
    if bv:
        c.set_source_rgba(0.95, 0.95, 0.95, 0.85); c.set_line_width(2); c.set_dash([2, 3])
        for j, x in enumerate(bv):
            (c.move_to if j == 0 else c.line_to)(xp(x[0]), yr(x[2]))
        c.stroke(); c.set_dash([])
    # lines
    for i, k in enumerate('XYZ'):
        if not wv: break
        c.set_source_rgb(*COL[k]); c.set_line_width(4 if k == 'Z' else 3)
        for j, w in enumerate(wv):
            (c.move_to if j == 0 else c.line_to)(xp(w[0]), yp(w[1 + i]))
        c.stroke()
        for w in wv:
            c.arc(xp(w[0]), yp(w[1 + i]), 4, 0, 6.3); c.fill()
    text(c, '橫軸：自馬達啟動起（秒）｜數值取自 2026-12-25 03:24 試驗原始 log，後製疊加（對齊誤差約 ±0.3 s）', 18, H - 8, 17, (0.75, 0.75, 0.75))
    s.write_to_png(path)

os.makedirs('ov', exist_ok=True)
n = int(DUR * FPS) + 1
for i in range(n):
    frame(i / FPS, f'ov/{i:04d}.png')
print(n, len(wins))

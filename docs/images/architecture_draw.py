import cairocffi as cairo, math, sys
W, H = 1700, 860
FONT = "Noto Sans CJK TC"
s = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
c = cairo.Context(s)
c.set_source_rgb(1, 1, 1); c.paint()

INK = (0.13, 0.15, 0.18); MUTED = (0.42, 0.45, 0.5)
BLUE = (0.16, 0.42, 0.78); BLUE_BG = (0.91, 0.95, 1.0)
ORG = (0.85, 0.45, 0.10); ORG_BG = (1.0, 0.95, 0.89)
GRN = (0.18, 0.55, 0.34); GRN_BG = (0.92, 0.97, 0.93)
GRY_BG = (0.95, 0.95, 0.96)

def rrect(x, y, w, h, r=14):
    c.new_sub_path()
    c.arc(x + w - r, y + r, r, -math.pi / 2, 0)
    c.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    c.arc(x + r, y + h - r, r, math.pi / 2, math.pi)
    c.arc(x + r, y + r, r, math.pi, 1.5 * math.pi)
    c.close_path()

def box(x, y, w, h, fill, stroke, lw=2, r=14, dash=None):
    rrect(x, y, w, h, r); c.set_source_rgb(*fill); c.fill_preserve()
    c.set_source_rgb(*stroke); c.set_line_width(lw)
    c.set_dash(dash or []); c.stroke(); c.set_dash([])

def text(s_, x, y, size, rgb=INK, bold=False, center=False):
    c.select_font_face(FONT, cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    c.set_font_size(size)
    if center:
        x -= c.text_extents(s_)[4] / 2
    c.set_source_rgb(*rgb); c.move_to(x, y); c.show_text(s_)

def arrow(pts, rgb=INK, lw=2.5, dash=None, head=True):
    c.set_source_rgb(*rgb); c.set_line_width(lw); c.set_dash(dash or [])
    c.move_to(*pts[0])
    for p in pts[1:]:
        c.line_to(*p)
    c.stroke(); c.set_dash([])
    if head:
        (x0, y0), (x1, y1) = pts[-2], pts[-1]
        a = math.atan2(y1 - y0, x1 - x0); L = 14
        c.move_to(x1, y1)
        c.line_to(x1 - L * math.cos(a - 0.4), y1 - L * math.sin(a - 0.4))
        c.line_to(x1 - L * math.cos(a + 0.4), y1 - L * math.sin(a + 0.4))
        c.close_path(); c.fill()

def module(x, y, w, h, title, sub, accent, bg):
    box(x, y, w, h, bg, accent, lw=1.5, r=10)
    text(title, x + w / 2, y + 30, 19, INK, True, True)
    if sub:
        text(sub, x + w / 2, y + 55, 15, MUTED, False, True)

text("MotorGuard 系統架構", 40, 52, 30, INK, True)

# Sensor
module(40, 200, 190, 90, "MPU6050", "三軸加速度計", BLUE, BLUE_BG)

# Board A
AX, AY, AW, AH = 290, 120, 470, 500
box(AX, AY, AW, AH, (0.98, 0.99, 1.0), BLUE, lw=2.5)
text("Board A：診斷", AX + 24, AY + 40, 23, BLUE, True)
text("ESP32-S3", AX + AW - 24 - 90, AY + 40, 16, MUTED)
mx, mw = AX + 30, AW - 60
module(mx, AY + 65, mw, 75, "振動取樣", "約 1 kHz，每 512 點一個分析窗", BLUE, BLUE_BG)
module(mx, AY + 170, mw, 75, "特徵計算", "19 項特徵（三軸 RMS、頻譜等）", BLUE, BLUE_BG)
module(mx, AY + 275, mw, 90, "規則式診斷（R4.8）", "與正常範圍 Profile 比對 → 正常／警告／異常", BLUE, BLUE_BG)
module(mx, AY + 395, mw, 80, "TinyML 決策樹（實驗）", "與規則式並行比較，只輸出到 PC，不參與控制", MUTED, GRY_BG)
cx = AX + AW / 2
arrow([(cx, AY + 140), (cx, AY + 170)], BLUE)
arrow([(cx, AY + 245), (cx, AY + 275)], BLUE)
arrow([(230, 235), (mx, 235)], BLUE)

# Board B
BX, BY, BW, BH = 940, 120, 470, 500
box(BX, BY, BW, BH, (1.0, 0.99, 0.98), ORG, lw=2.5)
text("Board B：控制與保護", BX + 24, BY + 40, 23, ORG, True)
text("ESP32-S3", BX + BW - 24 - 90, BY + 40, 16, MUTED)
nx, nw = BX + 30, BW - 60
module(nx, BY + 65, nw, 75, "PI 轉速控制", "依 Encoder 轉速調整 PWM", ORG, ORG_BG)
module(nx, BY + 170, nw, 75, "GRAFCET 狀態機", "待機 → 啟動 → 運轉 → 降載 → 停機", ORG, ORG_BG)
module(nx, BY + 275, nw, 90, "安全保護", "連續異常：降速 600‰ → 450‰ PWM", ORG, ORG_BG)
text("異常持續或通訊中斷：FAULT 停機鎖定", nx + nw / 2, BY + 355, 15, MUTED, False, True)
module(nx, BY + 395, nw, 80, "遙測", "轉速、電流、電壓、狀態", ORG, ORG_BG)
bx = BX + BW / 2
arrow([(bx, BY + 140), (bx, BY + 170)], ORG)
arrow([(bx, BY + 245), (bx, BY + 275)], ORG)

# A -> B link
ly = AY + 320
arrow([(AX + AW, ly), (BX, ly)], INK, lw=3)
text("MG/1 UART", (AX + AW + BX) / 2, ly - 32, 17, INK, True, True)
text("診斷結果", (AX + AW + BX) / 2, ly - 10, 15, MUTED, False, True)

# Driver + motor
module(1470, 175, 190, 80, "TB6612", "馬達驅動", GRN, GRN_BG)
module(1470, 315, 190, 90, "直流減速馬達", "附 Encoder", GRN, GRN_BG)
module(1470, 470, 190, 80, "INA219", "電流／電壓感測", GRN, GRN_BG)
arrow([(BX + BW, 215), (1470, 215)], GRN)
text("PWM", 1440, 205, 15, MUTED, False, True)
arrow([(1565, 255), (1565, 315)], GRN)
arrow([(1470, 375), (BX + BW, 375)], GRN)
text("轉速", 1440, 365, 15, MUTED, False, True)
arrow([(1470, 510), (BX + BW, 510)], GRN)
text("電流", 1440, 500, 15, MUTED, False, True)

# mechanical vibration path (motor -> sensor), over the top
arrow([(1660, 360), (1685, 360), (1685, 95), (135, 95), (135, 200)], MUTED, lw=2, dash=[8, 6])
text("馬達運轉產生的機械振動", 860, 87, 16, MUTED, False, True)

# PC
box(560, 700, 580, 120, GRY_BG, MUTED, lw=1.5)
text("PC：mg_dual_term.py", 850, 742, 20, INK, True, True)
text("同時記錄兩塊板子的輸出（診斷、TinyML、遙測）", 850, 772, 15, MUTED, False, True)
text("並可下指令啟動／停止", 850, 796, 15, MUTED, False, True)
arrow([(cx, AY + AH), (cx, 760), (560, 760)], MUTED, lw=2, dash=[6, 5])
arrow([(bx, BY + BH), (bx, 760), (1140, 760)], MUTED, lw=2, dash=[6, 5])
text("USB", cx + 12, 670, 15, MUTED)
text("USB", bx + 12, 670, 15, MUTED)

s.write_to_png(sys.argv[1])

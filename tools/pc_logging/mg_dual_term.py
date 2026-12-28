#!/usr/bin/env python3
"""MotorGuard 雙板序列終端（H6a 用）：同時看 Board A 與 Board B、共用 PC 時間戳、全部寫入 log 檔。

用法（Windows）：
    python mg_dual_term.py --a COM4 --b COM5
    python mg_dual_term.py --a COM4 --b COM8 --baud-a 500000     # Board A 為 R4.7-OBS（CR-H6-01 觀測版）時

輸入指令後按 Enter：
    a r    -> 送 'r' 給 Board A      （也可寫成 ar）
    b e    -> 送 'e' 給 Board B      （也可寫成 be）
    x      -> 緊急：送 'x' 給 Board B（停止馬達）
    q      -> 離開程式（不會送任何指令給板子）

開啟序列埠時 DTR/RTS 保持 False，不會讓板子重開機（與 Capture 腳本相同做法）。
本程式只轉送你打的字元，不自動送任何指令；實體 OUTPUT OFF 才是最終保護。
"""
import argparse
import datetime as dt
import os
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("找不到 pyserial：請先執行  python -m pip install pyserial")

BAUD = 115200
lock = threading.Lock()


def stamp():
    return dt.datetime.now().strftime("%H:%M:%S.%f")[:-3]


FULL = False                      # --full：畫面顯示全部（log 檔永遠是全部）
B_KEYS = ("state", "run", "armed", "physical_gate", "output_cmd", "reason", "hal_fault", "peer", "ready")
B_EVERY_S = 1.0                   # Board B 狀態列：狀態不變時，畫面每 1 秒只顯示一行
_b_last = {"t": 0.0, "key": None}
HIGHLIGHT = ("REPLAY_DONE", "BOOT", "MODE", "ERR", "FAULT", "REJECT", "STATUS", "MPUQ", "HEARTBEAT")


def _b_fields(text):
    d = {}
    for part in text.split(","):
        if "=" in part:
            k, v = part.split("=", 1)
            d[k] = v
    return d


def show_on_screen(tag, text):
    if FULL or tag == "PC":
        return True
    if tag == "A":
        if text.startswith("#OLOST"):
            return True                                      # 觀測資料遺失一定要看到
        if text.startswith("#O"):
            return False                                     # CR-H6-01 觀測資料（原始振動、特徵）只寫進 log
        return not text.startswith("TX,DIAGNOSIS")          # 每窗的封包回報只寫進 log
    if tag == "B" and text.startswith(("FIXED_DUTY_REAL", "REAL_PI_")):
        d = _b_fields(text)
        key = tuple(d.get(k) for k in B_KEYS)
        now = time.monotonic()
        if key != _b_last["key"] or now - _b_last["t"] >= B_EVERY_S:
            _b_last["key"], _b_last["t"] = key, now
            return True
        return False
    return True


def short_b(text):
    d = _b_fields(text)
    keep = ("state", "run", "target", "rpm", "mV", "mA", "duty", "armed", "output_cmd", "peer",
            "diag_fresh", "accepted", "reason", "hal_fault", "trial_ms", "trial_timeout",
            "h6b_confirmed", "requal_ms")
    return "B狀態 " + " ".join(f"{k}={d[k]}" for k in keep if k in d)


def emit(log, tag, text):
    ts = stamp()
    line = f"{ts} {tag}| {text}"
    with lock:
        log.write(line + "\n")
        log.flush()
        if show_on_screen(tag, text):
            if not FULL and tag == "B" and text.startswith(("FIXED_DUTY_REAL", "REAL_PI_")):
                print(f"{ts} {tag}| {short_b(text)}", flush=True)
            elif not FULL and tag == "A" and any(h in text for h in ("REPLAY_DONE", "FAULT", "ERR")):
                print(f"{ts} {tag}| >>>>>> {text}", flush=True)
            else:
                print(line, flush=True)


def open_port(port, baud=BAUD):
    s = serial.serial_for_url(port, do_not_open=True)
    s.baudrate, s.timeout = baud, 0.05
    s.dtr = False
    s.rts = False
    s.open()
    return s


def reader(ser, tag, log, stop):
    buf = b""
    while not stop.is_set():
        try:
            chunk = ser.read(512)
        except Exception as e:  # unplugged, etc.
            if not stop.is_set():
                emit(log, tag, f"#PC# 序列埠讀取錯誤：{e}（USB 斷線？）")
            return
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            raw = raw.rstrip(b"\r")
            bad = [i for i, ch in enumerate(raw) if ch > 0x7E or (ch < 0x20 and ch != 0x09)]
            if bad:
                # 開機時 ROM 以 115200 輸出、但 Board A 埠開在 500000：會收到一段亂碼黏在第一行前面。
                # 亂碼（含其中夾雜的 ASCII）另記一行 ~NONASCII，後面的正常訊息照原樣記錄，不讓 BOOT 行被亂碼蓋住。
                cut = bad[-1] + 1
                emit(log, tag, f"~NONASCII,bytes={cut},nonascii={len(bad)}")
                raw = raw[cut:]
                if not raw:
                    continue
            emit(log, tag, raw.decode("ascii"))


def parse(cmd):
    """回傳 (板子, 字元) 或特殊字串；無法辨識回傳 None。"""
    c = "".join(ch for ch in cmd if ch.isprintable()).strip().lower().replace(" ", "").replace("\u3000", "")
    if c == "q":
        return "quit"
    if c == "x":
        return ("B", "x")
    if len(c) == 2 and c[0] in "ab":
        return (c[0].upper(), c[1])
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True, help="Board A 的 COM，例如 COM4")
    ap.add_argument("--b", required=True, help="Board B 的 COM，例如 COM5")
    ap.add_argument("--log", default=None, help="log 檔名（預設自動以時間命名）")
    ap.add_argument("--baud-a", type=int, default=BAUD, help="Board A 鮑率（R4.7-OBS 用 500000）")
    ap.add_argument("--baud-b", type=int, default=BAUD, help="Board B 鮑率（預設 115200）")
    ap.add_argument("--full", action="store_true", help="畫面顯示全部原始訊息（預設精簡；log 檔一律完整）")
    a = ap.parse_args()
    global FULL
    FULL = a.full

    name = a.log or f"H6a_AB_{dt.datetime.now():%Y%m%d_%H%M%S}.log"
    log = open(name, "a", encoding="utf-8")
    try:
        ports = {"A": open_port(a.a, a.baud_a), "B": open_port(a.b, a.baud_b)}
    except Exception as e:
        sys.exit(f"開不了序列埠：{e}\n（Arduino 的序列埠監控視窗要先全部關掉）")

    stop = threading.Event()
    for tag, ser in ports.items():
        threading.Thread(target=reader, args=(ser, tag, log, stop), daemon=True).start()

    emit(log, "PC", f"開始記錄 A={a.a}@{a.baud_a} B={a.b}@{a.baud_b} log={os.path.abspath(name)}")
    emit(log, "PC", "指令：a r / b e / b s / x(=B停止) / q(離開)")
    emit(log, "PC", "畫面為精簡顯示（Board B 每秒一行、狀態改變立即顯示）；log 檔保留全部原始訊息")
    try:
        while True:
            cmd = input()
            p = parse(cmd)
            if p == "quit":
                break
            if p is None:
                emit(log, "PC", f"看不懂「{cmd}」，沒有送出。格式：a r、b e、x、q")
                continue
            board, ch = p
            ports[board].write(ch.encode("ascii"))
            emit(log, "PC", f">>> 送出 '{ch}' 給 Board {board}")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        emit(log, "PC", "結束記錄（沒有送任何指令給板子）")
        stop.set()
        for t in threading.enumerate():
            if t is not threading.current_thread():
                t.join(timeout=0.3)
        for s in ports.values():
            s.close()
        with lock:
            log.close()
        print(f"\nlog 已存在：{os.path.abspath(name)}")


if __name__ == "__main__":
    main()

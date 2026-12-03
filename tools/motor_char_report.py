#!/usr/bin/env python3
"""Báo cáo bài đo động cơ của firmware (Core/Src/motor_char.c).

Xe chạy nối tiếp bài 1 -> 5 (chỉ ghi RAM), xong thì chờ máy tính mở cổng COM ảo USB (USB OTG FS, lớp CDC) và in
CSV: #CH_ALL, rồi mỗi bài 1 khối #CH_BEGIN ... CH,... ... #CH_END, cuối cùng #CH_ALL_END. Script này nhận / đọc CSV,
tính lại từ SỐ ĐẾM ENCODER THÔ: quãng đường, vận tốc, gia tốc, jerk (đạo hàm Savitzky-Golay trên quãng đường, kèm dải
+-2 sigma nhiễu lượng tử 1 đếm), TÁI TẠO vòng PID của firmware (vận tốc PID thấy, P, I, feedforward) rồi đối chiếu
với PWM xe đã ghi, gia tốc kế theo trục chạy, và xuất 1 trang HTML có đồ thị (mở bằng trình duyệt, không cần mạng,
không cần numpy/matplotlib).

Cách dùng:
  python tools/motor_char_report.py                 # Tự dò cổng: cổng USB của STM32, rồi COM1 -> COM10. Chờ xe in
                                                    # (xe in xong rồi thì gửi 1 ký tự xin in lại), lưu
                                                    # tools/logs/char_*.txt, tạo báo cáo
  python tools/motor_char_report.py --port COM5     # Thử COM5 trước; sai thì dò tiếp như trên
  python tools/motor_char_report.py file.txt [-o bao_cao.html]           # mỗi bài 1 mục chi tiết
  python tools/motor_char_report.py a.txt b.txt --compare                # so sánh các lần đo trên cùng đồ thị
"""
import argparse
import datetime
import html
import json
import math
import os
import sys
import time

G_MMS2 = 9806.65
TEST_NAMES = {1: "Encoder (quay tay)", 2: "Quét PWM (kê bánh)", 3: "Bước PWM (kê bánh)", 4: "Bước PWM (trên sàn)",
              5: "PID vận tốc (trên sàn)", 6: "Đi thẳng tốc độ cao (trên sàn, Straight_Test)",
              7: "Độ bám: quay tròn đều (Curve_Test)", 8: "Cua cong 90°: độ chính xác (Curve_Test)",
              9: "Lùi chạm tường sau (Back_Align_Test)", 10: "MPU6500 với 1 tường (Gyro_Wall_Test)"}
SEG_SPEED = 3
ABORTS = {0: "xong", 1: "HỦY (bị khóa: nhấc / va chạm)", 2: "HỦY (quá quãng đường)", 3: "HỦY (thấy tường)",
          4: "HỦY (quá giờ)", 5: "BỎ QUA (xe vẫn bị khóa)", 6: "HỦY (lệch hướng / động cơ / IMU, xem dòng kết quả)", 7: "KHÔNG CHẠM TƯỜNG SAU"}
OUTSIDE = []            # Dòng ngoài các khối (bảng tổng hợp ST_SUM của Straight_Test)


# ===================== Đọc =====================
class Run:
    def __init__(self, src):
        self.src = src
        self.name = os.path.basename(src)
        self.test = 0
        self.test_name = ""
        self.params = {}
        self.segs = []          # (kind, flags, a, b, ticks)
        self.summary = []       # Dòng tóm tắt firmware in kèm
        self.cols = []
        self.rows = {}
        self.n_end = None
        self.sum_end = None
        self.checksum_ok = False


def parse_text(text, src):
    runs, cur = [], None
    for raw in text.splitlines():
        line = raw.strip("\r\n")
        if line.startswith("#CH_BEGIN"):
            cur = Run(src)
            parts = line.split(",", 2)
            cur.test = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 0
            cur.test_name = TEST_NAMES.get(cur.test, parts[2] if len(parts) > 2 else "?")
            continue
        if cur is None:
            if line.startswith("ST_SUM,"):
                OUTSIDE.append(line[len("ST_SUM,"):])
            continue
        if line.startswith("#CH_PARAM,"):
            _, k, v = line.split(",", 2)
            try:
                cur.params[k] = float(v)
            except ValueError:
                cur.params[k] = v
        elif line.startswith("#CH_SEG,"):
            p = line.split(",")
            cur.segs.append(tuple(int(x) for x in p[2:7]))
        elif line.startswith("CH_COLS,"):
            cur.cols = line.split(",")[1:]
            cur.rows = {c: [] for c in cur.cols}
        elif line.startswith("CH,"):
            p = line.split(",")[1:]
            if cur.cols and len(p) == len(cur.cols):
                for c, v in zip(cur.cols, p):
                    cur.rows[c].append(int(v))
        elif line.startswith("#CH_END"):
            p = line.split(",")
            cur.n_end, cur.sum_end = int(p[1]), int(p[2])
            n = len(cur.rows.get("t_ms", []))
            s = 0
            for c in cur.cols[1:]:                       # Mọi cột trừ t_ms, cộng theo 16 bit như firmware
                s += sum(v & 0xFFFF for v in cur.rows[c])
            cur.checksum_ok = (cur.n_end == n) and ((s & 0xFFFFFFFF) == cur.sum_end)
            runs.append(cur)
            cur = None
        elif line.startswith("#CH_ALL"):
            pass
        elif line.strip():
            cur.summary.append(line)
    return runs


def load(paths):
    runs = []
    for p in paths:
        with open(p, encoding="utf-8", errors="replace") as f:
            rs = parse_text(f.read(), p)
        if not rs:
            print("Khong thay du lieu #CH_BEGIN..#CH_END trong", p, file=sys.stderr)
        for r in rs:
            P = r.params
            if r.test in (6, 7, 8, 9, 10):               # Straight / Curve / Back_Align / Gyro_Wall_Test: nhiều lần / bài
                side = "trái" if int(P.get("DIR", 1)) > 0 else "phải"
                if r.test == 6:
                    r.test_name = "Đi thẳng lần %d, trần %.0f mm/s" % (int(P.get("RUN", 0)), P.get("V_CMD", 0))
                elif r.test == 7 and int(P.get("KIND", 1)) == 0:
                    r.test_name = "Lần %d: quay tại chỗ %s (hiệu chỉnh gia tốc kế)" % (int(P.get("RUN", 0)), side)
                elif r.test == 7:
                    r.test_name = "Lần %d: vòng tròn %s R %.0f mm, gia tốc ngang %.0f mm/s²" % (
                        int(P.get("RUN", 0)), side, P.get("GRIP_R_MM", 0), P.get("A_CMD", 0))
                elif r.test == 8:
                    r.test_name = "Lần %d: hình vuông %s, lần %d, cạnh %.0f mm, %d vòng" % (
                        int(P.get("RUN", 0)), side, int(P.get("REP", 1)), P.get("SQ_SIDE_MM", 0), int(P.get("LAPS", 0)))
                elif r.test == 10:
                    if int(P.get("KIND", 1)) == 0:
                        r.test_name = "Lần %d: đứng yên (offset, nhiễu gyro)" % int(P.get("RUN", 0))
                    else:
                        r.test_name = "Lần %d: quay tại chỗ %s %d vòng ở %.0f °/s (lần %d)" % (
                            int(P.get("RUN", 0)), side, int(P.get("TURNS", 1)), P.get("RATE_DPS", 0), int(P.get("REP", 1)))
                else:
                    kind = int(P.get("KIND", 0))
                    r.test_name = "Lần %d: lùi chạm tường%s" % (int(P.get("RUN", 0)), {
                        1: " (giả lệch gyro %+.1f°)" % P.get("INJ_YAW_DEG", 0),
                        2: " (giả lệch vị trí %.0f mm)" % P.get("INJ_POS_MM", 0)}.get(kind, ""))
                r.name = r.test_name if len(paths) == 1 else "%s / %s" % (os.path.basename(p), r.test_name)
            else:
                r.name = "Bài %d – %s" % (r.test, r.test_name) if len(paths) == 1 else "%s / bài %d" % (os.path.basename(p), r.test)
            runs.append(r)
    return runs


def candidate_ports(preferred):
    """Thứ tự thử: cổng chỉ định, cổng USB của STM32 (VID 0x0483, cổng COM ảo CDC), rồi COM1 -> COM10."""
    try:
        import serial.tools.list_ports as lp
        stm = [p.device for p in lp.comports() if p.vid == 0x0483]
    except Exception:
        stm = []
    order, seen = [], set()
    for p in ([preferred] if preferred else []) + stm + ["COM%d" % k for k in range(1, 11)]:
        if p and p.upper() not in seen:
            seen.add(p.upper())
            order.append(p)
    return order, {p.upper() for p in stm}


def try_port(serial, port, probe_s, deadline, say):
    """Mở 1 cổng, chờ khối #CH_ALL trong probe_s giây (im lặng thì gửi 'd' xin xe in lại), có thì đọc tới
    #CH_ALL_END. Trả danh sách dòng, hoặc None nếu không mở được / không phải xe / hết giờ."""
    try:
        # COMx, hoặc URL pyserial (socket://...) để thử. write_timeout: ghi vào cổng Bluetooth đã mất kết nối bị treo
        ser = serial.serial_for_url(port, baudrate=115200, timeout=0.5, write_timeout=1.0)
    except (serial.SerialException, OSError, ValueError) as e:
        msg = str(e)
        if "FileNotFoundError" in msg or "cannot find" in msg:
            say(port, "khong co cong nay")
        elif "PermissionError" in msg or "Access is denied" in msg:
            say(port, "dang bi chuong trinh khac mo (dong terminal / IDE dang giu cong)")
        else:
            say(port, "khong mo duoc: %s" % msg[:90])
        return None
    lines, started, n = [], False, 0
    t_open = t_last = t_req = time.time()
    say(port, "da mo, cho du lieu cua xe%s" % (" (toi khi het gio)" if probe_s >= deadline - t_open else
                                              " %.0f s" % probe_s))
    try:
        while True:
            now = time.time()
            if now > deadline:
                return None
            if not started and now - t_open > probe_s:
                say(port, "khong thay du lieu cua xe")
                return None
            if started and now - t_last > 10.0:
                say(port, "xe ngung in giua chung (%d mau), thu lai" % n)
                return None
            try:
                raw = ser.readline()
            except (serial.SerialException, OSError) as e:
                say(port, "mat ket noi: %s" % str(e)[:60])
                return None
            if not raw:
                if not started and now - t_req > 1.5:   # Im lặng: xe có thể đã in xong (Motor_Char_Poll), xin in lại
                    try:
                        ser.write(b"d")
                    except (serial.SerialException, OSError):
                        pass
                    t_req = now
                continue
            t_last = now
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            if line.startswith("#CH_ALL,"):
                started, lines, n = True, [], 0
                say(port, "XE DANG IN")
            if started:
                lines.append(line)
                if line.startswith("CH,"):
                    n += 1
                    if n % 500 == 0:
                        print("  %d mau" % n, flush=True)
                if line.startswith("#CH_ALL_END"):
                    return lines
    finally:
        ser.close()


def capture(port, timeout_s, outdir, probe_s=4.0):
    """Nhận 1 lần in của xe qua cổng COM ảo USB (CDC) tới #CH_ALL_END. port = None hoặc cổng chỉ định sai: dò lần
    lượt cổng USB của STM32 rồi COM1 -> COM10 (mỗi cổng không phải của STM32 chờ probe_s giây), lặp tới khi hết giờ.
    Cổng của STM32 được chờ tới hết giờ: xe còn đang chạy bài thì chưa in."""
    try:
        import serial
    except ImportError:
        raise SystemExit("Can pyserial: pip install pyserial")
    os.makedirs(outdir, exist_ok=True)
    last = {}

    def say(p, msg):                                     # Chỉ in khi trạng thái của cổng thay đổi
        if last.get(p) != msg:
            last[p] = msg
            print("  %s: %s" % (p, msg), flush=True)

    deadline = time.time() + timeout_s
    url = bool(port) and "://" in port
    print("Tim xe: %s. Xe dang chay bai thi cho; chay xong xe tu in (hoac duoc xin in lai)..."
          % (port if url else "%scong USB cua STM32, roi COM1 -> COM10" % (port + ", " if port else "")), flush=True)
    lines, used = None, None
    while lines is None and time.time() < deadline:
        order, stm = ([port], set()) if url else candidate_ports(port)
        for p in order:
            wait = (deadline - time.time()) if (p.upper() in stm or url) else probe_s
            lines = try_port(serial, p, wait, deadline, say)
            if lines is not None:
                used = p
                break
        if lines is None and time.time() < deadline:
            time.sleep(2.0)                              # Chưa thấy xe: cắm USB / bật nguồn xe rồi script tự thấy
    if lines is None:
        raise SystemExit("Het %d s ma khong nhan duoc du lieu cua xe tren cong nao" % timeout_s)
    n = sum(1 for l in lines if l.startswith("CH,"))
    print("Nhan du lieu tren %s" % used, flush=True)
    path = os.path.join(outdir, "char_%s.txt" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("Da luu %s (%d mau)" % (path, n))
    return path


# ===================== Tính =====================
def mat_inv(a):
    n = len(a)
    m = [row[:] + [1.0 if i == j else 0.0 for j in range(n)] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        piv = m[c][c]
        m[c] = [v / piv for v in m[c]]
        for r in range(n):
            if r != c:
                f = m[r][c]
                m[r] = [vr - f * vc for vr, vc in zip(m[r], m[c])]
    return [row[n:] for row in m]


def sg_coeffs(m, p, d):
    """Hệ số Savitzky-Golay: đạo hàm bậc d tại tâm cửa sổ 2m+1 mẫu, đa thức bậc p (chưa chia dt^d)."""
    ks = range(-m, m + 1)
    A = [[float(k) ** j for j in range(p + 1)] for k in ks]
    ata = [[sum(A[r][i] * A[r][j] for r in range(len(A))) for j in range(p + 1)] for i in range(p + 1)]
    inv = mat_inv(ata)
    return [math.factorial(d) * sum(inv[d][j] * A[r][j] for j in range(p + 1)) for r in range(len(A))]


def sg_apply(x, c, dt, d):
    m = len(c) // 2
    out = [None] * len(x)
    scale = dt ** d
    for i in range(m, len(x) - m):
        out[i] = sum(c[k] * x[i - m + k] for k in range(len(c))) / scale
    return out


def fit_line(pts):
    """y = a + b x, trả (a, b, lệch lớn nhất) hoặc None."""
    n = len(pts)
    if n < 2:
        return None
    sx = sum(p[0] for p in pts); sy = sum(p[1] for p in pts)
    sxx = sum(p[0] * p[0] for p in pts); sxy = sum(p[0] * p[1] for p in pts)
    den = n * sxx - sx * sx
    if abs(den) < 1e-9:
        return None
    b = (n * sxy - sx * sy) / den
    a = (sy - b * sx) / n
    return a, b, max(abs(p[1] - (a + b * p[0])) for p in pts)


def finite(v):
    return [x for x in v if x is not None and math.isfinite(x)]


def trunc(v):
    return int(v)                                    # Như (int32_t) / (int16_t) trong C: cắt về phía 0


class Calc:
    """Các đại lượng tính lại từ log thô của 1 bài."""

    def __init__(self, r):
        P = r.params
        self.r = r
        self.dt = P.get("DT_MS", 2.0) / 1000.0
        R = r.rows
        self.t = [v / 1000.0 for v in R["t_ms"]]
        n = len(self.t)
        cpr = P.get("ENCODER_CPR", 70.0)
        self.mpc = [math.pi * P.get("WHEEL_DIAMETER_L", 29.24) / cpr, math.pi * P.get("WHEEL_DIAMETER_R", 29.03) / cpr]
        self.cnt = [R["cnt_l"], R["cnt_r"]]                  # Đã nhân ENC_*_SIGN, tính từ đầu bài
        self.x = [[c * self.mpc[w] for c in self.cnt[w]] for w in (0, 1)]
        self.seg = R["seg"]
        self.flags = R["flags"]
        self.kind = [r.segs[s][0] if s < len(r.segs) else 0 for s in self.seg]
        # Cửa sổ theo thời gian: vận tốc 40ms, gia tốc 80ms, jerk 160ms
        self.win = {}
        self.v, self.a, self.j, self.noise = [None, None], [None, None], [None, None], {}
        for name, half_s, p, d in (("v", 0.020, 2, 1), ("a", 0.040, 2, 2), ("j", 0.080, 3, 3)):
            m = max(2 if d < 3 else 3, int(round(half_s / self.dt)))
            c = sg_coeffs(m, p, d)
            self.win[name] = (2 * m + 1) * self.dt
            for w in (0, 1):
                getattr(self, name)[w] = sg_apply(self.x[w], c, self.dt, d)
            # Nhiễu lượng tử: x sai đều trong +-0.5 đếm -> sigma_x = mpc / sqrt(12)
            self.noise[name] = [self.mpc[w] / math.sqrt(12.0) * math.sqrt(sum(k * k for k in c)) / self.dt ** d
                                for w in (0, 1)]
        self.ref = R["ref"]
        self.pwm = [R["pwm_l"], R["pwm_r"]]
        self.closed = any(v != 0 for v in self.ref)
        self.pwm_max = P.get("PWM_MAX", 2168)
        self.dist_c = [0.5 * (a + b) for a, b in zip(self.x[0], self.x[1])]
        b = P.get("TRACK_WIDTH_MM", 76.0)
        self.w_enc = [None if (vl is None or vr is None) else (vr - vl) / b * 180.0 / math.pi
                      for vl, vr in zip(self.v[0], self.v[1])]
        self.w_gyro = [g / 10.0 for g in R["gz"]]
        hk = P.get("HERR_DEG", 0.05)                     # Bước ghi lệch hướng (log đi thẳng đầu tiên: 0.05)
        self.herr = [h * hk for h in R["herr"]] if ("herr" in R and r.test in (6, 8, 9)) else None
        self.path = self._path() if r.test == 8 else None
        self.err = [[(self.ref[i] - self.v[w][i]) if (self.ref[i] != 0 and self.v[w][i] is not None) else None
                     for i in range(n)] for w in (0, 1)]
        self._replicate()
        self._imu()
        self._steady()

    def _path(self):
        """Bài 8: quỹ đạo theo odometry encoder (quãng đường tâm + hướng = chênh 2 bánh / khoảng cách bánh; log thưa 30 ms
        nên không tích phân gyro) và quỹ đạo mẫu: hình vuông cạnh SQ_SIDE_MM, góc A ở gốc, LAPS vòng cua nối (thẳng, cung
        sin² ARC_LEN_MM, thẳng ...), cua cuối ra tới EXIT_FINAL_MM."""
        P = self.r.params
        d = 1.0 if int(P.get("DIR", 1)) > 0 else -1.0
        b = P.get("TRACK_WIDTH_MM", 76.0)
        xs, ys, x, y = [0.0], [0.0], 0.0, 0.0
        for i in range(1, len(self.t)):
            ds = self.dist_c[i] - self.dist_c[i - 1]
            th = 0.5 * ((self.x[1][i] - self.x[0][i]) + (self.x[1][i - 1] - self.x[0][i - 1])) / b
            x += ds * math.cos(th)
            y += ds * math.sin(th)
            xs.append(x)
            ys.append(y)
        L = P.get("ARC_LEN_MM", 140.0)
        S = P.get("SQ_SIDE_MM", 360.0)
        n = 4 * int(P.get("LAPS", 0))
        ef = P.get("EXIT_FINAL_MM", S / 2)
        theta = lambda u: 0.5 * math.pi * u - 0.25 * math.sin(2 * math.pi * u)
        D = L * sum(math.cos(theta((k + 0.5) / 200)) for k in range(200)) / 200
        rx, ry, cx, cy, h = [0.0], [0.0], 0.0, 0.0, 0.0
        for c in range(n + 1):
            run = (S - D) if c == 0 else ((ef - D) if c == n else (S - 2 * D))
            cx += run * math.cos(h)
            cy += run * math.sin(h)
            rx.append(cx)
            ry.append(cy)
            if c == n:
                break
            for k in range(1, 51):
                um = (k - 0.5) / 50.0
                a = h + d * theta(um)
                cx += L / 50.0 * math.cos(a)
                cy += L / 50.0 * math.sin(a)
                rx.append(cx)
                ry.append(cy)
            h += d * 0.5 * math.pi
        return xs, ys, rx, ry

    def _replicate(self):
        """Chạy lại đúng vòng vận tốc của firmware (pid.c) từng chu kỳ 2ms từ số đếm đã ghi: vận tốc cửa sổ
        SPEED_WIN_TICKS + lọc, ramp MAX_ACCEL_MMS2, PID_Compute (FF + P + I, chống bão hòa), Wheel_PID. So PWM tái tạo
        với PWM xe ghi để biết bản tái tạo (và số đo PID / P / I / FF vẽ ra) có đúng không. Chỉ làm được với log 2ms."""
        n, P = len(self.t), self.r.params
        self.meas = [None, None]
        self.p_term = [None, None]; self.i_term = [None, None]; self.ff = [None, None]; self.pwm_rep = [None, None]
        self.rep_ok, self.rep_res = False, None
        if abs(self.dt - 0.002) > 1e-6 or n < 3:
            return
        N = max(1, int(P.get("SPEED_WIN_TICKS", 1)))
        alpha = P.get("SPEED_LPF_ALPHA", 0.3)
        step = P.get("MAX_ACCEL_MMS2", 2000.0) * 0.002
        pmax = float(self.pwm_max)
        vmax = P.get("MAX_SPEED_MMS", 600.0)
        res, ref_bad = [], 0
        for w in (0, 1):
            side = "LR"[w]
            K = {k: P.get("%s_%s" % (k, side), 0.0) for k in ("KS", "KF", "KA", "KP", "KI", "KD", "KSR")}
            ks_rev = K["KSR"] if K["KSR"] > 0 else K["KS"]   # Ks chiều lùi (01/12/2026); 0 / không có = Ks
            cnt, mpc = self.cnt[w], self.mpc[w]
            meas, pt, it, ffs, rep = [0.0] * n, [None] * n, [None] * n, [None] * n, [0] * n
            speed = integ = prev_meas = prev_set = ref = 0.0
            for k in range(n):
                j = k - N if k >= N else 0
                speed += alpha * ((cnt[k] - cnt[j]) * mpc / (N * 0.002) - speed)
                meas[k] = speed
                enabled = k >= 1 and self.kind[k - 1] == SEG_SPEED
                out = 0
                if not enabled:
                    ref, integ, prev_meas, prev_set = 0.0, 0.0, speed, 0.0
                else:
                    target = max(-vmax, min(vmax, float(self.r.segs[self.seg[k - 1]][2])))
                    ref = target if abs(target - ref) <= step else (ref + step if target > ref else ref - step)
                    if ref == 0.0:
                        integ, prev_meas, prev_set = 0.0, speed, 0.0
                    else:
                        err = ref - speed
                        deriv = -(speed - prev_meas) / 0.002
                        prev_meas = speed
                        accel = (ref - prev_set) / 0.002
                        prev_set = ref
                        ff = K["KF"] * ref + K["KA"] * accel + (K["KS"] if ref > 0 else -ks_rev)
                        inew = integ + K["KI"] * err * 0.002
                        o = ff + K["KP"] * err + inew + K["KD"] * deriv
                        if o > pmax:
                            o = pmax
                            if err < 0:
                                integ = inew
                        elif o < -pmax:
                            o = -pmax
                            if err > 0:
                                integ = inew
                        else:
                            integ = inew
                        out = trunc(o)
                        pt[k], it[k], ffs[k] = K["KP"] * err, integ, ff
                    if w == 0 and trunc(ref) != self.ref[k]:
                        ref_bad += 1
                # Mẫu ghi sau khi đoạn đã đổi: hở vòng / phanh / bị khóa thì PWM xe ghi là 0
                rep[k] = out if (enabled and self.kind[k] == SEG_SPEED and not (self.flags[k] & 1)) else 0
                if enabled and self.kind[k] == SEG_SPEED:
                    res.append(abs(self.pwm[w][k] - rep[k]))
            self.meas[w], self.p_term[w], self.i_term[w], self.ff[w], self.pwm_rep[w] = meas, pt, it, ffs, rep
        if res:
            res.sort()
            self.rep_ok = True
            self.rep_res = {"n": len(res), "max": res[-1], "p99": res[int(0.99 * (len(res) - 1))],
                            "over2": sum(1 for x in res if x > 2) / len(res), "ref_bad": ref_bad}

    def _imu(self):
        """Gia tốc kế: trục chip X/Y -> trục chạy (chỉ bài trên sàn)."""
        r, P = self.r, self.r.params
        k = P.get("IMU_DIV", 32.0) / P.get("ACCEL_LSB_PER_G", 4096.0) * G_MMS2
        base = [i for i, s in enumerate(self.seg) if s == 0] or list(range(min(25, len(self.t))))
        bx = sum(r.rows["ax"][i] for i in base) / len(base)
        by = sum(r.rows["ay"][i] for i in base) / len(base)
        dax = [(v - bx) * k for v in r.rows["ax"]]
        day = [(v - by) * k for v in r.rows["ay"]]
        self.imu_ok, self.imu_fwd, self.imu_angle, self.imu_gain = False, None, None, None
        self.a_c = [None if (a0 is None or a1 is None) else 0.5 * (a0 + a1) for a0, a1 in zip(self.a[0], self.a[1])]
        if r.test not in (4, 5, 6):
            return
        # Làm mượt gia tốc kế bằng đúng bộ lọc SG (bậc 2, cùng cửa sổ) của gia tốc encoder: cùng băng thông
        c0 = sg_coeffs(max(2, int(round(0.040 / self.dt))), 2, 0)
        sx, sy = sg_apply(dax, c0, 1.0, 0), sg_apply(day, c0, 1.0, 0)
        idx = [i for i, a in enumerate(self.a_c) if a is not None and sx[i] is not None]
        if len(idx) < 20:
            return
        # Trục chạy = phương có phương sai lớn nhất của (ax, ay) lúc tăng tốc / phanh mạnh (lúc đó gia tốc dọc trội
        # hơn gia tốc ngang do quay), dấu theo encoder. Hồi quy 2 biến không dùng được: ax, ay gần tỉ lệ với nhau
        amax = max(abs(self.a_c[i]) for i in idx)
        strong = [i for i in idx if abs(self.a_c[i]) > 0.3 * amax] or idx
        cxx = sum(sx[i] ** 2 for i in strong); cyy = sum(sy[i] ** 2 for i in strong); cxy = sum(sx[i] * sy[i] for i in strong)
        ang = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)
        u1, u2 = math.cos(ang), math.sin(ang)
        proj = [sx[i] * u1 + sy[i] * u2 for i in strong]
        if sum(p * self.a_c[i] for p, i in zip(proj, strong)) < 0:
            u1, u2 = -u1, -u2
            proj = [-p for p in proj]
        spp = sum(p * p for p in proj)
        if spp < 1e-9:
            return
        self.imu_ok = True
        self.imu_angle = math.degrees(math.atan2(u2, u1))
        self.imu_gain = sum(p * self.a_c[i] for p, i in zip(proj, strong)) / spp   # a_encoder / a_gia_toc_ke
        self.imu_fwd = [None if sx[i] is None else sx[i] * u1 + sy[i] * u2 for i in range(len(sx))]

    def _steady(self):
        """Điểm xác lập (nửa sau mỗi đoạn PWM / PID): (vận tốc, PWM TB) cho đồ thị PWM - vận tốc và khớp Ks, Kf."""
        self.steady = [[], []]
        for s, g in enumerate(self.r.segs):
            if g[0] not in (1, 5, SEG_SPEED):             # PWM, PWM riêng từng bánh, PID
                continue
            idx = [i for i, v in enumerate(self.seg) if v == s]
            if len(idx) < 6:
                continue
            mid, last = idx[len(idx) // 2], idx[-1]
            T = self.t[last] - self.t[mid]
            if T <= 0:
                continue
            for w in (0, 1):
                v = (self.x[w][last] - self.x[w][mid]) / T
                pw = sum(self.pwm[w][i] for i in idx[len(idx) // 2:]) / (len(idx) - len(idx) // 2)
                sat = any(abs(self.pwm[w][i]) >= self.pwm_max for i in idx)
                if abs(v) > 20.0 and not sat:
                    self.steady[w].append((v, pw))
        self.fit = [[None, None], [None, None]]               # [bánh][chiều tới / lùi]
        for w in (0, 1):
            for k, sgn in enumerate((1, -1)):
                pts = [(abs(v), abs(p)) for v, p in self.steady[w] if v * sgn > 0]
                self.fit[w][k] = fit_line(pts)

    def metrics(self):
        out = []
        for w in (0, 1):
            v, a, j = finite(self.v[w]), finite(self.a[w]), finite(self.j[w])
            row = {
                "banh": "trái" if w == 0 else "phải",
                "v_max": max((abs(x) for x in v), default=0.0),
                "a_max": max(a, default=0.0), "a_min": min(a, default=0.0), "sig_a": self.noise["a"][w],
                "j_max": max((abs(x) for x in j), default=0.0), "sig_j": self.noise["j"][w],
                "dist": self.x[w][-1] - self.x[w][0] if self.x[w] else 0.0,
            }
            if self.closed:
                e = finite(self.err[w])
                row["rms_err"] = math.sqrt(sum(x * x for x in e) / len(e)) if e else 0.0
                row["max_err"] = max((abs(x) for x in e), default=0.0)
            if self.dt <= 0.0021:
                pw = self.pwm[w]
                row["dpwm"] = sum(abs(pw[i] - pw[i - 1]) for i in range(1, len(pw))) / max(1, len(pw) - 1)
            out.append(row)
        return out


# ===================== HTML =====================
def rnd(v, nd=1):
    if v is None or not math.isfinite(v):
        return None
    return round(v, nd)


def series(label, slot, x, y, kind="line", dash=False, lo=None, hi=None, nd=1):
    s = {"label": label, "slot": slot, "kind": kind, "dash": dash,
         "x": [rnd(v, 4) for v in x], "y": [rnd(v, nd) for v in y]}
    if lo is not None:
        s["lo"] = [rnd(v, nd) for v in lo]
        s["hi"] = [rnd(v, nd) for v in hi]
    return s


def band(y, sig, k=2.0):
    return ([None if v is None else v - k * sig for v in y], [None if v is None else v + k * sig for v in y])


WHEEL = ("Bánh trái", "Bánh phải")


def charts_encoder(c):
    cpr = c.r.params.get("ENCODER_CPR", 70.0)
    rev = [[v / cpr for v in c.cnt[w]] for w in (0, 1)]
    return [{"title": "Số vòng theo ENCODER_CPR khi quay tay", "sub": "Quay đúng 10 vòng mỗi bánh theo chiều chạy tới: "
             "đường phải dừng ở 10 (ở 20 là ENCODER_CPR cần gấp đôi, ở −10 là ngược dấu ENC_*_SIGN)",
             "panels": [{"name": "Số vòng", "ylab": "vòng", "series": [
                 series("Bánh trái", "s1", c.t, rev[0], nd=2), series("Bánh phải", "s2", c.t, rev[1], nd=2)]}]}]


def charts_single(c):
    if c.r.test == 1:
        return charts_encoder(c)
    r, ch = c.r, []
    T = c.t
    rep = ""
    if c.rep_ok:
        rep = (" PID tái tạo từ số đếm khớp PWM xe ghi: lệch lớn nhất %d, 99%% mẫu ≤ %d duty (%d mẫu)." %
               (c.rep_res["max"], c.rep_res["p99"], c.rep_res["n"]))
    # 1. Vận tốc
    panels = []
    for w in (0, 1):
        s = []
        if c.closed:
            s.append(series("Đặt (sau ramp)", "ref", T, c.ref, dash=True))
        s.append(series("Encoder, SG %.0f ms" % (c.win["v"] * 1000), "s1", T, c.v[w]))
        if c.meas[w] is not None:
            s.append(series("PID thấy (tái tạo)", "s2", T, c.meas[w]))
        panels.append({"name": WHEEL[w], "ylab": "mm/s", "series": s})
    ch.append({"title": "1. Vận tốc theo thời gian", "sub": "Encoder: đạo hàm Savitzky-Golay của quãng đường (không trễ). "
               "PID thấy: cửa sổ %d chu kỳ + lọc %.2f như firmware, có trễ." %
               (int(r.params.get("SPEED_WIN_TICKS", 0)), r.params.get("SPEED_LPF_ALPHA", 0)) + rep, "panels": panels})
    # 2. Gia tốc
    panels = []
    for w in (0, 1):
        lo, hi = band(c.a[w], c.noise["a"][w])
        panels.append({"name": WHEEL[w], "ylab": "mm/s²", "series": [
            series("Encoder, SG %.0f ms (±2σ lượng tử)" % (c.win["a"] * 1000), "s1", T, c.a[w], kind="band", lo=lo, hi=hi, nd=0)]})
    if c.imu_ok:
        panels.append({"name": "Tâm xe", "ylab": "mm/s²", "series": [
            series("Encoder (TB 2 bánh)", "s1", T, c.a_c, nd=0),
            series("Gia tốc kế, trục chạy", "s3", T, c.imu_fwd, nd=0)]})
    ch.append({"title": "2. Gia tốc theo thời gian", "sub": "Cửa sổ %.0f ms làm mượt: đỉnh ngắn hơn cửa sổ bị thấp đi. "
               "Dải xám = ±2σ nhiễu do 1 đếm = %.2f mm. Gia tốc kế: trục chạy tìm từ dữ liệu%s" %
               (c.win["a"] * 1000, c.mpc[0], (" (góc %.0f° so với trục X chip, encoder / gia tốc kế = %.2f: ≈1 khi không "
                                              "trượt, ±10%% do nhiễu)" % (c.imu_angle, c.imu_gain)) if c.imu_ok else
                                             " (chỉ có ở bài trên sàn)"), "panels": panels})
    # 3. Jerk
    panels = []
    for w in (0, 1):
        lo, hi = band(c.j[w], c.noise["j"][w])
        panels.append({"name": WHEEL[w], "ylab": "mm/s³", "series": [
            series("Encoder, SG bậc 3, %.0f ms (±2σ)" % (c.win["j"] * 1000), "s1", T, c.j[w], kind="band", lo=lo, hi=hi, nd=0)]})
    ch.append({"title": "3. Jerk theo thời gian", "sub": "Với 70 đếm/vòng, jerk từ encoder gần như chỉ là nhiễu nếu nằm trong "
               "dải xám (±%.0f mm/s³). Jerk là thông số chọn cho profile chuyển động, không đo chính xác được bằng encoder này"
               % (2 * c.noise["j"][0]), "panels": panels})
    # 4. PWM - vận tốc
    panels = []
    for w in (0, 1):
        s = [series("Mọi mẫu", "s1", c.v[w], c.pwm[w], kind="scatter", nd=0)]
        if c.steady[w]:
            s.append(series("Xác lập (nửa sau mỗi mức)", "s2", [p[0] for p in c.steady[w]], [p[1] for p in c.steady[w]],
                            kind="scatter", nd=0))
        for k, sgn in enumerate((1, -1)):
            f = c.fit[w][k]
            if f:
                vmax = max(abs(p[0]) for p in c.steady[w])
                xs = [sgn * 0.0, sgn * vmax]
                s.append(series("Khớp %s: %.0f + %.4f·v" % ("tới" if sgn > 0 else "lùi", f[0], f[1]), "ref",
                                xs, [sgn * (f[0] + f[1] * abs(x)) for x in xs], dash=True, nd=0))
        panels.append({"name": WHEEL[w], "xlab": "vận tốc encoder (mm/s)", "ylab": "duty", "series": s, "xy": True})
    ch.append({"title": "4. PWM theo vận tốc", "sub": "Duty là số đặt cho chu kỳ 2 ms tiếp theo. Đường khớp duty = Ks + Kf·|v| "
               "trên các điểm xác lập không bão hòa", "panels": panels})
    # 5. Trái - phải
    vv = [(a, b) for a, b in zip(c.v[0], c.v[1]) if a is not None and b is not None]
    lim = max([abs(x) for p in vv for x in p] + [1.0])
    ch.append({"title": "5. Vận tốc bánh trái và bánh phải", "sub": "Nằm trên đường chéo = 2 bánh như nhau",
               "panels": [{"name": "Đồng bộ 2 bánh", "xlab": "trái (mm/s)", "ylab": "phải (mm/s)", "xy": True, "series": [
                   series("Mẫu", "s1", [p[0] for p in vv], [p[1] for p in vv], kind="scatter"),
                   series("phải = trái", "ref", [-lim, lim], [-lim, lim], dash=True)]}]})
    # 6. Sai số vận tốc
    if c.closed:
        panels = [{"name": WHEEL[w], "ylab": "mm/s", "series": [series("Đặt − encoder", "s1", T, c.err[w])]} for w in (0, 1)]
        ch.append({"title": "6. Sai số vận tốc theo thời gian", "sub": "Gồm cả nhiễu lượng tử của vận tốc encoder (±%.0f mm/s, 2σ)"
                   % (2 * c.noise["v"][0]), "panels": panels})
    else:
        ch.append({"title": "6. Sai số vận tốc theo thời gian", "note": "Bài hở vòng (đặt PWM trực tiếp): không có vận tốc đặt.",
                   "panels": []})
    # 7. Quãng đường
    ch.append({"title": "7. Quãng đường theo thời gian", "sub": "Cộng dồn số đếm encoder (1 đếm = %.2f mm)" % c.mpc[0],
               "panels": [{"name": "Quãng đường", "ylab": "mm", "series": [
                   series("Bánh trái", "s1", T, c.x[0]), series("Bánh phải", "s2", T, c.x[1])]}]})
    # 8. Đầu ra PID
    panels = []
    for w in (0, 1):
        s = [series("PWM xe ghi", "s1", T, c.pwm[w], nd=0)]
        if c.closed and c.rep_ok:
            s += [series("Feedforward", "s2", T, c.ff[w], nd=0), series("P", "s3", T, c.p_term[w], nd=0),
                  series("I", "s4", T, c.i_term[w], nd=0)]
        panels.append({"name": WHEEL[w], "ylab": "duty", "series": s})
    ch.append({"title": "8. Đầu ra PID theo thời gian", "sub": "FF, P, I tái tạo từ số đếm (PWM = FF + P + I khi chưa bão "
               "hòa ±%d). Hở vòng: chỉ có PWM." % c.pwm_max + rep, "panels": panels})
    # 9. Vận tốc góc
    ch.append({"title": "9. Vận tốc góc của xe", "sub": "Encoder (chênh 2 bánh / khoảng cách bánh) so với gyro. Kê bánh: gyro ≈ 0",
               "panels": [{"name": "Vận tốc góc", "ylab": "°/s", "series": [
                   series("Encoder", "s1", T, c.w_enc), series("Gyro", "s2", T, c.w_gyro)]}]})
    if c.r.test == 7:
        P = r.params
        cx, cy, k = P.get("CHIP_CX", 0.0), P.get("CHIP_CY", 0.0), P.get("IMU_DIV", 32) / P.get("ACCEL_LSB_PER_G", 4096) * G_MMS2
        base = [i for i, s in enumerate(c.seg) if s == 0] or [0]
        bx = sum(r.rows["ax"][i] for i in base) / len(base)
        by = sum(r.rows["ay"][i] for i in base) / len(base)
        m = max(2, int(round(0.030 / c.dt)))
        c0 = sg_coeffs(m, 2, 0)
        sx = sg_apply([(v - bx) * k for v in r.rows["ax"]], c0, 1.0, 0)
        sy = sg_apply([(v - by) * k for v in r.rows["ay"]], c0, 1.0, 0)
        a_imu, a_vr = [], []
        for i in range(len(T)):
            w = c.w_gyro[i] * math.pi / 180.0
            vc = None if (c.v[0][i] is None or c.v[1][i] is None) else 0.5 * (c.v[0][i] + c.v[1][i])
            a_vr.append(None if vc is None else abs(vc * w))
            a_imu.append(None if sx[i] is None else math.hypot(sx[i] - w * w * cx, sy[i] - w * w * cy))
        ch.append({"title": "10. Gia tốc hướng tâm: gia tốc kế so với v × gyro", "sub": "Gia tốc kế đã trừ phần do chip lệch tâm "
                   "trục (C = %.1f, %.1f mm từ %d lần quay tại chỗ), làm mượt %.0f ms. Phần đều: 2 đường trùng nhau là bánh còn bám; "
                   "gia tốc kế nằm dưới hẳn là xe trượt ngang. Lúc tăng / giảm tốc có thêm phần do đổi tốc độ quay" %
                   (cx, cy, int(P.get("CHIP_CAL_N", 0)), (2 * m + 1) * c.dt * 1000),
                   "panels": [{"name": "Gia tốc hướng tâm", "ylab": "mm/s²", "series": [
                       series("v × gyro (encoder + gyro)", "s1", T, a_vr, nd=0),
                       series("Gia tốc kế (đã hiệu chỉnh)", "s2", T, a_imu, nd=0)]}]})
    if c.path is not None:
        xs, ys, rx, ry = c.path
        ch.append({"title": "12. Quỹ đạo hình vuông (odometry encoder)", "sub": "Gốc = tâm ô A (đuôi áp tường phía sau, x âm). Quãng "
                   "đường + hướng đều từ encoder, so với quỹ đạo mẫu (%d cua nối, cung sin² %.0f mm). Cuối: lùi về A rồi lùi chạm "
                   "tường. Sai số thật (gyro, dọc) xem bảng tổng hợp: odometry không thấy được trượt" %
                   (4 * int(r.params.get("LAPS", 0)), r.params.get("ARC_LEN_MM", 140)), "panels": [{"name": "Quỹ đạo", "xlab": "x tới (mm)", "ylab": "y trái (mm)",
                                                                       "xy": True, "series": [
                       series("Mẫu", "ref", rx, ry, dash=True), series("Odometry", "s1", xs, ys)]}]})
    if c.herr is not None:
        fl = c.flags
        lim = c.pwm_max - int(r.params.get("STRAIGHT_PWM_HEADROOM", 200))
        hs = [series("Lệch hướng (gyro)", "s1", T, c.herr, nd=2)]
        if "wsteer" in r.rows:
            hs.append(series("Lái thêm theo IR tường bên", "s2", T, [v * 0.1 for v in r.rows["wsteer"]], nd=1))
        ch.append({"title": "10. Lệch hướng", "sub": "Hướng đích − hướng gyro (độ, ghi kẹp ±%.2f°; cua: hướng đích theo "
                   "quỹ đạo mẫu). Dương = xe quay phải so với hướng đích. Lái thêm theo IR: góc cộng vào lệnh lái do tránh "
                   "tường bên / cân giữa ô (khác 0 trên sàn trống = mắt bên thấy vật)" % (127 * r.params.get("HERR_DEG", 0.05)),
                   "panels": [{"name": "Lệch hướng", "ylab": "°", "series": hs}]})
        ch.append({"title": "11. PWM so với ngưỡng giữ chỗ lái", "sub": "Ngưỡng = PWM_MAX − STRAIGHT_PWM_HEADROOM (%d). Ramp "
                   "tăng tốc giữ PWM quanh ngưỡng này (Ramp_AccelLimit); chạm PWM_MAX (%d) là hết chỗ để lái" % (lim, c.pwm_max),
                   "panels": [{"name": WHEEL[w], "ylab": "duty", "series": [
                       series("PWM", "s1", T, c.pwm[w], nd=0),
                       series("Ngưỡng", "ref", [T[0], T[-1]], [lim, lim], dash=True, nd=0),
                       series("Ramp bị giới hạn (1 = có)", "s3", T, [lim * 0.1 if (f & 8) else None for f in fl], kind="scatter",
                              nd=0)]} for w in (0, 1)]})
    return ch


def charts_multi(calcs):
    ch, slots = [], ["s%d" % (k + 1) for k in range(8)]
    calcs = [c for c in calcs if c.r.test != 1][:8]
    names = [c.r.name for c in calcs]

    def per_wheel(title, sub, ylab, get, xy=False, kind="line", xget=None, cap=8):
        panels = []
        for w in (0, 1):
            s = []
            for k, c in enumerate(calcs[:cap]):
                y = get(c, w)
                if y is None:
                    continue
                x = xget(c, w) if xget else c.t
                s.append(series(names[k], slots[k], x, y, kind=kind, nd=0 if kind == "scatter" else 1))
            panels.append({"name": WHEEL[w], "ylab": ylab, "series": s, "xy": xy,
                           "xlab": "vận tốc encoder (mm/s)" if xy else None})
        ch.append({"title": title, "sub": sub, "panels": panels})

    per_wheel("1. Vận tốc encoder theo thời gian", "Mỗi màu 1 lần đo. Thời gian tính từ lúc bắt đầu bài", "mm/s", lambda c, w: c.v[w])
    per_wheel("2. Gia tốc encoder theo thời gian", "SG cửa sổ 80 ms", "mm/s²", lambda c, w: c.a[w])
    per_wheel("3. Jerk encoder theo thời gian", "SG bậc 3, 160 ms; phần lớn là nhiễu lượng tử", "mm/s³", lambda c, w: c.j[w])
    per_wheel("4. PWM theo vận tốc", "Tối đa 3 lần đo trên 1 đồ thị điểm", "duty", lambda c, w: c.pwm[w], xy=True,
              kind="scatter", xget=lambda c, w: c.v[w], cap=3)
    panels = [{"name": "Đồng bộ 2 bánh", "xlab": "trái (mm/s)", "ylab": "phải (mm/s)", "xy": True,
               "series": [series(names[k], slots[k], c.v[0], c.v[1], kind="scatter") for k, c in enumerate(calcs[:3])]}]
    ch.append({"title": "5. Vận tốc bánh trái và bánh phải", "sub": "Tối đa 3 lần đo", "panels": panels})
    per_wheel("6. Sai số vận tốc (đặt − encoder)", "Chỉ các bài kín vòng", "mm/s",
              lambda c, w: c.err[w] if c.closed else None)
    ch.append({"title": "7. Quãng đường tâm xe", "sub": "", "panels": [{"name": "Quãng đường", "ylab": "mm", "series": [
        series(names[k], slots[k], c.t, c.dist_c) for k, c in enumerate(calcs)]}]})
    per_wheel("8. PWM xuất theo thời gian", "", "duty", lambda c, w: c.pwm[w])
    ch.append({"title": "9. Vận tốc góc (gyro)", "sub": "", "panels": [{"name": "Gyro", "ylab": "°/s", "series": [
        series(names[k], slots[k], c.t, c.w_gyro) for k, c in enumerate(calcs)]}]})
    return ch


def metrics_html(calcs):
    rows = []
    for c in calcs:
        if c.r.test == 1:
            cpr = c.r.params.get("ENCODER_CPR", 70.0)
            rows.append("<tr><td>%s</td><td>trái / phải</td><td colspan=\"9\">%d / %d đếm = %.2f / %.2f vòng theo ENCODER_CPR %.0f</td></tr>"
                        % (html.escape(c.r.name), c.cnt[0][-1], c.cnt[1][-1], c.cnt[0][-1] / cpr, c.cnt[1][-1] / cpr, cpr))
            continue
        for m in c.metrics():
            rows.append("<tr><td>%s</td><td>%s</td><td>%.0f</td><td>%.0f / %.0f</td><td>±%.0f</td><td>%.0f</td><td>±%.0f</td>"
                        "<td>%.0f</td><td>%s</td><td>%s</td><td>%s</td></tr>" % (
                            html.escape(c.r.name), m["banh"], m["v_max"], m["a_max"], m["a_min"], 2 * m["sig_a"],
                            m["j_max"], 2 * m["sig_j"], m["dist"],
                            ("%.1f" % m["rms_err"]) if "rms_err" in m else "—",
                            ("%.0f" % m["max_err"]) if "max_err" in m else "—",
                            ("%.1f" % m["dpwm"]) if "dpwm" in m else "—"))
    return ("<table><thead><tr><th>Bài</th><th>Bánh</th><th>|v| max (mm/s)</th><th>a max / min (mm/s²)</th>"
            "<th>nhiễu a (2σ)</th><th>|jerk| max (mm/s³)</th><th>nhiễu jerk (2σ)</th><th>Quãng đường (mm)</th>"
            "<th>Sai số RMS (mm/s)</th><th>Sai số max (mm/s)</th><th>TB |ΔPWM| / mẫu</th></tr></thead><tbody>%s</tbody></table>"
            % "".join(rows))


def fits_html(calcs):
    out = []
    for c in calcs:
        for w in (0, 1):
            for k, d in enumerate(("tới", "lùi")):
                f = c.fit[w][k]
                if f:
                    out.append("<tr><td>%s</td><td>%s</td><td>%s</td><td>%.0f</td><td>%.4f</td><td>%.0f</td></tr>" % (
                        html.escape(c.r.name), WHEEL[w], d, f[0], f[1], f[2]))
    if not out:
        return ""
    return ("<h3>Khớp PWM xác lập (tính lại trên máy tính)</h3><div class=\"tablewrap\"><table><thead><tr><th>Bài</th>"
            "<th>Bánh</th><th>Chiều</th><th>Ks (duty)</th><th>Kf (duty / mm/s)</th><th>Lệch lớn nhất (duty)</th></tr></thead>"
            "<tbody>%s</tbody></table></div>" % "".join(out))


def info_html(c):
    r, P = c.r, c.r.params
    warn = "" if r.checksum_ok else " <b>CHECKSUM SAI: dữ liệu có thể hỏng</b>"
    gains = ""
    if r.test == 5:
        gains = ", hệ số %s" % {1: "đề xuất (Ks, Kf bài 2; tau bài 4)", 2: "đề xuất (Ks, Kf bài 2; tau bài 3, kê bánh)"}.get(
            int(P.get("GAINS_SUGGESTED", 0)), "trong pid.c")
    rep = ""
    if c.rep_ok:
        rep = ", PID tái tạo: lệch PWM lớn nhất %d, %.1f%% mẫu lệch > 2, vận tốc đặt lệch %d mẫu" % (
            c.rep_res["max"], 100 * c.rep_res["over2"], c.rep_res["ref_bad"])
    return ("<li><b>%s</b>: %d mẫu × %.0f ms, ENCODER_CPR %.0f, PWM_MAX %.0f / %.0f (pin %.2f V), cửa sổ vận tốc %d%s, "
            "kết thúc: %s%s%s</li>" % (html.escape(r.name), len(c.t), P.get("DT_MS", 0), P.get("ENCODER_CPR", 0),
                                         P.get("PWM_MAX", 0), P.get("PWM_PERIOD", 0), P.get("MOTOR_SUPPLY_V", 0),
                                         int(P.get("SPEED_WIN_TICKS", 0)), gains,
                                         ABORTS.get(int(P.get("ABORT", 0)), "?"), rep, warn))


def build_html(calcs, compare, skipped=()):
    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    skip = "".join("<li><b>%s</b>: không có mẫu – %s</li>" % (html.escape(r.name), ABORTS.get(int(r.params.get("ABORT", 0)), "?"))
                   for r in skipped)
    summ = ("<h2>Tổng hợp test đi thẳng (firmware)</h2><pre>%s</pre>" % html.escape("\n".join(OUTSIDE))) if OUTSIDE else ""
    body = [summ, "<ul>%s%s</ul>" % ("".join(info_html(c) for c in calcs), skip),
            "<h2>Số liệu tính lại từ số đếm encoder</h2><div class=\"tablewrap\">%s</div>%s" % (metrics_html(calcs), fits_html(calcs)),
            "<p class=\"muted\">Gia tốc / jerk lấy từ đạo hàm Savitzky-Golay của quãng đường; \"nhiễu\" là ±2σ sinh ra chỉ do 1 "
            "đếm encoder (không gồm rung thật). Giá trị nhỏ hơn mức nhiễu không có ý nghĩa. TB |ΔPWM|: độ rung PWM giữa 2 mẫu "
            "liên tiếp (chỉ log 2 ms).</p>"]
    sections = []
    if compare:
        title = "So sánh %d lần đo động cơ" % len(calcs)
        sections.append(charts_multi(calcs))
        body.append("<h2>Đồ thị so sánh</h2><div class=\"charts\" data-sec=\"0\"></div>")
        body.append("".join("<details><summary>Tóm tắt firmware: %s</summary><pre>%s</pre></details>" % (
            html.escape(c.r.name), html.escape("\n".join(c.r.summary))) for c in calcs))
    else:
        title = "Đo động cơ: %d bài" % len(calcs) if len(calcs) > 1 else "Đo động cơ: %s" % calcs[0].r.name
        body.append("<nav>%s</nav>" % " · ".join("<a href=\"#sec%d\">%s</a>" % (k, html.escape(c.r.name))
                                                  for k, c in enumerate(calcs)))
        for k, c in enumerate(calcs):
            sections.append(charts_single(c))
            body.append("<h2 id=\"sec%d\">%s</h2><details open><summary>Tóm tắt firmware in ra</summary><pre>%s</pre></details>"
                        "<div class=\"charts\" data-sec=\"%d\"></div>" % (k, html.escape(c.r.name),
                                                                         html.escape("\n".join(c.r.summary)), k))
    data = json.dumps(sections, ensure_ascii=False, separators=(",", ":"))
    return (TEMPLATE.replace("__TITLE__", html.escape(title)).replace("__STAMP__", stamp)
            .replace("__BODY__", "\n".join(body)).replace("__DATA__", data))


TEMPLATE = r"""<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
.viz-root { color-scheme: light;
  --surface-1:#ffffff; --page:#f9f9f9; --text-primary:#191919; --text-secondary:#666666;
  --grid:#e7e7e7; --axis:#c2c2c2; --band:rgba(25,25,25,0.10); --border:rgba(11,11,11,0.10);
  --ref:#666666; --s1:#257de0; --s2:#f47230; --s3:#00b894; --s4:#f2a600; --s5:#ee7fac; --s6:#008a17; --s7:#6a4ce2; --s8:#ec4647; }
@media (prefers-color-scheme: dark) { :root:where(:not([data-theme="light"])) .viz-root { color-scheme: dark;
  --surface-1:#191919; --page:#0b0b0b; --text-primary:#efefef; --text-secondary:#9c9c9c;
  --grid:#303030; --axis:#474747; --band:rgba(255,255,255,0.12); --border:rgba(255,255,255,0.10);
  --ref:#9c9c9c; --s1:#338ced; --s2:#e76624; --s3:#00a888; --s4:#d28e05; --s5:#e24d8b; --s6:#0aac23; --s7:#9887ef; --s8:#eb6263; } }
:root[data-theme="dark"] .viz-root { color-scheme: dark;
  --surface-1:#191919; --page:#0b0b0b; --text-primary:#efefef; --text-secondary:#9c9c9c;
  --grid:#303030; --axis:#474747; --band:rgba(255,255,255,0.12); --border:rgba(255,255,255,0.10);
  --ref:#9c9c9c; --s1:#338ced; --s2:#e76624; --s3:#00a888; --s4:#d28e05; --s5:#e24d8b; --s6:#0aac23; --s7:#9887ef; --s8:#eb6263; }
html, body { margin:0; }
body.viz-root { background:var(--page); color:var(--text-primary); font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif; }
main { max-width:1180px; margin:0 auto; padding:16px; }
h1 { font-size:20px; margin:8px 0 4px; } h2 { font-size:16px; margin:20px 0 8px; }
.muted { color:var(--text-secondary); }
figure { background:var(--surface-1); border:1px solid var(--border); border-radius:8px; margin:0 0 16px; padding:12px 12px 8px; }
figcaption .t { font-weight:600; } figcaption .s { color:var(--text-secondary); font-size:12.5px; }
.legend { display:flex; flex-wrap:wrap; gap:4px 16px; margin:6px 0 4px; font-size:12.5px; color:var(--text-secondary); }
.legend i { display:inline-block; width:14px; height:3px; border-radius:2px; vertical-align:middle; margin-right:6px; }
.legend i.dot { width:8px; height:8px; border-radius:50%; } .legend i.dash { background:none !important; border-top:2px dashed; height:0; }
.panels { display:grid; gap:12px; grid-template-columns:repeat(auto-fit,minmax(320px,1fr)); }
.panel h3 { margin:2px 0 0; font-size:12.5px; font-weight:600; color:var(--text-secondary); }
svg { width:100%; height:auto; display:block; } svg text { fill:var(--text-secondary); font-size:11px; font-variant-numeric:tabular-nums; }
.tip { position:fixed; pointer-events:none; background:var(--surface-1); color:var(--text-primary); border:1px solid var(--border);
  border-radius:6px; padding:6px 8px; font-size:12px; box-shadow:0 2px 8px rgba(0,0,0,.15); display:none; z-index:10; white-space:nowrap; }
.tip i { display:inline-block; width:8px; height:8px; border-radius:50%; margin-right:6px; }
table { border-collapse:collapse; width:100%; background:var(--surface-1); font-size:12.5px; font-variant-numeric:tabular-nums; }
th, td { border-bottom:1px solid var(--grid); padding:4px 6px; text-align:right; } th:first-child, td:first-child, th:nth-child(2), td:nth-child(2) { text-align:left; }
.tablewrap { overflow-x:auto; } pre { background:var(--surface-1); border:1px solid var(--border); padding:8px; overflow-x:auto; font-size:12px; }
details { margin:6px 0; } .note { color:var(--text-secondary); font-style:italic; }
nav { margin:8px 0; } nav a { color:var(--text-primary); } h3 { font-size:14px; margin:14px 0 6px; }
</style></head>
<body class="viz-root"><main>
<h1>__TITLE__</h1>
<div class="muted">Tạo lúc __STAMP__ bằng tools/motor_char_report.py. Mọi số trên trang tính từ log của các lần đo dưới đây.</div>
__BODY__
</main>
<div class="tip" id="tip"></div>
<script>
const SECTIONS = __DATA__;
const W = 560, H = 250, ML = 56, MR = 92, MT = 8, MB = 34;
const NS = "http://www.w3.org/2000/svg";
function el(tag, attrs, parent) { const e = document.createElementNS(NS, tag); for (const k in attrs) e.setAttribute(k, attrs[k]); if (parent) parent.appendChild(e); return e; }
function nice(lo, hi, n) {
  if (!(isFinite(lo) && isFinite(hi))) { lo = 0; hi = 1; }
  if (hi - lo < 1e-9) { hi = lo + 1; lo = lo - 1; }
  const raw = (hi - lo) / n, p = Math.pow(10, Math.floor(Math.log10(raw))), m = raw / p;
  const step = (m < 1.5 ? 1 : m < 3 ? 2 : m < 7 ? 5 : 10) * p;
  const a = Math.floor(lo / step) * step, b = Math.ceil(hi / step) * step, t = [];
  for (let v = a; v <= b + step / 2; v += step) t.push(+v.toFixed(10));
  return { lo: a, hi: b, ticks: t, step };
}
function fmt(v, step) { if (v === null || v === undefined) return "—"; const d = step && step < 1 ? Math.min(3, Math.ceil(-Math.log10(step))) : 0; return v.toFixed(d); }
function css(name) { return getComputedStyle(document.body).getPropertyValue("--" + name).trim(); }
const tip = document.getElementById("tip");
function drawPanel(host, p, legendSeen) {
  const wrap = document.createElement("div"); wrap.className = "panel"; host.appendChild(wrap);
  const h = document.createElement("h3"); h.textContent = p.name; wrap.appendChild(h);
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": p.name }); wrap.appendChild(svg);
  let xs = [], ys = [];
  for (const s of p.series) { for (let i = 0; i < s.x.length; i++) { if (s.x[i] !== null && s.y[i] !== null) { xs.push(s.x[i]); ys.push(s.y[i]); } }
    if (s.lo) for (let i = 0; i < s.lo.length; i++) { if (s.lo[i] !== null) { ys.push(s.lo[i]); ys.push(s.hi[i]); } } }
  if (!xs.length) { const t = el("text", { x: W / 2, y: H / 2, "text-anchor": "middle" }, svg); t.textContent = "không có dữ liệu"; return; }
  let xlo = Math.min(...xs), xhi = Math.max(...xs), ylo = Math.min(...ys), yhi = Math.max(...ys);
  if (!p.xy) { if (ylo > 0) ylo = 0; if (yhi < 0) yhi = 0; }
  const X = nice(xlo, xhi, 6), Y = nice(ylo, yhi, 5);
  if (!p.xy) { X.lo = xlo; X.hi = xhi; }
  const sx = v => ML + (v - X.lo) / (X.hi - X.lo) * (W - ML - MR), sy = v => H - MB - (v - Y.lo) / (Y.hi - Y.lo) * (H - MT - MB);
  for (const t of Y.ticks) { if (t < Y.lo - 1e-9 || t > Y.hi + 1e-9) continue;
    el("line", { x1: ML, x2: W - MR, y1: sy(t), y2: sy(t), stroke: Math.abs(t) < 1e-12 ? css("axis") : css("grid"), "stroke-width": 1 }, svg);
    const tx = el("text", { x: ML - 6, y: sy(t) + 4, "text-anchor": "end" }, svg); tx.textContent = fmt(t, Y.step); }
  for (const t of X.ticks) { if (t < X.lo - 1e-9 || t > X.hi + 1e-9) continue;
    const tx = el("text", { x: sx(t), y: H - MB + 14, "text-anchor": "middle" }, svg); tx.textContent = fmt(t, X.step); }
  el("line", { x1: ML, x2: W - MR, y1: H - MB, y2: H - MB, stroke: css("axis") }, svg);
  const xl = el("text", { x: (ML + W - MR) / 2, y: H - 4, "text-anchor": "middle" }, svg); xl.textContent = p.xlab || "thời gian (s)";
  const yl = el("text", { x: 12, y: (MT + H - MB) / 2, "text-anchor": "middle", transform: `rotate(-90 12 ${(MT + H - MB) / 2})` }, svg); yl.textContent = p.ylab || "";
  const ends = [];
  for (const s of p.series) {
    const col = s.slot === "ref" ? css("ref") : css(s.slot);
    if (s.kind === "band") {
      let d = "", up = [], dn = [];
      const flush = () => { if (up.length > 1) { d += "M" + up.join("L") + "L" + dn.reverse().join("L") + "Z"; } up = []; dn = []; };
      for (let i = 0; i < s.x.length; i++) { if (s.lo[i] === null) { flush(); continue; } up.push(sx(s.x[i]).toFixed(1) + "," + sy(s.hi[i]).toFixed(1)); dn.push(sx(s.x[i]).toFixed(1) + "," + sy(s.lo[i]).toFixed(1)); }
      flush(); el("path", { d, fill: css("band"), stroke: "none" }, svg);
    }
    if (s.kind === "scatter") {
      const g = el("g", { fill: col, "fill-opacity": 0.55 }, svg);
      for (let i = 0; i < s.x.length; i++) if (s.x[i] !== null && s.y[i] !== null) el("circle", { cx: sx(s.x[i]).toFixed(1), cy: sy(s.y[i]).toFixed(1), r: s.slot === "s2" ? 4 : 2 }, g);
    } else {
      let d = "", pen = false, last = null;
      for (let i = 0; i < s.x.length; i++) { if (s.x[i] === null || s.y[i] === null) { pen = false; continue; }
        d += (pen ? "L" : "M") + sx(s.x[i]).toFixed(1) + "," + sy(s.y[i]).toFixed(1); pen = true; last = i; }
      el("path", { d, fill: "none", stroke: col, "stroke-width": 2, "stroke-dasharray": s.dash ? "5 4" : "none", "stroke-linejoin": "round" }, svg);
      if (last !== null && p.series.length <= 4) ends.push({ y: sy(s.y[last]), label: s.label, col, dash: s.dash });
    }
  }
  ends.sort((a, b) => a.y - b.y); for (let i = 1; i < ends.length; i++) if (ends[i].y - ends[i - 1].y < 12) ends[i].y = ends[i - 1].y + 12;
  for (const e of ends) { el("line", { x1: W - MR + 4, x2: W - MR + 12, y1: e.y, y2: e.y, stroke: e.col, "stroke-width": 2, "stroke-dasharray": e.dash ? "3 2" : "none" }, svg);
    const t = el("text", { x: W - MR + 15, y: e.y + 4 }, svg); t.textContent = e.label.length > 13 ? e.label.slice(0, 12) + "…" : e.label; }
  const cross = el("line", { y1: MT, y2: H - MB, stroke: css("axis"), "stroke-width": 1, visibility: "hidden" }, svg);
  const hit = el("rect", { x: ML, y: MT, width: W - ML - MR, height: H - MT - MB, fill: "transparent" }, svg);
  hit.addEventListener("mouseleave", () => { tip.style.display = "none"; cross.setAttribute("visibility", "hidden"); });
  hit.addEventListener("mousemove", ev => {
    const pt = svg.createSVGPoint(); pt.x = ev.clientX; pt.y = ev.clientY; const q = pt.matrixTransform(svg.getScreenCTM().inverse());
    const xv = X.lo + (q.x - ML) / (W - ML - MR) * (X.hi - X.lo); let rows = [];
    if (p.series.some(s => s.kind === "scatter")) {
      let best = null;
      for (const s of p.series) if (s.kind === "scatter") for (let i = 0; i < s.x.length; i++) { if (s.x[i] === null || s.y[i] === null) continue;
        const d = Math.hypot(sx(s.x[i]) - q.x, sy(s.y[i]) - q.y); if (!best || d < best.d) best = { d, s, i }; }
      if (best && best.d < 30) rows.push(`<i style="background:${css(best.s.slot)}"></i>${best.s.label}: x ${fmt(best.s.x[best.i], X.step / 10)}, y ${fmt(best.s.y[best.i], Y.step / 10)}`);
      cross.setAttribute("visibility", "hidden");
    } else {
      cross.setAttribute("x1", q.x); cross.setAttribute("x2", q.x); cross.setAttribute("visibility", "visible");
      rows.push(`<b>${(p.xlab || "t").split(" ")[0]} = ${fmt(xv, X.step / 10)}</b>`);
      for (const s of p.series) { let lo = 0, hi = s.x.length - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (s.x[m] < xv) lo = m; else hi = m; }
        const i = Math.abs(s.x[lo] - xv) < Math.abs(s.x[hi] - xv) ? lo : hi;
        rows.push(`<i style="background:${s.slot === "ref" ? css("ref") : css(s.slot)}"></i>${s.label}: ${fmt(s.y[i], Y.step / 10)} ${p.ylab || ""}`); }
    }
    if (!rows.length) { tip.style.display = "none"; return; }
    tip.innerHTML = rows.join("<br>"); tip.style.display = "block";
    const r = tip.getBoundingClientRect(); let x = ev.clientX + 14, y = ev.clientY + 14;
    if (x + r.width > innerWidth - 8) x = ev.clientX - r.width - 14; if (y + r.height > innerHeight - 8) y = ev.clientY - r.height - 14;
    tip.style.left = x + "px"; tip.style.top = y + "px";
  });
  for (const s of p.series) legendSeen.set(s.label, s);
}
function draw() {
  for (const root of document.querySelectorAll(".charts")) { root.innerHTML = "";
  for (const c of (SECTIONS[+root.dataset.sec] || [])) {
    const fig = document.createElement("figure"); root.appendChild(fig);
    const cap = document.createElement("figcaption"); cap.innerHTML = `<div class="t"></div><div class="s"></div>`;
    cap.querySelector(".t").textContent = c.title; cap.querySelector(".s").textContent = c.sub || ""; fig.appendChild(cap);
    if (c.note) { const n = document.createElement("div"); n.className = "note"; n.textContent = c.note; fig.appendChild(n); continue; }
    const leg = document.createElement("div"); leg.className = "legend"; fig.appendChild(leg);
    const host = document.createElement("div"); host.className = "panels"; fig.appendChild(host);
    const seen = new Map(); for (const p of c.panels) drawPanel(host, p, seen);
    if (seen.size >= 2) for (const [label, s] of seen) { const it = document.createElement("span");
      const sw = document.createElement("i"); sw.className = s.kind === "scatter" ? "dot" : (s.dash ? "dash" : ""); const col = s.slot === "ref" ? css("ref") : css(s.slot);
      if (s.dash) sw.style.borderColor = col; else sw.style.background = col; if (s.kind === "band") sw.style.boxShadow = `0 0 0 3px ${css("band")}`;
      it.appendChild(sw); it.appendChild(document.createTextNode(label)); leg.appendChild(it); }
  }}
}
draw();
matchMedia("(prefers-color-scheme: dark)").addEventListener("change", draw);
</script></body></html>
"""


def main():
    for st in (sys.stdout, sys.stderr):       # Console Windows cp1252: tên lần chạy có dấu -> không dừng giữa chừng
        try:
            st.reconfigure(errors="replace")
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(description="Bao cao bai do dong co (motor_char.c), du lieu qua USB CDC")
    ap.add_argument("files", nargs="*", help="File log co #CH_BEGIN..#CH_END")
    ap.add_argument("--port", help="Cong COM USB cua xe. Bo trong hoac sai: tu do cong STM32, COM1 -> COM10")
    ap.add_argument("--timeout", type=int, default=900, help="Cho toi da (s) khi nhan tu xe")
    ap.add_argument("--probe", type=float, default=4.0, help="Moi cong khong phai STM32 cho chung nay (s)")
    ap.add_argument("--logdir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
    ap.add_argument("--compare", action="store_true", help="Ve chung cac lan do tren cung do thi")
    ap.add_argument("-o", "--out", help="File HTML ra (mac dinh: canh file log dau tien)")
    a = ap.parse_args()
    files = list(a.files)
    if a.port or not files:                              # Không đưa file: nhận từ xe (tự dò cổng)
        files.append(capture(a.port, a.timeout, a.logdir, a.probe))
    runs = load(files)
    if not runs:
        return 1
    for line in OUTSIDE:
        print(line)
    calcs, skipped = [], []
    for r in runs:
        if not r.checksum_ok:
            print("CANH BAO: checksum sai o", r.name, "(thieu dong / loi truyen?)", file=sys.stderr)
        if len(r.rows.get("t_ms", [])) < 2:
            print("%s: khong co mau (%s)" % (r.name, ABORTS.get(int(r.params.get("ABORT", 0)), "?")))
            skipped.append(r)
            continue
        calcs.append(Calc(r))
    for c in calcs:
        print("%s: %d mau, %s" % (c.r.name, len(c.t), ABORTS.get(int(c.r.params.get("ABORT", 0)), "?")))
        if c.r.test == 1:
            cpr = c.r.params.get("ENCODER_CPR", 70.0)
            print("  quay tay: trai %d dem (%.2f vong), phai %d dem (%.2f vong)" %
                  (c.cnt[0][-1], c.cnt[0][-1] / cpr, c.cnt[1][-1], c.cnt[1][-1] / cpr))
            continue
        for m in c.metrics():
            print("  %s: |v|max %.0f mm/s, a %.0f/%.0f (nhieu +-%.0f) mm/s2, |jerk|max %.0f (nhieu +-%.0f)%s%s" % (
                m["banh"], m["v_max"], m["a_max"], m["a_min"], 2 * m["sig_a"], m["j_max"], 2 * m["sig_j"],
                (", sai so RMS %.1f mm/s" % m["rms_err"]) if "rms_err" in m else "",
                (", TB |dPWM| %.1f" % m["dpwm"]) if "dpwm" in m else ""))
        for w in (0, 1):
            for k, d in enumerate(("toi", "lui")):
                f = c.fit[w][k]
                if f:
                    print("  khop %s chieu %s: duty = %.0f + %.4f v (lech max %.0f)" % (("trai", "phai")[w], d, f[0], f[1], f[2]))
        if c.imu_ok:
            print("  gia toc ke: truc chay lech %.0f do so voi truc X chip, encoder / gia toc ke = %.2f" % (c.imu_angle, c.imu_gain))
        if c.rep_ok:
            print("  PID tai tao: lech PWM max %d, 99%% <= %d, %.1f%% mau lech > 2, van toc dat lech %d mau (%d mau)" % (
                c.rep_res["max"], c.rep_res["p99"], 100 * c.rep_res["over2"], c.rep_res["ref_bad"], c.rep_res["n"]))
    if not calcs:
        return 1
    out = a.out or (os.path.splitext(files[0])[0] + (".so_sanh.html" if a.compare else ".html"))
    with open(out, "w", encoding="utf-8") as f:
        f.write(build_html(calcs, a.compare, skipped))
    print("Bao cao:", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())

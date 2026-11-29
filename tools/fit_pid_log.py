"""Khớp feedforward động cơ (Ks, Kf, Ka) từ log PID_Test(1) - chạy trên máy tính, không cần numpy.

Cách dùng:
    1. Chạy PID_Test(1) TRÊN SÀN (main.c: STARTUP_TEST 1), mở cổng COM, lưu TOÀN BỘ chữ in ra vào 1 file .txt
       (cần dòng "Hop so ... mm/dem" và các dòng STEP,... có 2 cột cuối dem_trai, dem_phai).
    2. python tools/fit_pid_log.py log.txt
    3. Chép 2 dòng pid_speed_left / pid_speed_right in ra vào Core/Src/pid.c (giữ Kp, Ki).

Mô hình mỗi bánh (đơn vị PWM, giống feedforward trong PID_Compute):
    PWM = Ks * dấu(v) + Kf * v + Ka * a
v, a lấy từ SỐ ĐẾM encoder thô (không phải vận tốc bộ quan sát). Vị trí lượng tử 1.3 mm làm gia tốc rất nhiễu, mà
nhiễu ở biến hồi quy kéo hệ số về 0 (Ka ra thấp ~2 lần khi thử trên log mô phỏng). Nên lọc CÙNG 1 bộ lọc Gauss
(SIGMA_S, +-3 sigma) cho cả 2 vế: v = đạo hàm bậc 1, a = bậc 2 của vị trí đã lọc, PWM cũng lọc như vậy -> phương
trình tuyến tính giữ nguyên, nhiễu giảm mạnh. Mẫu ở giữa chu kỳ k (PWM[k] tác dụng từ tick k tới k+1). Bỏ các
cửa sổ có PWM = 0 (đang phanh) hoặc đổi chiều quay, và |v| < V_MIN (ma sát tĩnh). tau = Ka / Kf.
"""
import math
import re
import sys

DT = 0.002      # CONTROL_DT (s)
SIGMA_S = 0.025 # Độ rộng lọc Gauss (s)
V_MIN = 25.0    # mm/s


def solve3(a, b):
    """Giải hệ 3x3 a x = b (khử Gauss, chọn trụ)."""
    a = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(a[r][c]))
        a[c], a[p] = a[p], a[c]
        if abs(a[c][c]) < 1e-12:
            raise ValueError("ma tran suy bien (khong du du lieu)")
        for r in range(3):
            if r != c:
                f = a[r][c] / a[c][c]
                for k in range(c, 4):
                    a[r][k] -= f * a[c][k]
    return [a[i][3] / a[i][i] for i in range(3)]


def kernels():
    """Lọc Gauss quanh t = k + 0.5 (tick). Vị trí x[j] ở thời điểm j, PWM[j] ở j + 0.5.
    Trả về (h, gu, gv, ga): nửa cửa sổ, trọng số lọc PWM, trọng số x -> v_f (mm/s) và a_f (mm/s^2).
    gv, ga = đạo hàm bậc 1, 2 của cùng nhân Gauss, chỉnh lại để đúng các mô-men trên lưới rời rạc bị cắt
    (sum ga = 0, sum ga s^2 = 2, sum gv s = 1): lệch rất nhỏ ở đây nhân với vị trí hàng trăm mm thành sai số lớn."""
    sig = SIGMA_S / DT
    h = int(math.ceil(3 * sig))
    g = lambda s: math.exp(-0.5 * (s / sig) ** 2)
    nu = sum(g(j) for j in range(-h, h + 1))
    gu = [g(j) / nu for j in range(-h, h + 1)]                         # PWM[k + j], offset j
    offs = [j - 0.5 for j in range(-h + 1, h + 1)]                     # x[k + j], offset j - 0.5 (tick)
    # v_f = d/dt sum w(t_x - t) x = sum (s / sig^2) w(s) x / DT ; a_f = sum ((s^2 - sig^2) / sig^4) w(s) x / DT^2
    gv = [(s / sig ** 2) * g(s) for s in offs]
    m1 = sum(c * s for c, s in zip(gv, offs))
    gv = [c / m1 / DT for c in gv]                                     # sum gv s = 1 (sum gv = 0 do phản đối xứng)
    ga = [((s * s - sig * sig) / sig ** 4) * g(s) for s in offs]
    w = [g(s) for s in offs]
    # ga += p * w + q * s^2 * w sao cho sum ga = 0 và sum ga s^2 = 2 (sum ga s = 0 do đối xứng)
    S0, S2, S4 = (sum(wi * s ** n for wi, s in zip(w, offs)) for n in (0, 2, 4))
    A0 = sum(ga)
    A2 = sum(c * s * s for c, s in zip(ga, offs))
    p, q = solve2(S0, S2, S2, S4, -A0, 2.0 - A2)
    ga = [(c + p * wi + q * s * s * wi) / (DT * DT) for c, wi, s in zip(ga, w, offs)]
    return h, gu, gv, ga


def solve2(a, b, c, d, e, f):
    """Giải [a b; c d] [x; y] = [e; f]."""
    det = a * d - b * c
    return (e * d - b * f) / det, (a * f - c * e) / det


def fit_wheel(cnt, pwm, mmpc, ker):
    h, gu, gv, ga = ker
    pos = [c * mmpc for c in cnt]
    rows = []
    for k in range(h, len(pos) - h):
        u_win = pwm[k - h:k + h + 1]
        x_win = pos[k - h + 1:k + h + 1]
        if 0 in u_win:
            continue
        v = sum(c * x for c, x in zip(gv, x_win))
        a = sum(c * x for c, x in zip(ga, x_win))
        # Bỏ cửa sổ có đổi chiều quay (dấu(v) không tuyến tính) hoặc quá chậm
        dx = [x_win[i + 1] - x_win[i] for i in range(len(x_win) - 1)]
        if abs(v) < V_MIN or (min(dx) < 0 < max(dx)):
            continue
        u = sum(c * p for c, p in zip(gu, u_win))
        rows.append(((1.0 if v > 0 else -1.0), v, a, u))
    if len(rows) < 50:
        raise ValueError("chi co %d mau dung duoc (can >= 50)" % len(rows))
    ata = [[sum(r[p] * r[q] for r in rows) for q in range(3)] for p in range(3)]
    atb = [sum(r[p] * r[3] for r in rows) for p in range(3)]
    ks, kf, ka = solve3(ata, atb)
    res = [r[3] - (ks * r[0] + kf * r[1] + ka * r[2]) for r in rows]
    rms = (sum(e * e for e in res) / len(res)) ** 0.5
    return ks, kf, ka, rms, len(rows)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    text = open(sys.argv[1], encoding="utf-8", errors="replace").read()
    mm = re.findall(r"\(([\d.]+) mm/dem\)", text)
    if len(mm) < 2:
        sys.exit("Khong thay dong 'Hop so ... (x mm/dem) ... (y mm/dem)' - can firmware moi (sau 29/11/2026)")
    mmpc = (float(mm[0]), float(mm[1]))
    cols = {k: [] for k in ("t", "pl", "pr", "cl", "cr")}
    for line in text.splitlines():
        f = line.strip().split(",")
        if f[0] != "STEP" or not f[1].lstrip("-").isdigit():
            continue
        if len(f) < 10:
            sys.exit("Dong STEP thieu cot dem_trai/dem_phai - can firmware moi (sau 29/11/2026)")
        cols["t"].append(int(f[1]))
        cols["pl"].append(int(f[4]))
        cols["pr"].append(int(f[7]))
        cols["cl"].append(int(f[8]))
        cols["cr"].append(int(f[9]))
    if len(cols["pl"]) < 200:
        sys.exit("Chi doc duoc %d dong STEP - chua chay PID_Test(1)?" % len(cols["pl"]))
    # CDC_Print bỏ dòng khi máy tính đọc không kịp (> 20ms): thiếu dòng thì cửa sổ lọc lệch thời gian -> hệ số sai
    t = cols["t"]
    gaps = [(t[i - 1], t[i]) for i in range(1, len(t)) if t[i] - t[i - 1] != int(DT * 1000)]
    if t[0] != 0 or gaps:
        sys.exit("Log bi thieu dong STEP (bat dau o %d ms, %d cho hut, vd %s) - terminal doc khong kip.\n"
                 "Chay lai PID_Test va luu bang PuTTY (Session > Logging > All session output)."
                 % (t[0], len(gaps), gaps[:3]))
    ker = kernels()
    print("Doc %d mau, %.3f / %.3f mm/dem" % (len(cols["pl"]), mmpc[0], mmpc[1]))
    out = []
    for name, cnt, pwm, mpc, var in (("Trai", cols["cl"], cols["pl"], mmpc[0], "pid_speed_left"),
                                     ("Phai", cols["cr"], cols["pr"], mmpc[1], "pid_speed_right")):
        ks, kf, ka, rms, n = fit_wheel(cnt, pwm, mpc, ker)
        tau = ka / kf if kf > 0 else float("nan")
        print("%s: Ks %6.1f  Kf %.3f  Ka %.3f  (tau = Ka/Kf = %.2f s)  sai so khop %.0f PWM RMS, %d mau"
              % (name, ks, kf, ka, tau, rms, n))
        if ks < 0 or kf <= 0 or ka <= 0:
            print("  CANH BAO: he so am / bang 0 - log co van de (banh truot? ke banh? dung lau?), dung dung so nay")
        out.append("%s = { .Ks = %.0ff, .Kf = %.3ff, .Ka = %.3ff, .Kp = 6.0f, .Ki = 30.0f," % (var, ks, kf, ka))
    print("\nChep vao Core/Src/pid.c (giu Kp 6 / Ki 30, xem chu thich o do):")
    for o in out:
        print("  " + o)


if __name__ == "__main__":
    main()

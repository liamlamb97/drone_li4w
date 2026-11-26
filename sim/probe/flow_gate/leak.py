# F26: tỉ lệ rác bước +2.5 rad/s KHÔNG bị khoá kịp, theo d, trước/sau sửa "cố định P_v của cổng khi gate_run_ > 0".
# Dựa trên judge5/{nis_sim.py,bound.py,det.py}. Thêm: sai số v̂ đi ngẫu nhiên theo nav_acc_psd giữa các mẫu,
# cập nhật b̂ khi nhận (kẹp acc_bias_max), lượng tử có mang phần dư (sai số mẫu k = (r_{k-1} − r_k)/T),
# bộ phát hiện bước nhảy ở mẫu rác đầu với chuyển động xấu nhất đặt NGƯỢC chiều rác (B(d) của bound.py).
# Chạy: python3 leak.py [N]   (mặc định N = 20000 lần mỗi ô)
import math, sys
import numpy as np

N = int(sys.argv[1]) if len(sys.argv) > 1 else 20000
g = 9.81; T = 0.01; psd = 0.3; tau = 0.3; kap = min(1, 2*T/tau); bmax = 1.0
c_rad = 0.0021; c = c_rad/T            # 1 count = 0.21 rad/s ở 100 Hz
sr = 0.05; floor = 0.02; GATE = 16; NLOCK = 10; J = 1.25; G = 2.5
F = 0.884                               # sàn sim của §4.2 (gồm 0.03 sai tỉ lệ)
K_AT3 = 19                              # khoá ở mẫu ≤ 19 (0.19 s) + 5 ms vòng ≤ 0.2 s
K_MAX = 300                             # 3 s

def sm2(d): return (d*sr)**2 + (d*c)**2 + floor**2

def Pss_pre(d):
    P = 0.0
    for _ in range(3000):
        P = min(P + psd**2*T, 4.0); P = (1-kap)**2*P + kap**2*sm2(d)
    return P + psd**2*T                 # trước cập nhật (sau dự đoán 10 ms)

# --- cận chuyển động B(d) của bound.py (judge5), giữ nguyên ---
geo = {0: 0.0, 0.02: 8.6, 0.05: 24.8}
def B(d, V, thmax, wxy, wz, vz_lo, vz_hi):
    h = d - 0.10; th = thmax
    for hh, t in geo.items():
        if abs(h-hh) < 1e-9: th = min(thmax, t)
    if h < 0.1 and not any(abs(h-hh) < 1e-9 for hh in geo): th = min(thmax, 35)
    th = math.radians(th); vz = vz_lo if h < 0.03 else vz_hi
    a = g*math.sin(th) + 0.154*V + 0.0177*V*V
    vbz = vz + V*math.sin(th); u = V/d
    dd = vz/(d*math.cos(th)) + math.tan(th)*wxy
    return F + T*(a/d + wxy*vbz/d + (wz+dd)*u)
REG = {"E1": (0.1, 10, 1, 0.3, 0.84, 1.2), "E2": (2.3, 30, 2, 0.3, 1.2, 1.2), "E3": (3, 35, 3.5, math.pi, 1.2, 1.2)}
# Chuyển động "thực tế" của E2 (det.py): Δu ≈ a/d·T + ω_z·V/d·T
TT = {"phanh": (4.9, 2.0, 0.3), "phanh+yawπ": (4.9, 2.0, math.pi),
      "bám": (0.154*2.3 + 0.0177*2.3**2, 2.3, 0.3), "bám+yawπ": (0.154*2.3 + 0.0177*2.3**2, 2.3, math.pi)}
def phys_raw(d, reg):
    if reg in TT:
        a, V, wz = TT[reg]; return a/d*T + wz*(V/d)*T + 0.03
    return B(d, *REG[reg]) - F + 0.03   # phần vật lý xấu nhất + sai tỉ lệ 0.03
def phys(d, reg):
    # Xấu nhất trong |x| ≤ P là x = min(P, 2.5) ngược chiều rác (làm |2.5 − x| nhỏ nhất)
    if reg is None: return None
    return min(phys_raw(d, reg), G)

def run(d0, freeze, reg=None, vz=0.0, s_gap=0.0, seed=1, Gm=None):
    Gx = G if Gm is None else Gm
    """reg=None: tắt bộ phát hiện. vz: tốc độ hạ [m/s] (d giảm, kẹp 0.10). s_gap: im lặng trước rác [s]
    (khi đó mẫu đầu không qua Jump: chỉ dùng khi d ≥ 0.8). Trả (p_khong_khoa_0.19s, p_khong_khoa_3s, p_nhan_rac)."""
    rng = np.random.default_rng(seed)
    P0 = Pss_pre(d0) - psd**2*T                         # sau cập nhật
    Pv = np.full(N, P0 + psd**2*s_gap)
    err = rng.normal(0, np.sqrt(P0 + psd**2*s_gap), (N, 2))   # v̂ − v thật
    berr = np.zeros((N, 2))                              # b̂ − b
    r_prev2 = rng.uniform(-c/2, c/2, (N, 2)); r_prev = rng.uniform(-c/2, c/2, (N, 2))
    n_prev = rng.normal(0, sr, (N, 2))
    locked = np.zeros(N, bool); lock_k = np.full(N, K_MAX+1); run_ = np.zeros(N, int)
    Pg = Pv.copy(); acc = np.zeros(N, bool)
    x = phys(d0, reg)
    for k in range(1, K_MAX+1):
        d = max(0.10, d0 - vz*(k-1)*T)
        # dự đoán 10 ms: sai số v̂ đi ngẫu nhiên, b̂ sai kéo v̂
        err += rng.normal(0, psd*math.sqrt(T), (N, 2)) - berr*T
        Pv = np.minimum(Pv + psd**2*T, 4.0)
        r = rng.uniform(-c/2, c/2, (N, 2)); n = rng.normal(0, sr, (N, 2))
        q = r_prev - r                                   # sai số lượng tử mẫu này [rad/s]
        if k == 1 and x is not None and s_gap == 0:
            # Δu_x ở mẫu rác đầu: 2.5 − x_vật_lý + (hiệu nhiễu) + (hiệu lượng tử) + gyro
            du = Gx - x + (n[:, 0]-n_prev[:, 0]) + (q[:, 0]-(r_prev2[:, 0]-r_prev[:, 0])) + rng.normal(0, 0.0024, N)
            jl = (np.abs(du) > J) & ~locked
            locked |= jl; lock_k[jl] = 1
        meas = np.empty((N, 2)); meas[:, 0] = d*(Gx + n[:, 0] + q[:, 0]); meas[:, 1] = d*(n[:, 1] + q[:, 1])
        e = meas - err
        Pgate = np.where(run_ > 0, Pg, Pv) if freeze else Pv
        nis = (e**2).sum(1) / (Pgate + sm2(d))
        rej = (nis > GATE) & ~locked
        okm = (~(nis > GATE)) & ~locked
        # loại: bắt đầu chuỗi thì chốt P của cổng
        start = rej & (run_ == 0); Pg = np.where(start, Pv, Pg)
        run_[rej] += 1
        nl = rej & (run_ >= NLOCK); locked |= nl; lock_k[nl] = k
        # nhận
        if okm.any():
            err[okm] += kap*e[okm]
            berr[okm] -= (T/tau**2)*e[okm]; berr = np.clip(berr, -bmax, bmax)
            Pv = np.where(okm, (1-kap)**2*Pv + kap**2*sm2(d), Pv)
            run_[okm] = 0; acc |= okm
        r_prev2, r_prev, n_prev = r_prev, r, n
        if locked.all(): break
    return (lock_k > K_AT3).mean(), (lock_k > K_MAX).mean(), acc.mean()

def pct(p):
    if p == 0: return f"0/{N}"
    return f"{100*p:.2g}%"

if __name__ == "__main__":
    DS = [0.10, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.8, 1.1, 2.0, 4.0]
    print(f"N = {N} lần mỗi ô (0/N nghĩa là < {3/N:.1e} ở 95%). 'lọt' = không khoá trong 0.19 s kể từ mẫu rác đầu. Bay ngang (ḋ = 0).")
    print("Tất định (sai số v̂ = 0, không nhiễu): NIS mẫu 1 và mẫu 10")
    for d in DS:
        S1 = Pss_pre(d) + sm2(d); e2 = (G*d)**2
        print(f"  d={d:4.2f}: NIS1={e2/S1:6.1f}  NIS10 cũ={e2/(S1+9*psd**2*T):6.1f}  NIS10 mới={e2/S1:6.1f}")
    cols = [(None, "không Jump"), ("E1", "E1"), ("phanh", "E2 phanh"), ("phanh+yawπ", "E2 phanh+yawπ"),
            ("bám", "E2 bám"), ("bám+yawπ", "E2 bám+yawπ"), ("E2", "E2 xấu nhất"), ("E3", "E3 xấu nhất")]
    print("\n† = phần vật lý một mình ≥ J: chuyển động đó tự khoá oan (Jump) trước khi có rác (R9).")
    print("d | " + " | ".join(f"{n} cũ / mới" for _, n in cols) + " | không Jump mới: không khoá 3 s | nhận ≥1 mẫu rác")
    for d in DS:
        row = []
        for reg, _ in cols:
            o = run(d, False, reg); nw = run(d, True, reg)
            mark = "†" if reg is not None and phys_raw(d, reg) >= J else ""
            row.append(f"{pct(o[0])} / {pct(nw[0])}{mark}")
            if reg is None: extra = (pct(nw[1]), pct(nw[2]))
        print(f"{d:4.2f} | " + " | ".join(row) + f" | {extra[0]} | {extra[1]}")
    print("\nĐộ nhạy: đang hạ (d giảm, kẹp 0.10), không Jump, cũ / mới")
    for d in [0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5]:
        print(f"  d0={d}: hạ 0.84 m/s: {pct(run(d,False,None,0.84)[0])} / {pct(run(d,True,None,0.84)[0])};"
              f"  hạ 1.2 m/s: {pct(run(d,False,None,1.2)[0])} / {pct(run(d,True,None,1.2)[0])}")
    print("\nKhoá oan (không rác, G = 0), không Jump, khoá trong 3 s, cũ / mới:")
    for d in [0.2, 0.3, 0.5, 0.8, 1.1]:
        print(f"  d={d}: {pct(1-run(d,False,None,Gm=0.0)[1])} / {pct(1-run(d,True,None,Gm=0.0)[1])}")

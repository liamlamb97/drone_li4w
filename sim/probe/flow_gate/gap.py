# F26 mục 2: rác bước +2.5 rad/s tới sau khoảng trống s ở d ≥ flow_gap_min_d_m (Jump không kiểm mẫu đầu,
# LowGap không áp). Sai số v̂ ~ N(0, √(P_v,ổn định + psd²·s)) theo đúng mô hình bộ lọc.
# Chạy: python3 gap.py [N]
import sys
import leak
from leak import run, Pss_pre, sm2, psd, T, G
N = leak.N = int(sys.argv[1]) if len(sys.argv) > 1 else 20000
def pct(p): return f"0/{N}" if p == 0 else f"{100*p:.2g}%"
print(f"N = {N}. Cột: NIS tất định mẫu 10 (mới) | lọt 0.19 s cũ/mới | không khoá 3 s cũ/mới")
for vz in [0.0, 1.2]:
    print(f"\n--- hạ {vz} m/s ---")
    for d in [0.8, 0.9, 1.1, 2.0, 4.0]:
        for s in [0.05, 0.1, 0.18, 0.3, 0.5, 0.7, 0.9, 0.99]:
            o = run(d, False, None, vz, s); nw = run(d, True, None, vz, s)
            dl = max(0.10, d - vz*9*T); Sn = Pss_pre(d) + psd**2*s + sm2(dl)
            print(f"d={d} s={s}: NIS10 {(G*dl)**2/Sn:6.1f} | {pct(o[0])} / {pct(nw[0])} | {pct(o[1])} / {pct(nw[1])}")

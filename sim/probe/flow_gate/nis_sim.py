# Mô phỏng cổng NIS + khoá Garbage khi rác +2.5 rad/s (trục x), không có Jump (ca dự phòng).
# Lọc bù theo §4.2: dự đoán P_v += psd^2*dt mỗi 5 ms; cập nhật 10 ms. v thật = 0 (v̂ dự đoán đúng, sai số chỉ do nhiễu).
import numpy as np, sys
rng=np.random.default_rng(1)
psd=0.3; tau=0.3; D=0.01; kap=min(1,2*D/tau); cnt=0.0021; nr=0.05; floor=0.02; gate=16; nlock=10
def sig_m2(d): return (d*nr)**2+(d*cnt/D)**2+floor**2
def run(d, s, trials=20000, horizon=300, ddot=0.0):
    sm2=sig_m2(d)
    # P_v ổn định trước cập nhật
    P=0.0
    for _ in range(2000):
        P=min(P+psd**2*D,4.0); P=(1-kap)**2*P+kap**2*sm2
    Pss=P+psd**2*D
    locked_in=[];leak=0;acc_any=0
    for tr in range(trials):
        # v̂ sai số ổn định ~ N(0, sqrt(Pss)) mỗi trục (xấp xỉ)
        vh=rng.normal(0,np.sqrt(Pss- psd**2*D),2)
        Pv=Pss-psd**2*D + psd**2*s  # im lặng s giây
        run_=0; nacc=0; locked=False
        dd=d
        for k in range(horizon):
            Pv=min(Pv+psd**2*D,4.0)
            dd=max(0.1,d+ddot*k*D)
            sm=np.sqrt(sig_m2(dd))
            # đo: v_meas = -d*(u) ; rác +2.5 trên u_x → v_meas.x lệch -2.5 d (dấu không quan trọng)
            meas=np.array([2.5*dd,0.0])+rng.normal(0,dd*nr,2)+rng.uniform(-0.5,0.5,2)*dd*cnt/D
            e=meas-vh; S=Pv+sig_m2(dd); nis=e@e/S
            if nis>gate:
                run_+=1
                if run_>=nlock: locked=True; break
            else:
                vh=vh+kap*e; Pv=(1-kap)**2*Pv+kap**2*sig_m2(dd); run_=0; nacc+=1
        if locked: locked_in.append(k+1)
        else: leak+=1
        if nacc>0: acc_any+=1
    li=np.array(locked_in)
    return dict(d=d,s=s,NIS0=round((2.5*d)**2/(Pss+sm2) if s==0 else (2.5*d)**2/(Pss+psd**2*s+sm2),1),
                p_khong_khoa=leak/trials, p_co_nhan_rac=acc_any/trials,
                mau_toi_khoa_p999=(np.percentile(li,99.9) if len(li) else None), mau_max=(li.max() if len(li) else None))
for d,s in [(0.15,0),(0.2,0),(0.3,0),(0.5,0),(0.6,0),(0.8,0.99),(0.8,0.5),(0.9,0.99),(1.1,0.99)]:
    print(run(d,s,trials=5000))
print("d=0.8 s=0.99, d giảm 1.2 m/s:",run(0.8,0.99,trials=5000,ddot=-1.2))

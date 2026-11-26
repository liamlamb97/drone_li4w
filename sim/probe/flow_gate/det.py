# Tính tất định: NIS của mẫu rác thứ k khi P_v tăng 0.0009 mỗi mẫu bị loại (không có cập nhật)
psd2D=0.09*0.01
def sm2(d): return (d*0.05)**2+(d*0.21)**2+0.02**2
def Pss(d):
    P=0
    for _ in range(3000):
        P=P+psd2D; P=(1-0.0667)**2*P+0.0667**2*sm2(d)
    return P
for d in [0.2,0.22,0.25,0.3,0.4]:
    P0=Pss(d); e2=(2.5*d)**2
    ks=[k for k in range(1,11) if e2/(P0+k*psd2D+sm2(d))<=16]
    print(d, "NIS mẫu 1 =",round(e2/(P0+psd2D+sm2(d)),1),"NIS mẫu 10 =",round(e2/(P0+10*psd2D+sm2(d)),1),"mẫu đầu lọt:",ks[0] if ks else None)
# khoảng trống d=0.8, s=1, d giảm 1.2 m/s → d≈0.68 ở mẫu 10
d=0.68; S=0.008+0.09+10*psd2D+sm2(d); print("gap NIS mẫu 10 ở d=0.68:",round((2.5*d)**2/S,1))
# Ca thực tế E2 phanh ở d thấp: Δu vật lý ≈ a/d·T + ω_z·u·T
for d,V,a,wz in [(0.25,2.0,4.9,0.3),(0.3,2.0,4.9,0.3),(0.3,2.0,4.9,3.14),(0.12,2.3,1.47,3.14)]:
    x=a/d*0.01+wz*(V/d)*0.01
    print(f"d={d} V={V} a={a} wz={wz}: Δu vật lý≈{x:.2f}, rác nhỏ nhất 2.5−x−0.89={2.5-x-0.89:.2f} (bắt nếu >1.25)")

import math
g=9.81;T=0.01;F=0.884
def thgeo(h):
    if h<=0: return 0.0
    # chân cách tâm 0.141 (chéo), thấp 0.10; đầu cánh 0.352, cao 0.045 -> theo bảng doc
    return None
geo={0:0.0,0.02:8.6,0.05:24.8}
def B(d,V,thmax,wxy,wz,vz_lo,vz_hi):
    h=d-0.10
    th=thmax
    for hh,t in geo.items():
        if abs(h-hh)<1e-9: th=min(thmax,t)
    if h<0.1 and h not in geo: th=min(thmax,35)
    th=math.radians(th)
    vz=vz_lo if h<0.03 else vz_hi
    a=g*math.sin(th)+0.154*V+0.0177*V*V
    vbz=vz+V*math.sin(th); u=V/d
    dd=vz/(d*math.cos(th))+math.tan(th)*wxy
    P=T*(a/d+wxy*vbz/d+(wz+dd)*u)
    return F+P
for d in [0.10,0.12,0.15,0.2,0.3,0.5,0.6,0.8,1.1,2.0]:
    e1=B(d,0.1,10,1,0.3,0.84,1.2); e2=B(d,2.3,30,2,0.3,1.2,1.2); e3=B(d,3,35,3.5,math.pi,1.2,1.2)
    print(f"d={d:4.2f} E1={e1:.2f} E2={e2:.2f} E3={e3:.2f}")
# s_J
for d in [0.2,0.5,0.8,1.1]:
    for nm,args in [("E1",(0.1,10,1,0.3,0.84,1.2)),("E2",(2.3,30,2,0.3,1.2,1.2))]:
        P=B(d,*args)-F
        print(d,nm,"s_J ms",round((1.25-0.89)*T/P*1000))

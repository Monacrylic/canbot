import math, sys
sys.argv=["x","_out/cb_check"]
import io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    import check_clearance as C
D=math.pi/180; L1=C.M.HIPZ-C.M.KNZ; L2=C.M.KNZ-C.M.Z0; XM=C.M.AX; YAWX=C.M.YAWX; HIP_DX=XM-YAWX; HIP_DZ=C.M.HIPZ-C.M.ZH
SL,SK=85*D,85*D     # rev 3.6 stand (120 deg servo)
S_R=L1*math.sin(SL)-L2*math.sin(SK-SL); S_V=-L1*math.cos(SL)-L2*math.cos(SK-SL)
RF=XM+S_R; HB=-HIP_DZ-S_V; STRIDE=24*C.M.S; LIFT=10*C.M.S; SWAY=6*C.M.S   # rev 4.0: rev 3.6 gait scaled with the robot
TH=[30*D,150*D,270*D]
sm=lambda x:x*x*(3-2*x)
def ik(r,v):
    d=min(max(math.hypot(r,v),abs(L1-L2)+.5),L1+L2-.5); a=math.atan2(r,-v)
    g=math.acos((L1*L1+d*d-L2*L2)/(2*L1*d)); b=math.acos((L1*L1+L2*L2-d*d)/(2*L1*L2)); return a+g, math.pi-b
C.check("stand", [(0,85,85)]*3)
worst=[0,0,0]
for n in range(12):
    ph=n/12; S=STRIDE; Hh=LIFT; feet=[]
    for i in range(3):
        q=(ph+i/3)%1
        if q<2/3: off=S/2-S*q*1.5; lift=0
        else: s=(q-2/3)*3; off=-S/2+S*sm(s); lift=Hh*math.sin(math.pi*s)
        feet.append((off,lift))
    sx=sum(-SWAY*f[1]/Hh*math.cos(t) for f,t in zip(feet,TH)); sy=sum(-SWAY*f[1]/Hh*math.sin(t) for f,t in zip(feet,TH))
    bz=HB-1.2*sum(f[1] for f in feet)/Hh; poses=[]
    for (off,lift),t in zip(feet,TH):
        rx=RF*math.cos(t)+off-sx; ry=RF*math.sin(t)-sy; rz=lift-bz
        lx=rx*math.cos(t)+ry*math.sin(t); ly=-rx*math.sin(t)+ry*math.cos(t)
        dx=lx-YAWX; yaw=math.atan2(ly,dx); p,k=ik(math.hypot(dx,ly)-HIP_DX, rz-HIP_DZ)
        poses.append((yaw/D,p/D,k/D))
    worst=[max(worst[0],max(abs(p[0]) for p in poses)),max(worst[1],max(p[1] for p in poses)),max(worst[2],max(p[2] for p in poses))]
    C.check(f"gait {n:2d} "+" ".join(f"{a:.0f}/{b:.0f}/{c:.0f}" for a,b,c in poses), poses)
print("max |yaw|, lift, knee:", [round(x,1) for x in worst])

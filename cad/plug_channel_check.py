import sys, io, contextlib
sys.argv=["x","_out/cb_chan"]
with contextlib.redirect_stdout(io.StringIO()):
    import canbot_model as M
B=M.box
for nm,part,z0 in (("thigh/hip",M.thigh,M.HIPZ),("shin/knee",M.shin,M.KNZ)):
    zf=z0-M.FAR-M.CLR; zc=zf-M.END_BAY/2
    yb=M.C_LO+M.FLOOR; yt=M.SV_FACE-M.SV_H+M.SV_LEAD_Z1+M.CLR
    print(nm,"channel z %.2f..%.2f (%.2f), y %.2f..%.2f (%.2f)"%(zf-M.END_BAY,zf,M.END_BAY,yb,yt,yt-yb))
    # material in the inner wall around the channel
    wall=lambda y0,y1: (part ^ B(M.X_IN+0.2,M.AX-M.SV_W/2-M.CLR-0.2,y0,y1,zf-M.END_BAY+0.2,zf-0.2)).volume()
    print("  material inside channel footprint:",round(wall(yb+0.1,yt-0.1),3))
    print("  material in wall above channel (yt..yt+3):",round(wall(yt+0.1,yt+3),3), " below (yb-1.5..yb):",round(wall(yb-1.5,yb-0.1),3))
    # test plugs: PH2.0 3P housing ~8.0 x 4.5 ; ZH1.5 3P ~6.0 x 3.5 ; push along -X through the wall
    for pn,(w,t) in {"PH2.0 3-pin (8.0 x 4.5)":(8.0,4.5),"ZH1.5 3-pin (6.0 x 3.5)":(6.0,3.5),"5264 3-pin (7.5 x 4.6)":(7.5,4.6)}.items():
        best=1e9
        for o in ((w,t),(t,w)):
            # centred in channel; along y size o[0], along z size o[1]
            yc=(yb+yt)/2
            v=(part ^ B(M.X_IN-1,M.AX-M.SV_W/2-M.CLR+0.5,yc-o[0]/2,yc+o[0]/2,zc-o[1]/2,zc+o[1]/2)).volume()
            best=min(best,v)
        print("   plug",pn,"through the channel: overlap %.1f mm3"%best, "PASSES" if best<0.05 else "BLOCKED")

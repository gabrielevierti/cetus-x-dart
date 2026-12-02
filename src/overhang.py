import numpy as np
from dart import *
def print_orient():
    P_=parts()
    flip=lambda m: m.rotate([180,0,0])
    o={'body':flip(P_['body']),'nose':P_['nose'],'tail_cap':flip(P_['tail_cap']),'ring':flip(P_['ring']),
       'motor_cup':flip(P_['motor_cup']),'dock':P_['dock']}
    out={}
    for k,m in o.items():
        bb=m.bounding_box(); out[k]=m.translate([-(bb[0]+bb[3])/2,-(bb[1]+bb[4])/2,-bb[2]])
    return out
if __name__=='__main__':
    for k,m in print_orient().items():
        t=m.to_mesh(); v=np.asarray(t.vert_properties)[:,:3]; f=np.asarray(t.tri_verts); tri=v[f]
        n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); a=np.linalg.norm(n,axis=1)/2; n/=(2*a[:,None]+1e-12)
        zc=tri[:,:,2].min(1)
        bad=(n[:,2]< -np.cos(np.radians(40)))&(zc>0.25)
        bb=m.bounding_box()
        print(f'{k:10s} size {bb[3]-bb[0]:.0f}x{bb[4]-bb[1]:.0f}x{bb[5]:.0f}  overhang>50deg area {a[bad].sum():.1f} mm2')
        if bad.any():
            c=tri[bad].mean(1); 
            # cluster coarse
            keys={}
            for ci,ai in zip(np.round(c/6)*6,a[bad]): keys[tuple(ci)]=keys.get(tuple(ci),0)+ai
            top=sorted(keys.items(),key=lambda x:-x[1])[:8]
            for kk,vv in top: print('    at',kk,'%.1f'%vv)

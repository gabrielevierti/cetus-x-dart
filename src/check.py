import math, time, numpy as np
from dart import *
t=time.time()
P_=parts(); H=hw()
for k,v in P_.items(): print(k, 'vol cm3 %.2f'%(v.volume()/1000), 'genus',v.genus(), 'bbox',np.round(v.bounding_box(),1), v.status())
print('build %.1fs'%(time.time()-t))
body,nose,cap=P_['body'],P_['nose'],P_['tail_cap']
air = body+nose+cap
# prop clearances
for i,pr in enumerate(H['props']):
    print('prop',i,'gap to airframe %.2f'%air.min_gap(pr,10), 'to next prop %.2f'%pr.min_gap(H['props'][(i+1)%4],30))
print('cam ∩ nose', (H['camera']^nose).volume())
print('fc ∩ body', (H['fc']^body).volume(), 'fc ∩ nose',(H['fc']^nose).volume())
print('cells ∩ body', (H['cells']^body).volume(), 'cells ∩ cap',(H['cells']^cap).volume(), H['z_cells'])
print('motors ∩ air', (H['motors']^air).volume())
dz=p.z_rib_top
dk=P_['dock'].translate([0,0,dz-p.dock_h])
print('dock ∩ body',(dk^body).volume(), 'dock stop: dock moved +0.5 ∩ body', (dk.translate([0,0,0.5])^body).volume())
def est_mass(m):
    V=m.volume(); A=m.surface_area()
    shell=min(V, A*0.8/1.0*0.5*2*0.5+A*0.4)  # ~0.8mm skin
    shell=min(V, A*0.8)
    return 1.24*(shell+0.15*(V-shell))/1000
tot=0
for k,v in P_.items():
    n={'motor_cup':4}.get(k,1); g=est_mass(v)*n; tot+=g; print(f'{k:10s} x{n}  ~{g:.1f} g')
print('frame total ~%.1f g  (stock frame+canopy 24.2 g)'%tot)
# CG estimate (flight config)
items=[]
for k,v in P_.items():
    n={'motor_cup':4}.get(k,1); g=est_mass(v)*n
    if k=='motor_cup': z=0
    elif k=='dock': z=p.z_rib_top-2
    else:
        z=np.mean(np.asarray(v.to_mesh().vert_properties)[:,2])
    items.append((g,z))
items += [(4*3.3,7.0),(4*0.93,15),(6.0,-4),(4.0,20),(25.4,np.mean(H['z_cells']))]  # motors, props, FC, cam+vtx, cells
G=sum(g for g,_ in items); zc=sum(g*z for g,z in items)/G
print('AUW ~%.1f g, CG z = %.1f mm (props at +12..17, ground at %.0f)'%(G,zc,p.z_tip))

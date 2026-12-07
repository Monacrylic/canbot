import trimesh, numpy as np
h=trimesh.load('out/print/hub_body.stl'); d=trimesh.load('out/print/deck_ring_template.stl')
print('hub bounds',h.bounds); print('deck template bounds',d.bounds, 'dia', d.extents[:2])
# hub printed floor on bed: z0 = ZH (136.2). deck at 170 -> z=33.8
for zz in (30.8,31.5,32.5,33.5,33.7):
    s=h.section(plane_origin=[0,0,zz],plane_normal=[0,0,1])
    v=np.asarray(s.vertices); r=np.hypot(v[:,0],v[:,1])
    print(zz, 'min r of hub material at this z: %.2f'%r.min(), 'max %.2f'%r.max())

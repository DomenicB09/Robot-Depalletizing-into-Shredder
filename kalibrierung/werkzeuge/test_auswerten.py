import json, numpy as np, cv2, tempfile, os
from pathlib import Path
import piper_kin as pk
import kalibrierung_auswerten as ka
rng=np.random.default_rng(0)
Rcb=np.column_stack([[0,-1,0],[-1,0,0],[0,0,-1]]).astype(float)
# leichte Kippung
from scipy.spatial.transform import Rotation as R
Rcb=R.from_euler('xyz',[1.2,-0.8,3.0],degrees=True).as_matrix()@Rcb
T_bc=np.eye(4);T_bc[:3,:3]=Rcb;T_bc[:3,3]=[0.52,-0.04,0.76]
T_ft=np.eye(4);T_ft[:3,:3]=np.column_stack([[1,0,0],[0,-1,0],[0,0,-1]]);T_ft[:3,3]=[-0.036,0.004,-0.006]
intr={'width':1280,'height':720,'fx':906.2,'fy':905.1,'ppx':658.7,'ppy':387.5,'model':'x','coeffs':[0,0,0,0,0]}
K,dist=ka.K_of(intr)
poses=json.load(open('kalib_posen.json'))['posen']
data={'kamera':{'intrinsik':intr},'posen':[],'start':{'shots':[]}}
vis=0
for p in poses:
    if not p['name'].startswith('Pose'): continue
    q=np.radians(p['deg']); T=pk.fk(q)@T_ft
    c=ka.project(K,dist,ka.inv(T_bc)@T,ka.obj_pts(0.03))
    inside=(c[:,0]>5).all() and (c[:,0]<1275).all() and (c[:,1]>5).all() and (c[:,1]<715).all()
    shots=[]
    for k in range(12):
        tags={}
        if inside: tags['1']={'ecken':(c+rng.normal(0,0.3,c.shape)).tolist(),'tiefe_m':0.5}
        shots.append({'tags':tags,'gelenke_mgrad':(np.array(p['deg'])*1000+rng.normal(0,20,6)).round().tolist()})
    vis+=inside
    data['posen'].append({'name':p['name'],'soll_grad':p['deg'],'shots':shots})
print('sichtbar',vis,'von',len(data['posen']))
markers=json.load(open('/mnt/user-data/outputs/kalibrierung/marker_config.json'))
r=ka.solve(data,markers)
print('rms px',round(r['rms_px'],3),'Kamerafehler mm',np.round((r['T_bc'][:3,3]-T_bc[:3,3])*1000,2),
      'Winkelfehler grad',round(np.degrees(R.from_matrix(r['T_bc'][:3,:3].T@T_bc[:3,:3]).magnitude()),3),
      'Markerfehler mm',np.round((r['T_ft'][:3,3]-T_ft[:3,3])*1000,2))
d=Path(tempfile.mkdtemp()); (d/'aufn').mkdir()
json.dump(data,open(d/'aufn'/'daten.json','w')); json.dump(markers,open(d/'marker_config.json','w'))
ka.main([str(d/'aufn'/'daten.json')])

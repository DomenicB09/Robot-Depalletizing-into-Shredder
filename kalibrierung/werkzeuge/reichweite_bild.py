import json, numpy as np, cv2, sys
from posen import orient, pose_for, solve
k=json.load(open(sys.argv[1])); T=np.array(k['T_base_cam']); Tcb=np.linalg.inv(T)
img=cv2.imread(sys.argv[2]); out=sys.argv[3]
K=k['intrinsik']; Km=np.array([[K['fx'],0,K['ppx']],[0,K['fy'],K['ppy']],[0,0,1]])
def proj(P):
    Pc=(Tcb[:3,:3]@np.asarray(P).T).T+Tcb[:3,3]; uv=(Km@Pc.T).T; return uv[:,:2]/uv[:,2:3]
Z=0.022+0.0125   # Wuerfelmitte 2,5 cm auf dem Brett
ov=img.copy(); step=0.02
cache={}
for x in np.arange(0.14,0.66,step):
    for y in np.arange(-0.30,0.32,step):
        cls=0
        if solve(pose_for((x,y,Z+0.008),orient(0,0,0))) is not None: cls=2
        elif any(solve(pose_for((x,y,Z+0.008),orient(t,np.degrees(np.arctan2(y,x)),0))) is not None for t in (15,30,45)): cls=1
        sq=proj([[x-step/2,y-step/2,0.022],[x+step/2,y-step/2,0.022],[x+step/2,y+step/2,0.022],[x-step/2,y+step/2,0.022]]).astype(np.int32)
        col={2:(60,180,60),1:(40,200,230),0:(60,60,220)}[cls]
        cv2.fillPoly(ov,[sq],col)
img=cv2.addWeighted(ov,0.35,img,0.65,0)
for x in np.arange(0.15,0.66,0.05):
    p=proj([[x,-0.3,0.022],[x,0.3,0.022]]).astype(int); cv2.line(img,tuple(p[0]),tuple(p[1]),(255,255,255),1,cv2.LINE_AA)
    t=proj([[x,0.30,0.022]])[0].astype(int); cv2.putText(img,f'x={x*100:.0f}cm',(t[0]+4,t[1]+4),cv2.FONT_HERSHEY_SIMPLEX,0.45,(255,255,255),1,cv2.LINE_AA)
for y in np.arange(-0.3,0.31,0.1):
    p=proj([[0.15,y,0.022],[0.65,y,0.022]]).astype(int); cv2.line(img,tuple(p[0]),tuple(p[1]),(255,255,255),1,cv2.LINE_AA)
def lab(t,p,c):
    cv2.putText(img,t,p,cv2.FONT_HERSHEY_SIMPLEX,0.6,(0,0,0),4,cv2.LINE_AA); cv2.putText(img,t,p,cv2.FONT_HERSHEY_SIMPLEX,0.6,c,2,cv2.LINE_AA)
lab('gruen: senkrecht greifbar',(15,25),(60,200,60)); lab('gelb: nur schraeg',(15,50),(40,220,240)); lab('rot: nicht erreichbar',(15,75),(80,80,240))
lab('Gitter: Roboter-KS, x = Abstand vor der Drehachse',(15,100),(255,255,255))
cv2.imwrite(out,img,[cv2.IMWRITE_JPEG_QUALITY,88])

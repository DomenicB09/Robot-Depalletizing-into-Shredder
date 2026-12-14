import sys, json, struct
sys.path.insert(0,'.')
import numpy as np
import go_zero as gz, sim_arm, stufe2 as s2
S='/mnt/user-data/uploads/robot-piper/kamera/20261214_203558/'
class FakeCam:
    def __init__(self): pass
    def snapshot(self,n=10): return np.load(S+'color.npy'), np.load(S+'depth_mm.npy').astype(float)/1000
    def close(self): pass
s2.Camera=FakeCam
c=sim_arm.Clock()
arm=sim_arm.SimArm(c,[0,0,0,0,0,0],mode=0x01,needs_reset=False,sag=0)
orig_send=arm.send
def send(i,d):
    orig_send(i,d)
    if i==0x159:   # Greifer: misst 24 mm, wenn zu
        w=struct.unpack('>i',bytes(d[:4]))[0]; arm.queue.append((0x2A8, struct.pack('>i', max(w,24000) if w<30000 else w)+b'\0\0\0\0'))
arm.send=send
class Bus:
    stats={}
    def recv(s,timeout_ms): return arm.recv(timeout_ms)
    def send(s,i,d): arm.send(i,d)
    def close(s): pass
gz.GsUsbBus=Bus
orig=gz.Robot; gz.Robot=lambda bus: orig(bus, clock=c)
code=s2.main(['--execute','--cubes','10','--vel','16','--speed','48','--max-tracking','30','--grip-time','0.8','--testreihe','--objekte','--effort','2'])
print('code',code,'sim',round(c.t),'s')

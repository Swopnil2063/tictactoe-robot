# SOFTWARE-ONLY TEST for jog_arm.py. It uses fake motors and never opens a real port.
# Run from the project folder:  python arm/tests/simulate_jog.py
#
# The main thing it checks: torque is turned off ONLY by q + RELEASE or by Ctrl+C,
# never because of an error.

import sys,types,builtins,time as T,random
import os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
random.seed(1)
failures=[]
clock=[0.0]; T.sleep=lambda s:clock.__setitem__(0,clock[0]+s); T.monotonic=lambda:clock[0]
import dynamixel_sdk as d
sag={11:0,12:-15,13:12,14:-4}
def fresh():
    S.clear()
    for i,p in {11:2001,12:2219,13:1159,14:2973,15:2671}.items():
        S[i]={64:0,70:0,84:800,116:p,132:p,126:-84,146:30,48:4095,52:0,100:885,108:0,112:0}
S={}; offs=[]; cfg={}
class Port:
    is_using=False
    def __init__(s,n):pass
    def openPort(s):return True
    def setBaudRate(s,b):return True
    def closePort(s):pass
    def clearPort(s):pass
def rd(p,i,a):
    if cfg.get('dead') and cfg['dead']():return 0,-3001,0
    if random.random()<cfg.get('loss',0):return 0,-3001,0
    m=S[i]
    if a==132 and m[64]:
        tgt=m[116]+sag[i]
        if cfg.get('block')==i: tgt=max(min(tgt,1190),0)
        dlt=tgt-m[132]; m[132]+=max(-8,min(8,dlt))
    v=m[a]
    if a==126 and cfg.get('hot')==i and m[116]>1170: v=400
    return v%(2**(32 if a in(116,132) else 16)),0,0
def wr(p,i,a,v):
    if cfg.get('dead') and cfg['dead']():return -3001,0
    if random.random()<cfg.get('loss',0):return -3001,0
    if a==64 and v==0: offs.append(i)
    S[i][a]=v; return 0,0
class Pk:
    def __init__(s,v):pass
for n in(1,2,4):
    setattr(Pk,f'read{n}ByteTxRx',lambda s,p,i,a:rd(p,i,a)); setattr(Pk,f'write{n}ByteTxRx',lambda s,p,i,a,v:wr(p,i,a,v))
d.PortHandler=Port; d.PacketHandler=Pk
keys=[]
ms=types.ModuleType('msvcrt'); ms.kbhit=lambda:kb(); 
state=[0]
def kb():
    state[0]^=1
    if state[0]: 
        if not keys: raise SystemExit('out of keys')
        return True
    return False
def g():
    k=keys.pop(0)
    if k=='^': raise KeyboardInterrupt
    if callable(k): k(); return 'z'
    return k
ms.getwch=g; sys.modules['msvcrt']=ms
import jog_arm
def run(name,ks,ans,reset=True,off=None,**c):
    if reset: fresh()
    offs.clear(); cfg.clear(); cfg.update(c); keys[:]=ks; state[0]=0; a=iter(ans)
    builtins.input=lambda p='':next(a)
    print('\n#####',name)
    try: jog_arm.jog_arm()
    except SystemExit as e: print('END',e)
    ok = (offs == ([11,12,13,14,15] if off else []))
    print('RESULT', 'PASS' if ok else 'FAIL', '-', name)
    if not ok: failures.append(name)
run('normal sag, release',off=True,ks=list('+++-bp q'),ans=['JOG','RELEASE'])
run('blocked joint',off=True,ks=list('+'*6)+['q'],ans=['JOG','RELEASE'],block=13)
sag[13]=-90; run('sag beyond limit',['+','q'],['JOG','']); sag[13]=12
run('overcurrent',off=True,ks=['+','q'],ans=['JOG','RELEASE'],hot=13)
run('10% lost packets',off=True,ks=list('++q'),ans=['JOG','RELEASE'],loss=.1)
run('ctrl-c while holding',off=True,ks=['+','^'],ans=['JOG'])
run('ctrl-c, 10% loss',off=True,ks=['^'],ans=['JOG'],loss=.1)
run('ctrl-c key code',off=True,ks=['\x03'],ans=['JOG'])
def boom(): raise KeyboardInterrupt
run('ctrl-c, cable dead',[lambda:(cfg.__setitem__('dead',lambda:True),boom())],['JOG'])
n=[0]
def mid():
    n[0]+=1
    if n[0]==40: raise KeyboardInterrupt
    return False
run('ctrl-c during startup',off=True,ks=[],ans=['JOG'],dead=mid)
run('cable dies',['+',lambda:cfg.__setitem__('dead',lambda:True),'+'],['JOG'])
run('reattach after crash',off=True,ks=['+','q'],ans=['JOG','RELEASE'],reset=False)
run('motor 12 shuts down',[lambda:(S[12].__setitem__(64,0),S[12].__setitem__(70,32)),'+','q'],['JOG',''])

print()
if failures:
    print('FAILED:', failures)
    sys.exit(1)
print('ALL PASS')

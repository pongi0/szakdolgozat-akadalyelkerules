
from microbit import *
from enum import *
from distance import DISTANCE
from nezha_2 import *
import math
import music
s1 = DISTANCE(J2)
s2 = DISTANCE(J1)
nz = NEZHA_V2()
SWAP = False
SIDE = 1       
WD = 25        
STEP = 20       
MAXR = 70     
SC = 0.7      
KW = 1.0       
KMAX = 25     
OC1 = 5        
OC2 = 45     
V = 20
CMS = 12       
HW = 17
N = 72
O1 = 0
D1 = 1
O2 = 180
D2 = 1
SW1 = 180
SS = 10
RS = 30
RW = 0.15
NR = 3
RNG = 150
x = y = hd = 0.0
H0 = 0
tp = 0
def drive(a, b, c):
 w_update()
 for _ in range(2):
  try:
   nz.nezha2MotorSpeedCtrolExport(motor.A, a)
   nz.nezha2MotorSpeedCtrolExport(motor.B, b)
   nz.nezha2MotorSpeedCtrolExport(motor.C, c)
   return
  except OSError:
   sleep(0.1)
def stop():
 for m in (motor.A, motor.B, motor.C, motor.D):
  for _ in range(2):
   try:
    nz.nezha2MotorStop(m)
    break
   except OSError:
    sleep(0.1)
 w_update()
def fwd():
 drive(V, -V, -V)
def reverse(t):
 drive(-V, V, V)
 t0 = running_time()
 while running_time() - t0 < t * 1000:
  w_update()
  sleep(0.05)
 stop()
 sleep(0.3)
WM = (motor.A, motor.B, motor.C)
wl = [-1, -1, -1]
wd = [0.0, 0.0, 0.0]
def w_update():
 for i in range(3):
  try:
   a = nz.readServoAbsolutePostion(WM[i])
  except OSError:
   continue
  if a is None:
   continue
  if wl[i] >= 0:
   d = (a - wl[i] + 540) % 360 - 180
   wd[i] += d
  wl[i] = a
def w_log():
 global wd
 wlog('K', int(wd[0]), int(wd[1]), int(wd[2]))
 wd = [0.0, 0.0, 0.0]
def mv(d, a):
 for _ in range(2):
  try:
   nz.Motorspeed(motor.D, d, a, MotorFunction.degrees)
   return
  except OSError:
   sleep(0.2)
def rd(s, n=1):
 v = []
 for _ in range(n):
  for _ in range(3):
   try:
    r = s.get_distance(0)
    if r and r > 0:
     v.append(r)
    break
   except OSError:
    sleep(0.1)
  if n > 1:
   sleep(0.02)
 if not v:
  return None
 v.sort()
 return v[(len(v) - 1) // 2]
def spin(r, v):
 if r:
  drive(-v, -v, -v)
 else:
  drive(v, v, -v)
def eo(t, c):
 return (t - c + 540) % 360 - 180
def turn(a):
 if a == 0:
  return 0
 stop()
 sleep(0.3)
 tg = (compass.heading() + a) % 360
 button_b.was_pressed()
 last = 0
 sc = 1.0
 for i in range(25):
  if button_b.was_pressed():
   stop()
   return None
  e = eo(tg, compass.heading())
  if abs(e) <= 5:
   break
  if last and (e > 0) != (last > 0):
   sc *= 0.6
  last = e
  if abs(e) > 40:
   v, t = 28, 0.3
  elif abs(e) > 15:
   v, t = 22, 0.18
  else:
   v, t = 18, 0.1
  spin((e > 0) != SWAP, v)
  sleep(max(0.05, t * sc))
  stop()
  sleep(0.3)
 stop()
 sleep(0.2)
 w_log()
 return 1
def back(a):
 sleep(0.6)
 while a > 0:
  s = min(RS, a)
  mv(direction.counterclockwise, s)
  sleep(RW + s * 0.015)
  a -= s
 sleep(1)
def add(p, r, o, d, pos):
 if r:
  i = int(((o + d * pos + 180) % 360) // 5) % N
  v = min(float(r), 200.0)
  if p[i] < 0 or v < p[i]:
   p[i] = v
def scan():
 p = [-1.0] * N
 pos = 0
 while pos <= SW1:
  if button_b.was_pressed():
   if pos:
    back(pos)
   return None
  sleep(0.1)
  add(p, rd(s1, NR), O1, D1, pos)
  sleep(0.03)
  add(p, rd(s2, NR), O2, D2, pos)
  if pos + SS <= SW1:
   mv(direction.clockwise, SS)
   sleep(0.2 + SS * 0.01)
  pos += SS
 back(pos - SS)
 if max(p) < 0:
  return [0.0] * N
 q = list(p)
 for i in range(N):
  if p[i] < 0:
   L = R = -1.0
   for s in range(1, N):
    if L < 0 and p[(i - s) % N] >= 0:
     L = p[(i - s) % N]
    if R < 0 and p[(i + s) % N] >= 0:
     R = p[(i + s) % N]
    if L >= 0 and R >= 0:
     break
   q[i] = min(L, R)
 return q
LG = None
LT = 0
LB = 0
def wlog(ev, *v):
 global LG, LB
 if LG is None:
  return
 f = [str(k) for k in v] + ['', '', '']
 s = 'WF,%d,%s,%s,%s,%s,%d,%d,%d\n' % (running_time() - LT, ev, f[0], f[1], f[2], int(x), int(y), int(hd))
 if LB + len(s) > 25000:
  return
 try:
  LG.write(s)
  LB += len(s)
 except OSError:
  LG = None
def lopen():
 global LG, LT, LB
 lclose('STOP')
 try:
  LG = open('measurement.txt', 'w')
  LG.write('alg,t,ev,a,b,c,x,y,h\n')
 except OSError:
  LG = None
  return
 LT = running_time()
 LB = 0
 wlog('START', SIDE, WD)
def lclose(res):
 global LG
 if LG is None:
  return
 wlog('E', res)
 try:
  LG.close()
 except OSError:
  pass
 LG = None
def adv(ms, sign=1):
 global x, y
 m = ms * CMS / 1000
 w = math.radians(hd)
 x += sign * m * math.cos(w)
 y += sign * m * math.sin(w)
 return m
def head():
 global hd
 hd = eo(compass.heading(), H0)
def tgo(p):
 global tp
 d = p - tp
 while d:
  s = min(RS, abs(d))
  mv(direction.clockwise if d > 0 else direction.counterclockwise, s)
  sleep(RW + s * 0.015 + 0.1)
  d -= s if d > 0 else -s
 tp = p
 sleep(0.25)
def cm(s):
 r = rd(s, NR)
 if r is None:
  return -1, 0
 return r * SC, int(r)
def measure():
 tgo(0)
 f, rf = cm(s1)
 sn = s1 if SIDE > 0 else s2
 r = {}
 raw = {}
 for p in (45, 90, 135):
  tgo(p)
  a = p if SIDE > 0 else 180 - p
  r[a], raw[a] = cm(sn)
 tgo(0)
 return f, r, '%d;%d;%d;%d' % (rf, raw[45], raw[90], raw[135])
def ok(v):
 return 0 < v < MAXR
def pair(r, a, b):
 wa, wb = math.radians(a * SIDE), math.radians(b * SIDE)
 x1, y1 = r[a] * math.cos(wa), r[a] * math.sin(wa)
 x2, y2 = r[b] * math.cos(wb), r[b] * math.sin(wb)
 dx, dy = x1 - x2, y1 - y2
 L = math.sqrt(dx * dx + dy * dy)
 if L < 5:
  return None
 return abs(x1 * dy - y1 * dx) / L, math.degrees(math.atan2(dy, dx))
def wall(r):
 if not ok(r[90]):
  return None, 0.0
 best = None
 for a, b in ((45, 90), (90, 135)):
  if ok(r[a]) and ok(r[b]):
   c = pair(r, a, b)
   if c and abs(c[1]) <= 30 and (best is None or abs(c[1]) < abs(best[1])):
    best = c
 if best is None:
  return r[90], 0.0
 return best
def tn(a, code, v=-1):
 a = int(eo(a, 0))
 if abs(a) < 6:
  return True
 wlog('D', a, v if v >= 0 else '', code)
 if turn(a) is None:
  return False
 head()
 return True
def straight(L, stopd=-1):
 if L < 3:
  return True
 tgo(0)
 fwd()
 t0 = running_time()
 blk = 0
 while running_time() - t0 < L * 1000 / CMS:
  if button_b.was_pressed():
   stop()
   m = adv(running_time() - t0)
   w_log()
   wlog('M', int(m), 'B', '')
   return False
  w_update()
  if stopd > 0:
   r = rd(s1)
   blk = blk + 1 if r and r * SC < stopd else 0
   if blk >= 2:
    break
  sleep(0.05)
 stop()
 m = adv(running_time() - t0)
 w_log()
 wlog('M', int(m), 'O' if blk >= 2 else 'T', '')
 sleep(0.3)
 return True
def acquire():
 tgo(0)
 head()
 ts = running_time()
 p = scan()
 if p is None:
  return None
 v = [k for k in p if k > 0]
 wlog('S', int(p[36]), int(min(v)) if v else 0, running_time() - ts)
 wlog('P', ';'.join(str(int(p[i])) for i in range(0, N, 2)))
 bi = -1
 for i in range(N):
  if 0 < p[i] < RNG and (bi < 0 or p[i] < p[bi]):
   bi = i
 if bi < 0:
  wlog('D', 0, 40, 'X')
  return False if straight(40, WD) else None
 d = p[bi] * SC
 if not tn(bi * 5 - 180, 'A', int(d)):
  return None
 if not straight(d - WD + 5, WD):
  return None
 if not tn(-SIDE * 90, 'A'):
  return None
 return True
def step():
 global ph, lost
 head()
 f, r, raw = measure()
 dist, psi = wall(r)
 wlog('Q', raw, int(dist) if dist else -1, int(psi))
 if dist is None and (ok(r[135]) or (ph == 1 and lost < 2)):
  lost += 1
  L = OC1
  if ok(f):
   L = min(L, f - WD)
  wlog('D', 0, int(L), 'O')
  if not straight(L, WD):
   return False
  if not tn(SIDE * 90, 'O'):
   return False
  return straight(OC2, WD)
 if ok(f) and f < WD + 10:
  lost = 0
  return tn(-SIDE * 90, 'C', int(f))
 if dist is None:
  if ok(r[45]):
   return straight(10, WD)
  ph = 0
  return True
 lost = 0
 ph = 1
 t = psi + SIDE * max(-KMAX, min(KMAX, KW * (dist - WD)))
 if not tn(t, 'P', int(dist)):
  return False
 L = STEP
 if ok(f):
  L = min(L, f - WD)
 return straight(L, WD)
def off():
 global run
 run = False
 stop()
 lclose('STOP')
 try:
  tgo(0)
 except OSError:
  pass
 music.play(music.POWER_DOWN)
stop()
sleep(0.5)
compass.calibrate()
music.play(music.POWER_UP)
sleep(1)
button_a.was_pressed()
button_b.was_pressed()
run = False
ph = 0
lost = 0
while True:
 try:
  if button_b.was_pressed():
   off()
  if button_a.was_pressed():
   H0 = compass.heading()
   x = y = hd = 0.0
   lopen()
   w_update()
   wd = [0.0, 0.0, 0.0]
   run = True
   ph = 1
   lost = 2
   button_b.was_pressed()
  if run:
   if ph == 0:
    a = acquire()
    if a is None:
     off()
    elif a:
     ph = 1
     lost = 0
   elif not step():
    off()
  sleep(0.05)
 except OSError:
  run = False
  try:
   stop()
  except OSError:
   pass
  lclose('ERR')
  music.play(music.WAWAWAWAA)
  sleep(1)
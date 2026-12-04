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
HW = 17
N = 72
STOPD = 55
O1 = 0
D1 = 1
O2 = 180
D2 = 1
SW1 = 180
SS = 10
RS = 30
RW = 0.15
NR = 3
V = 20
CW = 29
GD = 300
GA = 0
GR = 25
RNG = 150
JMP = 40
SEG = 120
SEGF = 50
WD = 40
KW = 1.0
HT = 10
LV = 15
MAXF = 1500
CMS = 20
hw = HW
x = y = hd = 0.0
GX = GY = 0.0
H0 = 0
mode = 0
side = 1
hb = dfol = 9999.0
fl = 0.0
def drive(a, b, c):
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
def fwd():
 drive(V, -V, -V)
def reverse(t):
 drive(-V, V, V)
 sleep(t)
 stop()
 sleep(0.3)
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
def ca(d):
 if d <= hw:
  return 90.0
 return math.degrees(math.asin(hw / d))
def pt(r, a):
 w = math.radians(hd + a)
 return x + r * math.cos(w), y + r * math.sin(w)
def dgo(px, py):
 return math.sqrt((GX - px) ** 2 + (GY - py) ** 2)
def gbr():
 return eo(math.degrees(math.atan2(GY - y, GX - x)), hd)
def fd(p, a):
 if max(p) <= 0:
  return 0.0
 m = 200.0
 for i in range(N):
  v = p[i]
  if v > 0:
   b = math.radians(i * 5 - 180 - a)
   f = v * math.cos(b)
   if 0 < f < m and abs(v * math.sin(b)) < CW:
    m = f
 return m
def ends(p):
 r = []
 for i in range(N):
  j = (i + 1) % N
  a = p[i]
  b = p[j]
  if min(a, b) < RNG and ((a < RNG) != (b < RNG) or abs(a - b) > JMP):
   if a < b:
    k, s = i, -1
   else:
    k, s = j, 1
   d = p[k]
   if d <= 0:
    continue
   t = int(eo(k * 5 - 180 - s * (ca(d) + 5), 0))
   if fd(p, t) < 40:
    continue
   ox, oy = pt(d, k * 5 - 180)
   r.append((d + dgo(ox, oy), t, s))
 return r
def follow(p):
 bi = -1
 for i in range(N):
  a = i * 5 - 180
  if p[i] > 0 and a * side > 0 and (bi < 0 or p[i] < p[bi]):
   bi = i
 if bi < 0 or p[bi] >= RNG:
  t = side * 60
 else:
  t = bi * 5 - 180 - side * 90
  t += side * max(-45, min(45, KW * (p[bi] - WD)))
 for _ in range(6):
  t = int(eo(t, 0))
  f = fd(p, t)
  if f >= SEGF + 30:
   return t, SEGF
  t -= side * 30
 return 180, 0
def plan(p):
 global mode, hb, dfol, side, fl
 dg = dgo(x, y)
 if dg < GR:
  return None, 0
 if mode == 0:
  g = gbr()
  f = fd(p, g)
  if f >= min(dg, 100):
   hb = 9999.0
   return g, min(SEG, dg) if f > dg + 10 else min(SEG, f - 30)
  best = None
  for e in ends(p):
   if best is None or e[0] < best[0]:
    best = e
  if best and best[0] <= hb + HT:
   hb = min(hb, best[0])
   side = best[2]
   return best[1], min(SEG, fd(p, best[1]) - 30)
  mode = 1
  fl = 0.0
  dfol = 9999.0
  if best:
   side = best[2]
 else:
  if fl > MAXF:
   return None, -1
 dr = 9999.0
 for i in range(N):
  v = p[i]
  if v <= 0:
   continue
  a = i * 5 - 180
  if v < RNG:
   ox, oy = pt(v, a)
   dfol = min(dfol, dgo(ox, oy))
  rx, ry = pt(max(0.0, min(v, RNG) - HW), a)
  dr = min(dr, dgo(rx, ry))
 if fl > 0 and dr < dfol - LV:
  mode = 0
  hb = 9999.0
  return plan(p)
 return follow(p)
LG = None
LT = 0
LB = 0
def wlog(ev, *v):
 global LG, LB
 if LG is None:
  return
 f = [str(k) for k in v] + ['', '', '']
 s = 'TB,%d,%s,%s,%s,%s,%d,%d,%d\n' % (running_time() - LT, ev, f[0], f[1], f[2], int(x), int(y), int(hd))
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
 wlog('START', GD, GA)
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
def go(L):
 global x, y
 fwd()
 t0 = running_time()
 T = L * 1000 / CMS
 blk = 0
 d = None
 while running_time() - t0 < T:
  if button_b.was_pressed():
   stop()
   return None
  d = rd(s1)
  blk = blk + 1 if d and d < STOPD else 0
  if blk >= 2:
   break
  sleep(0.05)
 m = (running_time() - t0) * CMS / 1000
 stop()
 w = math.radians(hd)
 x += m * math.cos(w)
 y += m * math.sin(w)
 wlog('M', int(m), 'O' if blk >= 2 else 'T', int(d) if d else '')
 return m
def off():
 global run
 run = False
 stop()
 lclose('STOP')
 music.play(music.POWER_DOWN)
stop()
sleep(0.5)
compass.calibrate()
music.play(music.POWER_UP)
sleep(1)
button_a.was_pressed()
button_b.was_pressed()
run = False
while True:
 try:
  if button_b.was_pressed():
   off()
  if button_a.was_pressed():
   H0 = compass.heading()
   x = y = hd = 0.0
   GX = GD * math.cos(math.radians(GA))
   GY = GD * math.sin(math.radians(GA))
   mode = 0
   hb = 9999.0
   fl = 0.0
   lopen()
   run = True
   button_b.was_pressed()
  if run:
   stop()
   sleep(0.3)
   hd = eo(compass.heading(), H0)
   ts = running_time()
   p = scan()
   if p is None:
    off()
    continue
   v = [k for k in p if k > 0]
   wlog('S', int(p[36]), int(min(v)) if v else 0, running_time() - ts)
   wlog('P', ';'.join(str(int(p[i])) for i in range(0, N, 2)))
   t, L = plan(p)
   p = None
   if t is None:
    run = False
    stop()
    lclose('GOAL' if L == 0 else 'FAIL')
    display.show(Image.HAPPY if L == 0 else Image.SAD)
    music.play(music.POWER_UP if L == 0 else music.WAWAWAWAA)
    continue
   wlog('D', int(t), int(L), 'G' if mode == 0 else 'F')
   display.show('G' if mode == 0 else 'F', wait=False)
   if L < 10:
    reverse(0.5)
    w = math.radians(hd)
    x -= 0.5 * CMS * math.cos(w)
    y -= 0.5 * CMS * math.sin(w)
    wlog('R', 500)
    continue
   if turn(t) is None:
    off()
    continue
   hd = eo(compass.heading(), H0)
   m = go(L)
   if m is None:
    off()
    continue
   if mode == 1:
    fl += m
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
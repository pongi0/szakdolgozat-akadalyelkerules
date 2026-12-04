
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
TH = (150, 120, 100, 80, 65, 50)
BL = 140
MINMX = 70
GAPK = 30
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
DT = 7000
HOLD = False
KP = 0.4
MC = 6
LA = 100
CW = 29
CMS = 10
WHEEL = 6.0 * math.pi
ENC = motor.C
hw = HW
x = y = hd = 0.0
H0 = 0
dc = ''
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
def fwd(c):
 drive(V + c, c - V, c - V)
def reverse(t):
 drive(-V, V, V)
 t0 = running_time()
 while running_time() - t0 < t * 1000:
  enc_update()
  sleep(0.05)
 stop()
 enc_update()
 sleep(0.3)
ea = 0.0
edeg = 0.0
eok = False
def enc_reset():
 global ea, edeg, eok
 edeg = 0.0
 eok = False
 for _ in range(2):
  try:
   ea = nz.readServoAbsolutePostion(ENC)
   eok = True
   return
  except OSError:
   sleep(0.05)
def enc_update():
 global ea, edeg, eok
 w_update()
 try:
  a = nz.readServoAbsolutePostion(ENC)
 except OSError:
  return
 if eok:
  edeg += (a - ea + 540) % 360 - 180
 ea = a
 eok = True
def enc_cm(ms):
 if eok and edeg != 0:
  return abs(edeg) / 360 * WHEEL
 return ms * CMS / 1000
WM = (motor.A, motor.B, motor.C)
wl = [None, None, None]
wd = [0.0, 0.0, 0.0]
def w_update():
 for i in range(3):
  try:
   a = nz.readServoAbsolutePostion(WM[i])
  except OSError:
   continue
  if wl[i] is not None:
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
def hc(tg):
 c = int(max(-MC, min(MC, eo(tg, compass.heading()) * KP)))
 return -c if SWAP else c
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
def ca(d):
 if d <= hw:
  return 90.0
 return math.degrees(math.asin(hw / d))
def pick(p, th, lim):
 b0 = -1
 for i in range(N):
  if p[i] < th:
   b0 = i
   break
 if b0 < 0:
  return 0
 best = None
 bw = -999
 k = 1
 while k < N:
  if p[(b0 + k) % N] >= th:
   s = k
   while k + 1 < N and p[(b0 + k + 1) % N] >= th:
    k += 1
   dL = p[(b0 + s - 1) % N]
   dR = p[(b0 + k + 1) % N]
   mx = max(p[(b0 + j) % N] for j in range(s, k + 1))
   lo = (b0 + s - 1) * 5 - 180 + ca(dL)
   hi = (b0 + k + 1) * 5 - 180 - ca(dR)
   if lo <= hi and mx >= min(dL, dR) + GAPK and mx >= MINMX:
    while (lo + hi) / 2 > 180:
     lo -= 360
     hi -= 360
    while (lo + hi) / 2 <= -180:
     lo += 360
     hi += 360
    if lim < 180:
     lo = max(lo, -lim)
     hi = min(hi, lim)
    if lo <= hi:
     if hi - lo > 40:
      t = int(max(lo + 15, min(0, hi - 15)))
     else:
      t = int((lo + hi) / 2)
     w = hi - lo - abs(t) / 2
     if w > bw:
      bw = w
      best = t
  k += 1
 return best
def clear(p):
 if max(p) <= 0:
  return False
 for i in range(N):
  a = math.radians(i * 5 - 180)
  x = p[i] * math.cos(a)
  if 0 < x < LA and abs(p[i] * math.sin(a)) < CW:
   return False
 return True
def decide(p):
 global hw, dc
 if clear(p):
  dc = 'C'
  return 0, True
 dc = 'G'
 for lim in (BL, 180):
  for h in (HW, 13):
   hw = h
   for th in TH:
    t = pick(p, th, lim)
    if t is not None:
     hw = HW
     return t, True
 hw = HW
 if min(p[70], p[71], p[0], p[1]) >= 50:
  dc = 'B'
  return 180, True
 dc = 'X'
 return 0, False
LG = None
LT = 0
LB = 0
def wlog(ev, *v):
 global LG, LB
 if LG is None:
  return
 f = [str(k) for k in v] + ['', '', '']
 s = 'FTG,%d,%s,%s,%s,%s,%d,%d,%d\n' % (running_time() - LT, ev, f[0], f[1], f[2], int(x), int(y), int(hd))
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
 wlog('START')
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
def moved(m, sign):
 global x, y
 w = math.radians(hd)
 x += sign * m * math.cos(w)
 y += sign * m * math.sin(w)
 return m
def back_up(t):
 enc_reset()
 reverse(t)
 w_log()
 moved(enc_cm(t * 1000), -1)
 wlog('R', int(t * 1000))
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
need = False
blk = 0
fails = 0
tgh = 0
t0 = 0
lc = 0
while True:
 try:
  if button_b.was_pressed():
   if run and not need:
    stop()
    enc_update()
    w_log()
    wlog('M', int(moved(enc_cm(running_time() - t0), 1)), 'B', '')
   off()
  if button_a.was_pressed():
   H0 = compass.heading()
   x = y = hd = 0.0
   lopen()
   w_update()
   wd = [0.0, 0.0, 0.0]
   run = True
   need = True
   fails = 0
   button_b.was_pressed()
  if run:
   if need:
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
    t, ok = decide(p)
    wlog('D', int(t), '', dc)
    display.scroll(str(t), wait=False)
    p = None
    h0 = compass.heading()
    if ok:
     a = turn(t)
     fails = 0
    else:
     fails += 1
     back_up(0.8)
     a = 0
     if fails >= 2:
      wlog('D', 180, '', 'B')
      a = turn(180)
      fails = 0
    if a is None:
     off()
     continue
    hd = eo(compass.heading(), H0)
    if not ok:
     continue
    tgh = (h0 + t) % 360
    sleep(0.3)
    lc = hc(tgh) if HOLD else 0
    enc_reset()
    fwd(lc)
    t0 = running_time()
    need = False
    blk = 0
   else:
    enc_update()
    d = rd(s1)
    if d and d < STOPD:
     blk += 1
    else:
     blk = 0
    if blk >= 2:
     stop()
     enc_update()
     w_log()
     wlog('M', int(moved(enc_cm(running_time() - t0), 1)), 'O', int(d) if d else '')
     if d and d < 30:
      back_up(0.7)
     need = True
    elif running_time() - t0 > DT:
     stop()
     enc_update()
     w_log()
     wlog('M', int(moved(enc_cm(running_time() - t0), 1)), 'T', int(d) if d else '')
     need = True
    elif HOLD:
     c = hc(tgh)
     if c != lc:
      lc = c
      fwd(c)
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
from math import *
import numpy as n
def play(e,z):
 x,y,a=e[2];c,s=cos(a),sin(a);H=.069;R=H+.079;T=R+.0035;G=.0205
 h=0,-.035,.195,0,.04
 q=n.array(h)
 def m(k,*p):
  nonlocal q
  u=q
  for j in range(k):
   t=(j+1)/k;q=u+(p-u)*(t*t*(3-2*t));X,Y,Z,A,g=q;Y-=.324
   b=acos(max(-1,min(1,(X*X+Y*Y-.265**2-.245**2)/(2*.265*.245))))
   r=atan2(Y,X)-atan2(.245*sin(b),.265+.245*cos(b))
   yield r,b,Z,A-r-b,g,g
 yield from m(25,*h)
 for i,(X,Y,b) in enumerate(e[:2]):
  d=i*2-1
  X+=-d*.022*cos(b)+.0085*sin(b);Y+=-d*.022*sin(b)-.0085*cos(b)
  U=x+d*(.0685-.022)*c+.0045*s;V=y+d*(.0685-.022)*s-.0045*c
  def f(k,X,Y,Z,g=G,b=a):return m(k,X,Y,Z,b+pi/2,g)
  for k,Z,g in [(70,.18,.04),(54,H,.04),(30,H,G),(53,.202,G)]:yield from f(k,X,Y,Z,g,b)
  if i:yield from f(80,U,V-.1,.202)
  yield from f(52 if i else 95,U,V,.202)
  yield from f(40,U,V,T)
  for r,b in [(0,0)]+[(r,a+l*pi+2*pi*((j+1)//2)*(-1)**j/N)for r,N in [(.0036,8),(.0072,14),(.0098,18)]for j in range(N//2)for l in (0,1)]:
   if r:
    yield from f(10,*q[:2],T)
    yield from f(12,U+r*cos(b),V+r*sin(b),T)
   w=[]
   for _ in range(56):
    t=z()
    if t<R-.0025:break
    w.append(t)
    if len(w)>6 and w[-6]-t<.00012:break
    yield from f(1,*q[:2],t-.00027)
   if z()<R-.0025:break
  else:
   for k in 40,80:yield from f(k,*q[:2],.202)
   return
  for k,Z,g in [(45,H+.042+.001,G),(28,H+.042+.001,.03),(52,.196,.03)]:yield from f(k,*q[:2],Z,g)
 for k in 62,80:yield from m(k,*h)

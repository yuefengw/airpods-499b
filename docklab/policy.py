"""Target generator. No simulator dependency or access to the scoring function."""
from math import cos, sin, atan2, acos, pi
import numpy as np

HOME = (0., -.035, .195, 0.)
ARM = (.265,.245,.324)
OPEN, CLOSED = .040, .0205
HEAD, RIM, FLOOR = .069, .079, .042

def ik(x,y,z,a,g):
    r,s,base = ARM
    y -= base
    elbow=acos(max(-1.,min(1.,(x*x+y*y-r*r-s*s)/(2*r*s))))
    shoulder=atan2(y,x)-atan2(s*sin(elbow),r+s*cos(elbow))
    return (shoulder,elbow,z,a-shoulder-elbow,g,g)


def offsets(v,a):
    yield 0.,0.
    if v==2:
        for j in range(6):
            angle=j*pi/3
            yield .0048*cos(angle),.0048*sin(angle)
    elif v in (3,4,5,6,7,8):
        # v7 prioritises offsets transverse to the self-centring jaws.
        rings=((.0044,8),(.0082,16)) if v==3 else ((.0036,8),(.0072,14),(.0098,18))
        for r,n in rings:
            for j in range(n//2):
                for side in (0,1):
                    angle=a+(0 if v>=7 else pi/2)+side*pi+2*pi*((j+1)//2)*(-1)**j/n
                    yield r*cos(angle),r*sin(angle)


def plan(eye,version,read_z=None,read_gap=None):
    # One noisy look. Starting at v2 the lift encoder is available as well.
    if version not in range(9):
        raise ValueError(version)
    pods,dock=eye[:2],eye[2]
    if version==0:
        pods=((-0.207,.018,0.),(-.105,-.070,0.))
        dock=(.136,0.,0.)
    x,y,a=dock
    last=np.array((*HOME,OPEN))
    def move(name,n,goal,who):
        nonlocal last
        target=np.array(goal)
        start=last
        for k in range(1,n+1):
            t=k/n
            last=start+(target-start)*(t*t*(3-2*t))
            yield who,name,ik(*last)
    yield from move('home',25,last,0)
    for i,(px,py,angle) in enumerate(pods):
        sign=2*i-1
        # Tool centre is offset from the stem. Grip across the head, front to back.
        px += -sign*.022*cos(angle)+.0085*sin(angle)
        py += -sign*.022*sin(angle)-.0085*cos(angle)
        bx=x+sign*(.0685-.022)*cos(a)+.0045*sin(a)
        by=y+sign*(.0685-.022)*sin(a)-.0045*cos(a)
        def go(label,n,x0,y0,z0,a0,g0):
            return move(label,n,(x0,y0,z0,a0+pi/2,g0),i)
        yield from go('align',70,px,py,.180,angle,OPEN)
        yield from go('descend',54,px,py,HEAD,angle,OPEN)
        if version==7:
            # During closing, translate the wrist toward the jaw that met
            # the housing first. Only the two jaw displacements are used.
            for tick in range(45):
                ja,jb=read_gap()
                dy=np.clip((jb-ja)*.23,-.00065,.00065)
                px-=sin(angle)*dy
                py+=cos(angle)*dy
                g=max(CLOSED,.035-tick*.00042)
                yield from go('centre',1,px,py,HEAD,angle,g)
        elif version==5:
            yield from go('pinch',30,px,py,HEAD,angle,.0228)
            yield from go('unseat',24,px,py,HEAD+.018,angle,.0228)
            yield from go('secure',12,px,py,HEAD+.018,angle,CLOSED)
        else:
            yield from go('pinch',30,px,py,HEAD,angle,CLOSED)
        yield from go('lift',53,px,py,.202,angle,CLOSED)
        if version>=6 and i:
            yield from go('bypass',80,bx,by-.100,.202,a,CLOSED)
            yield from go('transfer',52,bx,by,.202,a,CLOSED)
        else:
            yield from go('transfer',95,bx,by,.202,a,CLOSED)
        if version<2:
            yield from go('insert',65,bx,by,HEAD+FLOOR+.001,a,CLOSED)
        else:
            height=HEAD+RIM+{2:.002,3:.002,4:.0013,5:.0032,6:.0035,7:.0025,8:.0035}[version]
            yield from go('approach',40,bx,by,height,a,CLOSED)
            # A downward position error of 0.22 mm requests ~1.2 N at rest.
            # If the stem won't enter, unload it, offset and try again.
            for j,(dx,dy) in enumerate(offsets(version,a)):
                if j:
                    tx,ty=bx+dx,by+dy
                    yield from go('backoff',10,last[0],last[1],height,a,CLOSED)
                    yield from go('offset',12,tx,ty,height,a,CLOSED)
                history=[]
                for _ in range(56 if version>=5 else 42):
                    z=read_z()
                    if z<HEAD+RIM-.0025:
                        break
                    history.append(z)
                    if version>=3 and len(history)>6 and history[-6]-z<.00012:
                        break
                    delta={2:.00022,3:.00032,4:.00019,5:.00026,6:.00027,7:.00024,8:.00027}[version]
                    yield from go('probe',1,last[0],last[1],z-delta,a,CLOSED)
                if read_z()<HEAD+RIM-.0025:
                    break
            else:
                if version>=4:
                    # Never command full insertion after an exhausted search.
                    yield from go('abort',40,last[0],last[1],.202,a,CLOSED)
                    yield from go('hold',80,last[0],last[1],.202,a,CLOSED)
                    return
            bx,by=last[:2]
            yield from go('insert',45,bx,by,HEAD+FLOOR+.001,a,CLOSED)
        # Full opening here can hit the hinge. Gain clearance before spreading.
        gap=.030 if version>=8 else OPEN
        yield from go('release',28,bx,by,HEAD+FLOOR+.001,a,gap)
        yield from go('clear',52,bx,by,.196,a,gap)
    yield from move('park',62,(*HOME,OPEN),1)
    yield from move('settle',80,last,1)

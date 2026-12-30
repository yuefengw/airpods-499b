"""Procedural tabletop fixture and SCARA, in metres. No motion constraints on earbuds."""
from math import sin, cos, pi
import numpy as np
import mujoco as mj

BASE_Y, L1, L2 = .324, .265, .245
HOME = (0., -.035, .195, 0.)
HEAD, FLOOR, RIM, PITCH = .069, .042, .079, .0685
NOMINAL = np.array([[-.211, .036, 0], [-.105, -.070, 0]])
CASE = np.array([.136, 0., 0.])
NAMES = ('left','right')
BODY = ('ear0','ear1')
FPS, DT = 100, .001


def layout(seed, stress=False):
    r = np.random.default_rng(seed)
    buds = NOMINAL + r.uniform(-1,1,(2,3))*[.027,.028,.63]
    case = CASE + r.uniform(-1,1,3)*[.029,.042,.29]
    physical = dict(mass=.021, friction=1.3, hole=.0133)
    if stress:
        physical.update(mass=.028,friction=.83,hole=.0123)
    return buds, case, physical


def seats(case):
    x,y,a=case
    return np.array([(x+s*PITCH*cos(a)-.004*sin(a),y+s*PITCH*sin(a)+.004*cos(a),a) for s in (-1,1)])


def v(xs):
    return ' '.join(f'{x:.10g}' for x in xs)


def xml(seed, stress=False):
    buds,case,par=layout(seed,stress)
    items=[]
    emit=items.append
    emit("""<mujoco model="Twin dock">
    <compiler angle="radian" autolimits="true" inertiafromgeom="auto"/>
    <option timestep="0.001" cone="elliptic" integrator="implicitfast" iterations="55" impratio="40" tolerance="1e-10"/>
    <size memory="8M"/>
    <statistic center="0 .08 .16" extent=".8"/>
    <visual>
      <global offwidth="1920" offheight="1080" fovy="36"/>
      <headlight ambient=".32 .33 .36" diffuse=".35 .34 .32" specular=".17 .17 .16"/>
      <quality shadowsize="3072" offsamples="4" numslices="40" numstacks="22"/>
      <map znear=".025" zfar="8" shadowscale="1.0"/>
    </visual>
    <default>
      <geom condim="4" solref=".003 1" solimp=".94 .99 .0004" friction=".85 .001 .0001"/>
      <default class="trim"><geom contype="0" conaffinity="0" group="2" mass="0"/></default>
      <default class="proxy"><geom group="3" rgba="1 .4 0 0"/></default>
    </default>
    <asset>""")
    colors={'ink':'.047 .067 .088','black':'.014 .019 .026','gun':'.14 .19 .25',
            'al':'.49 .58 .64','shell':'.83 .87 .91','bud':'.99 .985 .96',
            'rubber':'.76 .82 .84','blue':'.075 .31 .89','green':'.14 .95 .71',
            'brass':'.93 .64 .25','orange':'.99 .39 .075','surface':'.11 .153 .193',
            'tray':'.145 .198 .248','line':'.226 .286 .345','white':'.93 .97 1'}
    for key,col in colors.items():
        spec = .6 if key in ('al','shell','bud','brass') else .15
        emit(f'<material name="{key}" rgba="{col} 1" specular="{spec}" shininess=".46" emission="{.45 if key=="green" else 0}"/>')
    emit("""</asset><worldbody>
    <light pos="-.34 -.46 1.28" dir=".26 .34 -1" directional="true" diffuse=".67 .65 .59" specular=".42 .42 .42"/>
    <light pos=".55 .5 .83" dir="-.35 -.25 -1" directional="true" diffuse=".34 .40 .51" specular=".48 .55 .62" castshadow="false"/>
    <geom class="proxy" type="plane" name="table" size="2 2 .04"/>
    <geom class="trim" type="plane" pos="0 0 -.002" size="4 4 .04" material="surface"/>
    """)
    def g(kind,p,s,mat='ink',extra='',cls='trim'):
        cl = f'class="{cls}"' if cls else ''
        emit(f'<geom {cl} type="{kind}" pos="{v(p)}" size="{v(s)}" material="{mat}" {extra}/>')
    def box(x,y,z,a,b,c,m,*args):
        g('box',(x,y,z),(a,b,c),m,*args)
    def cyl(x,y,z,a,b,m,*args):
        g('cylinder',(x,y,z),(a,b),m,*args)
    def oval(x,y,z,a,b,c,m,*args):
        g('ellipsoid',(x,y,z),(a,b,c),m,*args)
    def rounded(x,y,z,a,b,c,r,m):
        box(x,y,z,a-r,b,c,m)
        for k in (-1,1):
            box(x+k*(a-r/2),y,z,r/2,b-r,c,m)
            for j in (-1,1): cyl(x+k*(a-r),y+j*(b-r),z,r,c,m)
    # Flush work mat and machined markings
    rounded(0,0,-.001,.297,.165,.001,.024,'tray')
    for k in (-1,1):
        for j in (-1,1):
            box(k*.265,j*.146,.00010,.010,.00048,.00004,'line')
            box(k*.275,j*.136,.00010,.00048,.010,.00004,'line')
            cyl(k*.32,j*.189,.0002,.0045,.00015,'ink')
            cyl(k*.32,j*.189,.00038,.0032,.00006,'al')
    for i in range(-23,24):
        l=.004 if i%5==0 else .0018
        box(.01*i,-.146+l,.00011,.0004,l,.00004,'line')
    box(-.009,0,.00012,.0005,.103,.00005,'line')
    # Two rotary axes, one vertical slide and wrist yaw. Origin of tool is pinch centre.
    emit(f'<body name="base" pos="0 {BASE_Y} 0">')
    for z,r,h,m in [(.012,.08,.012,'ink'),(.032,.067,.012,'gun'),(.12,.053,.08,'shell'),
                    (.185,.054,.006,'blue'),(.215,.049,.019,'ink')]:
        cyl(0,0,z,r,h,m)
    cyl(0,0,.113,.053,.113,'ink','','proxy')
    for i in range(6):
        cyl(.07*cos(i*pi/3),.07*sin(i*pi/3),.025,.004,.002,'al')
    emit('<body name="shoulder" pos="0 0 .255"><joint name="j0" type="hinge" axis="0 0 1" damping="1" armature=".028"/><inertial pos=".125 0 0" mass=".65" diaginertia=".002 .006 .006"/>')
    for i,length in enumerate((L1,L2)):
        if i:
            emit(f'<body name="elbow" pos="{L1} 0 .077"><joint name="j1" type="hinge" axis="0 0 1" damping=".55" armature=".015"/><inertial pos=".115 0 0" mass=".43" diaginertia=".001 .003 .003"/>')
        for z,h,m in [(-.020,.008,'ink'),(.005,.018,'shell'),(.025,.003,'al')]:
            box(length/2,0,z,length/2,.042,h,m)
            for x in (0,length): cyl(x,0,z,.042,h,m)
        box(length/2,0,0,length/2,.042,.027,'shell','','proxy')
        cyl(0,0,.029,.031,.003,'gun')
        cyl(0,0,.033,.023,.002,'ink')
        box(.096,-.0422,.005,.035,.0005,.009,'blue')
        for j in range(6): box(.17+j*.006,-.0422,.005,.0016,.0005,.008,'gun')
        if i==0: cyl(length,0,.039,.034,.011,'gun')
    emit(f'<body name="slide" pos="{L2} 0 -.332" gravcomp="1"><joint name="lift" type="slide" axis="0 0 1" range=".045 .215" armature=".08"/><inertial pos="0 0 .18" mass=".21" diaginertia=".002 .002 .0001"/>')
    cyl(0,0,.226,.013,.146,'al')
    cyl(0,0,.367,.016,.006,'ink')
    cyl(0,0,.084,.026,.022,'ink')
    cyl(0,0,.073,.0264,.003,'blue')
    emit('<body name="wrist" gravcomp="1"><joint name="j3" type="hinge" axis="0 0 1" armature=".002"/><inertial pos="0 0 .05" mass=".105" diaginertia=".00005 .00015 .00015"/><site name="tool" size=".001" rgba="0 0 0 0"/>')
    rounded(0,0,.051,.054,.018,.012,.006,'gun')
    rounded(0,0,.059,.0542,.0182,.004,.006,'ink')
    box(0,0,.051,.054,.018,.012,'gun','','proxy')
    box(0,-.0185,.050,.013,.0007,.0017,'green')
    for sign,letter in [(-1,'A'),(1,'B')]:
        emit(f'<body name="jaw{letter}" gravcomp="1"><joint name="{letter}" type="slide" axis="{sign} 0 0" range=".011 .043" armature=".003"/><inertial pos="{sign*.005} 0 .015" mass=".016" diaginertia=".000005 .000005 .000002"/>')
        box(sign*.006,0,.014,.0035,.009,.026,'al','','')
        box(sign*.005,0,.034,.008,.013,.005,'black')
        box(sign*.0095,0,.004,.0004,.0092,.012,'ink')
        box(sign*.010,0,.006,.0003,.0093,.002,'orange')
        box(sign*.0014,0,0,.0014,.010,.012,'black',f'name="pad{letter}" priority="2" friction="{par["friction"]} .003 .00015" condim="6"','')
        for z in (.017,.029): cyl(sign*.006,0,z,.0023,.0094,'ink','euler="1.5708 0 0"')
        emit('</body>')
    emit('</body></body></body></body></body>')
    # Simplified insertion fixture. The Blender replay uses the measured outer skin.
    def ring(x,y,lo,hi,r,prefix,w=.0035,n=16):
        for j in range(n):
            theta=j*2*pi/n
            g('box',(x+(r+w)*cos(theta),y+(r+w)*sin(theta),(hi+lo)/2),
              (w,(r+2*w)*np.tan(pi/n),(hi-lo)/2),'rubber',
              f'name="{prefix}_{j}" euler="0 0 {theta}"','')
    emit(f'<body name="dock" pos="{v([*case[:2],0])}" euler="0 0 {case[2]}">')
    box(0,0,.021,.087,.030,.021,'shell','name="floor"','')
    for sign in (-1,1):
        box(0,sign*.0275,.065,.069,.004,.025,'shell','','')
        box(sign*.087,0,.065,.003,.014,.025,'shell','','')
        ring(sign*PITCH,.004,FLOOR,RIM,par['hole'],f'bore{sign}')
    box(0,0,.062,.049,.024,.020,'rubber','','')
    emit('<body name="lid" pos="0 .031 .091" euler="-.52 0 0">')
    box(0,.012,.031,.088,.011,.030,'shell','','')
    emit('</body></body>')
    for i,(x,y,a) in enumerate(buds):
        sign=2*i-1
        # Shallow loading nests keep both samples upright before the pick.
        ring(x,y,.0001,.012,.0103,f'nest{i}',.003,12)
        emit(f'<body name="ear{i}" pos="{x} {y} .0001" euler="0 0 {a}"><freejoint/><inertial pos="{-sign*.007} -.002 .044" mass="{par["mass"]}" diaginertia=".000016 .000016 .000006"/>')
        cyl(0,0,.032,.0093,.032,'bud',f'name="stem{i}"','')
        box(-sign*.022,-.0085,HEAD,.012,.024,.010,'bud',f'name="housing{i}"','')
        g('sphere',(-sign*.021,-.0085,HEAD),(.021,),'bud','','')
        g('sphere',(-sign*.049,.006,.056),(.015,),'bud','','')
        g('sphere',(0,0,.063),(.011,),'bud','','')
        emit('</body>')
    emit('</worldbody><actuator>')
    for name,k,b,limit in [('j0',1700,31,45),('j1',1400,17,33),('lift',5400,95,24),
                           ('j3',140,1.15,5),('A',600,6,3),('B',600,6,3)]:
        emit(f'<position joint="{name}" kp="{k}" kv="{b}" forcerange="-{limit} {limit}"/>')
    emit('</actuator></mujoco>')
    return '\n'.join(items)


def model(seed, stress=False):
    return mj.MjModel.from_xml_string(xml(seed,stress))

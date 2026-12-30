"""Show stored measurements alongside the two active bytes of policy499.py."""
from pathlib import Path
import sys,os,argparse,subprocess,ast,math
import xml.etree.ElementTree as ET
from collections import defaultdict
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import mujoco as mj
import trimesh
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
import scene,product
from views import camera

def model(z):
    # A separate visual model is made AFTER integration. The GLB cannot influence controls or scores.
    root=ET.fromstring(scene.xml(int(z['seed']),bool(z['stress'])))
    mats=dict(porcelain='bud',silicone='rubber',sensor='black',grille='ink',steel='al',led='green',gold='brass')
    for name in ['dock','lid','ear0','ear1']:
        b=root.find(f".//body[@name='{name}']")
        for g in list(b.findall('geom')):
            if g.get('name','').startswith('bore') or (name=='dock' and g.get('material')=='rubber'):continue
            b.remove(g)
    parts=defaultdict(list)
    for body,m,mat in product.parts():
        parts[body,mats[mat]].append(m)
    assets={}
    for (body,mat),meshes in parts.items():
        name=body+mat
        m=trimesh.util.concatenate(meshes)
        assets[name+'.obj']=trimesh.exchange.obj.export_obj(m,include_normals=True,include_color=False,include_texture=False).encode()
        ET.SubElement(root.find('asset'),'mesh',name=name,file=name+'.obj',scale='.003 .003 .003',smoothnormal='true')
        ET.SubElement(root.find(f".//body[@name='{body}']"),'geom',{'class':'trim','type':'mesh','mesh':name,'material':mat})
    root.find('visual/headlight').set('diffuse','.17 .17 .17')
    lights=root.findall('worldbody/light')
    lights[0].set('diffuse','.48 .47 .46')
    lights[1].set('diffuse','.29 .32 .38')
    for g in root.findall(".//geom[@material='tray']"):
        parent=root.find('worldbody')
        if g in list(parent):parent.remove(g)
    ET.SubElement(root.find('worldbody'),'geom',{'class':'trim','type':'box','size':'.297 .165 .001','pos':'0 0 -.001','material':'tray'})
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets=assets)

STAGES='align descend pinch lift transfer approach offset probe insert release clear'.split()
TITLES='对准耳机 下降 夹紧 提起 搬运 靠近孔口 平移试探 轻触探孔 插入 松爪 撤离'.split()
def cam(z,k,j):
    i=int(z['owner'][k]);p=z['qpos'][0,6+7*i:8+7*i];c=z['seats'][:,:2].mean(0)
    if j==0 and not i:return camera([0,.092,.221],1.092,78,-27)
    if j in (1,2):return camera([p[0]+.018*(1-2*i),p[1],.083],.353,69 if not i else 115,-25)
    if j in (0,3,4):return camera([-.01,-.012,.125],.687,89,-32)
    if j==10 and i:return camera([*c,.082],.307,103,-22)
    return camera([c[0]+.028*(2*i-1),c[1],.111],.355,68 if not i else 113,-32)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('trace',type=Path)
    ap.add_argument('--test',action='store_true')
    ap.add_argument('--out',type=Path,default=Path('live.mp4'))
    a=ap.parse_args()
    with np.load(a.trace) as f:z=dict(f)
    m=model(z);d=mj.MjData(m)
    renderer=mj.Renderer(m,720,960)
    try:
        if a.test:
            for k in [20,166,315,630,len(z['phase'])-1]:
                d.qpos[:]=z['qpos'][k];mj.mj_forward(m,d)
                renderer.update_scene(d,camera=cam(z,k,STAGES.index(z['phase'][k])))
                Image.fromarray(renderer.render()).save(f'qc{k}.jpg',quality=95)
        else: movie(m,d,renderer,z,a.out)
    finally:
        renderer.close()

def movie(m,d,renderer,z,out):
    code=(HERE/'policy499.py').read_bytes()
    values=[node.value for node in ast.walk(ast.parse(code)) if isinstance(node,ast.Constant) and isinstance(node.value,bytes)]
    height=next(t for t in values if t.startswith(b'|'))
    duration=next(t for t in values if t.startswith(b'O'))
    mono=os.getenv('MONO_FONT','/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf')
    font=os.getenv('CJK_FONT',str(HERE.parent/'fonts/Noto.otf'))
    cache={}
    fg='#eef5fc';muted='#94aabd';aqua='#6cf2cf';ink='#0b1724';stroke='#283849'
    def text(x,y,s,sz=18,color=fg,cn=True,anchor='lm'):
        key=(sz,cn)
        if key not in cache:cache[key]=ImageFont.truetype(font if cn else mono,sz)
        dr.text((x,y),s,fill=color,font=cache[key],anchor=anchor)
    ff=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-framerate','25','-i','pipe:0','-an','-threads','4','-c:v','libx264','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart','-metadata','comment=MuJoCo simulation. Air Pods Pro by bashoot (CC BY 4.0), geometry and materials adapted. https://sketchfab.com/3d-models/air-pods-pro-40b434f607e24f52925dc27877751f1a',str(out)],stdin=subprocess.PIPE)
    timeline=z['phase']
    offset=np.flatnonzero((timeline=='offset')&np.r_[True,timeline[:-1]!='offset'])
    try:
        for k in range(0,len(timeline),4):
            j=STAGES.index(timeline[k]);i=int(z['owner'][k])
            d.qpos[:]=z['qpos'][k]
            mj.mj_forward(m,d)
            renderer.update_scene(d,camera=cam(z,k,j))
            rgb=renderer.render()
            panel=Image.new('RGB',(320,720),ink)
            dr=ImageDraw.Draw(panel)
            text(22,33,'MUJOCO   /   1.0x',15,muted,False)
            text(297,33,f'{(k+1)/100:05.2f} s',15,fg,False,'rm')
            text(20,85,'双耳归仓',30)
            text(296,87,f'{len(code)} B',22,aqua,False,'rm')
            for hy in [123,336,622]:dr.line((22,hy,298,hy),stroke,1)
            text(22,154,'指令字符',17,muted)
            text(296,154,f'{j+1:02d} / 11',15,muted,False,'rm')
            x0=34
            for b,y in [(height,194),(duration,232)]:
                for seq,s in enumerate(b):
                    x=x0+seq*25
                    if seq==j:dr.rounded_rectangle((x-11,y-17,x+11,y+17),4,aqua)
                    text(x,y-1,chr(s),23,ink if seq==j else fg,False,'mm')
            text(22,279,'高度码',16,muted)
            text(295,279,'编码器反馈' if j==7 else f'{height[j]/.58:.1f} mm',17,fg,j==7,'rm')
            text(22,308,'阶段时长',16,muted)
            text(295,308,f'{duration[j]*10} ms',17,fg,False,'rm')
            text(22,373,['左耳','右耳'][i]+'   /   '+TITLES[j],23)
            # Mark previous probe targets using the actual scan number in the trace.
            n=max(0,sum(int(z['owner'][u]==i) for u in offset if u<=k)-1)
            text(296,374,f'换位 {n:02d}',16,aqua,True,'rm')
            X,Y=160,498
            for r in (33,66,99):
                dr.ellipse((X-r,Y-r,X+r,Y+r),outline=stroke,width=1)
            dr.line((42,Y,278,Y),stroke,1)
            dr.line((X,Y-100,X,Y+100),stroke,1)
            for t in range(n+1):
                w=t**.5/390*np.exp(-2.4j*t)*10500
                x,y=X+w.real,Y-w.imag
                if t and t<=n:dr.line((px,py,x,y),'#416677',1)
                dr.ellipse((x-4,y-4,x+4,y+4),aqua if t==n else '#7c99ad')
                if t==n:dr.ellipse((x-9,y-9,x+9,y+9),outline=aqua,width=1)
                px,py=x,y
            text(22,600,'探孔偏移',14,muted)
            text(296,600,f'{abs(w)/10.5:.1f} mm',15,fg,False,'rm')
            text(22,652,'升降轴实测',16,muted)
            text(296,652,f'{d.qpos[2]*1e3:.1f} mm',18,fg,False,'rm')
            text(22,687,f'SEED {int(z["seed"]):03d}',14,muted,False)
            text(296,687,'100 Hz',14,muted,False,'rm')
            dr.rectangle((0,716,319*(k+4)/len(timeline),719),aqua)
            ff.stdin.write(np.hstack((rgb,np.asarray(panel))).tobytes())
            if k%400==0:print('sample',k,flush=True)
    finally:
        ff.stdin.close()
        if ff.wait():raise RuntimeError('FFmpeg failed')
if __name__=='__main__':main()

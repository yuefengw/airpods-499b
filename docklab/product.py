"""Prepare the published CC BY 4.0 GLB for the independent visual replay.
The GLB is only needed for rendering. Physics never imports this module.
"""
from pathlib import Path
import hashlib, urllib.request
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

SOURCE='https://huggingface.co/datasets/allenai/objaverse/resolve/main/glbs/000-000/40b434f607e24f52925dc27877751f1a.glb'
SHA='2fef8f13057308a90c2dae5f4a54384609a10422cce5cca3379c6b47c5b32629'
FILE=Path(__file__).with_name('pods.glb')

def fetch():
    if not FILE.exists():
        with urllib.request.urlopen(SOURCE,timeout=90) as f:
            buf=f.read()
        if hashlib.sha256(buf).hexdigest()!=SHA: raise ValueError('Unexpected mesh file')
        FILE.write_bytes(buf)
    if hashlib.sha256(FILE.read_bytes()).hexdigest()!=SHA: raise ValueError(str(FILE))

def parts():
    fetch()
    s=trimesh.load_scene(str(FILE),process=False)
    for n in s.graph.nodes_geometry:
        t,g=s.graph[n]
        m=s.geometry[g].copy().apply_transform(t)
        i=int(n.split('_')[-1])
        m.vertices=m.vertices[:,[0,2,1]]*[10,-10,10]  # right-handed mm
        body='dock'
        mat='porcelain'
        if i in (7,15,21,14,20): mat='sensor'
        if i in (6,8,12,13,19,22,24,25,29): mat='steel'
        if i in (10,17): mat='grille'
        if i==28: mat='gold'
        if i==30: mat='led'
        if 10<=i<=22:
            sign=-1 if i<=15 else 1
            body='ear0' if sign==-1 else 'ear1'
            u=np.array([sign*.429,-.24,1.])
            r=Rotation.align_vectors([0.,0.,1.],u/np.linalg.norm(u))[0]
            r=Rotation.from_euler('z',-31*sign,degrees=True)*r
            m.vertices=r.apply(m.vertices-[14.67*sign,5.44,14.60])+[0,0,.65]
            if i in (11,18):
                m.merge_vertices(merge_tex=True,merge_norm=True)
                for sub in m.split(only_watertight=False):
                    if len(sub.vertices)>1000 and np.min(sign*sub.vertices[:,0])<-19:
                        yield body,sub,'silicone'
                    else: yield body,sub,mat
                continue
        else:
            if i==27: continue   # internal opaque shell
            if i==26:
                # Remove the slanted factory recesses. The custom straight-bore
                # insert is constructed from the actual seat coordinates.
                m.merge_vertices(merge_tex=True,merge_norm=True)
                pieces=[sub for sub in m.split(only_watertight=False)
                        if sub.bounds[0,2]<-30 or sub.bounds[0,1]>9]
                m=trimesh.util.concatenate(pieces)
            if i==28: continue
            if i<=8:
                m.vertices=Rotation.from_euler('x',-24,degrees=True).apply(m.vertices-[0,10.,-1.])+[0,10.,-1.]
            m.vertices=m.vertices+[0,0,31.193]
        yield body,m,mat

if __name__=='__main__': fetch()

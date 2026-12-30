"""Inspect a saved rollout. Only this renderer replays stored states."""
import argparse
import os
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
import scene

def camera(target,dist,azi,el):
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:]=target
    cam.distance=dist
    cam.azimuth=azi
    cam.elevation=el
    return cam

def views(z,k):
    who=z['owner'][k]
    t=z['tool'][k].copy()
    c=(*z['seats'][:,:2].mean(0),.074)
    p=z['qpos'][0,6+who*7:8+who*7]
    return {'wide':camera([.0,.11,.185],.91,72,-29),
            'work':camera([.0,0,.10],.564,89,-33),
            'dock':camera(c,.317,72,-28),
            'pick':camera([*p,.10],.34,65,-23),
            'over':camera([.01,.005,.06],.60,90,-82),
            'follow':camera(t-[0,0,.011],.365,76,-20)}

class Replay:
    def __init__(self,path,width=1280,height=720):
        with np.load(path) as f:
            self.z=dict(f)
        self.m=scene.model(int(self.z['seed']),bool(self.z['stress']))
        self.d=mj.MjData(self.m)
        self.renderer=mj.Renderer(self.m,height,width)
    def frame(self,k,cam):
        self.d.qpos[:]=self.z['qpos'][k]
        mj.mj_forward(self.m,self.d)
        if isinstance(cam,str):
            cam=views(self.z,k)[cam]
        self.renderer.update_scene(self.d,camera=cam)
        return Image.fromarray(self.renderer.render())
    def close(self):
        self.renderer.close()

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('trace')
    p.add_argument('frames',nargs='+',help='index,camera')
    p.add_argument('--dir',type=Path,default=Path('checks'))
    a=p.parse_args()
    a.dir.mkdir(parents=True,exist_ok=True)
    sim=Replay(a.trace,960,540)
    try:
        for f in a.frames:
            k,cam=f.split(',')
            sim.frame(int(k),cam).save(a.dir/f'{k}_{cam}.jpg',quality=93)
    finally:
        sim.close()

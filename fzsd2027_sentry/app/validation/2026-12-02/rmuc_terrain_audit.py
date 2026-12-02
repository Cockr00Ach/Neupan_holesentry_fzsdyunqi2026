#!/usr/bin/env python3
"""Read-only RMUC STL/PGM geometry audit. No ROS, Gazebo, or controller inputs."""
import json
import math
from pathlib import Path
import numpy as np
from PIL import Image
from scipy import ndimage, signal
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

HERE=Path(__file__).resolve().parent
MODELS=Path(__file__).resolve().parents[3]/'src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/resource/models'
MAPS=Path(__file__).resolve().parents[3]/'optional/hardware_stack/pb2025_nav_bringup/map/simulation/Backup'
DTYPE=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attr','<u2')])


def mesh(name):
    path=MODELS/name/'meshes'/(name+'.stl')
    n=int(np.fromfile(path,dtype='<u4',count=1,offset=80)[0])
    raw=np.fromfile(path,dtype=DTYPE,count=n,offset=84)
    v=raw['v'].astype(float)
    if name=='rmuc_2025':v+=np.array([14.5,8.,.2])
    cross=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
    length=np.linalg.norm(cross,axis=1)
    normal=np.divide(cross,length[:,None],out=np.zeros_like(cross),where=length[:,None]>1e-10)
    slope=np.degrees(np.arccos(np.clip(np.abs(normal[:,2]),0.,1.)))
    return v,normal,slope,length*.5


def vertical_hits(v,slope,xy,maximum=1.5):
    edge0=v[:,1,:2]-v[:,0,:2];edge1=v[:,2,:2]-v[:,0,:2]
    den=edge0[:,0]*edge1[:,1]-edge0[:,1]*edge1[:,0]
    d=np.asarray(xy)-v[:,0,:2]
    u=np.divide(d[:,0]*edge1[:,1]-d[:,1]*edge1[:,0],den,out=np.full(len(v),np.nan),where=np.abs(den)>1e-10)
    w=np.divide(edge0[:,0]*d[:,1]-edge0[:,1]*d[:,0],den,out=np.full(len(v),np.nan),where=np.abs(den)>1e-10)
    z=v[:,0,2]+u*(v[:,1,2]-v[:,0,2])+w*(v[:,2,2]-v[:,0,2])
    ids=np.flatnonzero((u>=-1e-7)&(w>=-1e-7)&(u+w<=1.+1e-7)&(z>=-.01)&(z<=maximum))
    return sorted([{'face':int(i),'height':float(z[i]),'slope':float(slope[i])} for i in ids],key=lambda q:q['height'])


def height_grid(v,normal,res=.05,origin=(-.1,-.1),size=(29.3,16.3),maximum=1.5):
    width,height=[int(round(x/res)) for x in size]
    grid=np.full((height,width),np.nan)
    slopes=np.full((height,width),np.nan)
    for face,n in zip(v,normal):
        if abs(n[2])<.5 or face[:,2].max()<-.01 or face[:,2].min()>maximum:continue
        lo=np.floor((face[:,:2].min(0)-origin)/res-.5).astype(int)
        hi=np.ceil((face[:,:2].max(0)-origin)/res-.5).astype(int)
        x0,y0=np.maximum(lo,0);x1,y1=np.minimum(hi,[width-1,height-1])
        if x1<x0 or y1<y0:continue
        yy,xx=np.mgrid[y0:y1+1,x0:x1+1]
        xy=np.stack([origin[0]+(xx+.5)*res,origin[1]+(yy+.5)*res],axis=-1)
        e0=face[1,:2]-face[0,:2];e1=face[2,:2]-face[0,:2];den=e0[0]*e1[1]-e0[1]*e1[0]
        if abs(den)<1e-10:continue
        d=xy-face[0,:2]
        u=(d[...,0]*e1[1]-d[...,1]*e1[0])/den
        w=(e0[0]*d[...,1]-e0[1]*d[...,0])/den
        z=face[0,2]+u*(face[1,2]-face[0,2])+w*(face[2,2]-face[0,2])
        prior=grid[y0:y1+1,x0:x1+1]
        ok=(u>=-1e-8)&(w>=-1e-8)&(u+w<=1.+1e-8)&(z>=-.01)&(z<=maximum)&(np.isnan(prior)|(z>prior))
        prior[ok]=z[ok]
        slopes[y0:y1+1,x0:x1+1][ok]=math.degrees(math.acos(min(1.,abs(n[2]))))
    return grid,slopes


def slice_segments(v,z):
    possible=(v[:,:,2].min(1)<=z)&(v[:,:,2].max(1)>=z)
    segments=[]
    for face in v[possible]:
        hits=[]
        for a,b in ((face[0],face[1]),(face[1],face[2]),(face[2],face[0])):
            da,db=a[2]-z,b[2]-z
            if abs(da)<1e-8:hits.append(a[:2])
            if da*db<0:hits.append(a[:2]+(b[:2]-a[:2])*(-da)/(db-da))
        if len(hits)>=2:
            pts=np.unique(np.round(hits,8),axis=0)
            if len(pts)>=2:
                dist=((pts[:,None]-pts[None,:])**2).sum(2)
                i,j=np.unravel_index(dist.argmax(),dist.shape)
                segments.append([pts[i],pts[j]])
    return np.asarray(segments)


def slice_bitmap(segments,res=.05,origin=(-3.,-3.),shape=(440,700)):
    bitmap=np.zeros(shape,dtype=bool)
    for a,b in segments:
        count=max(2,int(np.ceil(np.linalg.norm(b-a)/(res*.35)))+1)
        xy=a+(b-a)*np.linspace(0.,1.,count)[:,None]
        cells=np.floor((xy-origin)/res).astype(int)
        inside=(cells[:,0]>=0)&(cells[:,0]<shape[1])&(cells[:,1]>=0)&(cells[:,1]<shape[0])
        bitmap[cells[inside,1],cells[inside,0]]=True
    return bitmap


def register(v,name):
    cfg=yaml.safe_load((MAPS/(name+'.yaml')).read_text())
    image=np.asarray(Image.open(MAPS/cfg['image']))[::-1]
    occ=(1.-image/255.)>=cfg['occupied_thresh']
    boundary=occ&ndimage.binary_dilation(~occ)
    variants={'identity':boundary,'rot180':boundary[::-1,::-1],
              'flip_x':boundary[:,::-1],'flip_y':boundary[::-1]}
    trials=[]
    bitmaps={}
    for z in (.25,.35,.45,.55,.75,1.05):
        bitmap=slice_bitmap(slice_segments(v,z))
        distance=ndimage.distance_transform_edt(~bitmap)*.05
        score=np.exp(-.5*(distance/.08)**2)
        bitmaps[str(z)]=bitmap
        for orient,target in variants.items():
            # Maximize mesh-edge support of the PGM boundary; only an offline
            # alignment hypothesis, not a controller map correction.
            corr=signal.fftconvolve(score,target[::-1,::-1].astype(float),mode='valid')
            row,col=np.unravel_index(corr.argmax(),corr.shape)
            origin=np.array([-3.,-3.])+np.array([col,row])*.05
            trials.append({'z_slice':z,'orientation':orient,'boundary_support':float(corr[row,col]/target.sum()),
                           'physical_origin_hypothesis':origin.tolist(),
                           'yaml_to_world_translation_hypothesis':(origin-np.array(cfg['origin'][:2])).tolist()})
    trials.sort(key=lambda x:-x['boundary_support'])
    return cfg,image,occ,trials,bitmaps


def main():
    result={'scope':'Read-only mesh and existing PGM geometry audit; no simulation or controller map modification.',
            'mesh_axis_convention':'SDF/model world coordinates, metres. PGM raster row is reversed to map y-up.',
            'scenes':{}}
    for name in ('rmuc_2025','rmuc_2024'):
        v,n,slope,area=mesh(name)
        cfg,image,occ,trials,bitmaps=register(v,name)
        terrain=(slope>2.)&(slope<35.)&(area>.05)&(v.mean(1)[:,2]>.05)&(v.mean(1)[:,2]<1.5)
        spawn=(3.4,9.5) if name=='rmuc_2025' else (6.35,7.6)
        hits=vertical_hits(v,slope,spawn)
        result['scenes'][name]={'triangles':len(v),'bounds':[v.reshape(-1,3).min(0).tolist(),v.reshape(-1,3).max(0).tolist()],
            'spawn_xy':spawn,'spawn_surface_hits':hits,'pgm_shape':list(image.shape),'pgm_yaml':cfg,
            'pgm_extent_max':(np.array(cfg['origin'][:2])+np.array(image.shape[::-1])*cfg['resolution']).tolist(),
            'registration_trials_top8':trials[:8],
            'terrain_faces':[{'index':int(i),'area':float(area[i]),'slope':float(slope[i]),'vertices':v[i].tolist()} for i in np.flatnonzero(terrain)]}
        if name=='rmuc_2025':
            grid,grade=height_grid(v,n)
            points=[(3.4,9.5),(4.7,10.),(4.7,10.45),(4.7,10.9),(4.7,11.9),(4.7,12.5)]
            result['scenes'][name]['near_spawn_test_points']=[{'xy':p,'surface_hits':vertical_hits(v,slope,p)} for p in points]
            result['scenes'][name]['near_spawn_ramp']={'face_ids':[1066,1067],'vertices':v[[1066,1067]].tolist(),
                'slope_degrees':float(slope[1066]),'rise_m':float(v[[1066,1067],:,2].max()-v[[1066,1067],:,2].min()),
                'x_width_m':float(v[[1066,1067],:,0].max()-v[[1066,1067],:,0].min()),
                'y_run_m':float(v[[1066,1067],:,1].max()-v[[1066,1067],:,1].min())}
            np.savez_compressed(HERE/'rmuc_terrain_audit.npz',height=grid,slope=grade,resolution=.05,origin=[-.1,-.1])
            best=trials[0]
            fig,axes=plt.subplots(2,2,figsize=(15,9),constrained_layout=True)
            h=axes[0,0].imshow(grid,origin='lower',extent=[-.1,29.2,-.1,16.2],vmin=.2,vmax=.85,cmap='terrain')
            axes[0,0].plot(3.4,9.5,'r*',ms=11,label='spawn')
            axes[0,0].plot([4.7,4.7],[10.,11.9],'r-',lw=2,label='first ramp test')
            axes[0,0].legend(loc='lower right');fig.colorbar(h,ax=axes[0,0],label='Highest mesh surface below 1.5 m [world z]')
            axes[0,0].set_title('RMUC 2025 collision surface (observer only)')
            axes[0,1].imshow(image,origin='lower',extent=[cfg['origin'][0],cfg['origin'][0]+image.shape[1]*.05,cfg['origin'][1],cfg['origin'][1]+image.shape[0]*.05],cmap='gray',vmin=0,vmax=255)
            axes[0,1].plot(3.4,9.5,'r*',ms=11);axes[0,1].set_ylim(-10,17);axes[0,1].set_title('Existing PGM at its declared YAML origin (spawn outside)')
            ax=axes[1,0];ax.imshow(grid,origin='lower',extent=[-.1,29.2,-.1,16.2],vmin=.2,vmax=.85,cmap='terrain')
            ax.set_xlim(2.8,6.5);ax.set_ylim(9.2,13.9)
            for p in points:
                ax.plot(*p,'rx');ax.annotate(f'{p}',p,xytext=(3,3),textcoords='offset points',fontsize=8)
            ax.set_title('Near-spawn 10 degree ramp / 0.403 m platform')
            ys=np.linspace(9.5,13.6,300)
            zs=[max((h['height'] for h in vertical_hits(v,slope,(4.7,y))),default=np.nan) for y in ys]
            axes[1,1].plot(ys,zs);axes[1,1].axvspan(10.2987,11.45,alpha=.2,color='orange',label='10 degree ramp')
            axes[1,1].set(xlabel='World y [m], at x=4.7',ylabel='Surface world z [m]',title='Exact vertical mesh intersections');axes[1,1].legend();axes[1,1].grid(alpha=.3)
            for ax in axes.flat[:3]:ax.set(xlabel='World x [m]',ylabel='World y [m]');ax.set_aspect('equal')
            fig.savefig(HERE/'rmuc_terrain_audit.png',dpi=160);plt.close(fig)
            # Show the strongest registration hypothesis explicitly; never edit YAML.
            origin=best['physical_origin_hypothesis'];aligned=image
            if best['orientation']=='rot180':aligned=image[::-1,::-1]
            elif best['orientation']=='flip_x':aligned=image[:,::-1]
            elif best['orientation']=='flip_y':aligned=image[::-1]
            fig,ax=plt.subplots(figsize=(14,8));ax.imshow(aligned,origin='lower',extent=[origin[0],origin[0]+image.shape[1]*.05,origin[1],origin[1]+image.shape[0]*.05],cmap='gray',vmin=0,vmax=255)
            segments=slice_segments(v,best['z_slice']);
            for line in segments:ax.plot(line[:,0],line[:,1],color='tab:red',lw=.4,alpha=.5)
            ax.plot(3.4,9.5,'b*',ms=12);ax.set(xlabel='World x [m]',ylabel='World y [m]',title=f'Offline PGM registration hypothesis: {best}');ax.set_aspect('equal')
            fig.savefig(HERE/'rmuc_pgm_registration_audit.png',dpi=150);plt.close(fig)
    (HERE/'rmuc_terrain_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    for name,d in result['scenes'].items():
        print(name,'spawn support',d['spawn_surface_hits'],'registration best',d['registration_trials_top8'][0])

if __name__=='__main__':main()

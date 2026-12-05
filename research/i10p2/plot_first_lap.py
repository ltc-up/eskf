#!/usr/bin/env python3
"""Plot the G0/G2 first-lap trajectory and relative differences."""
import csv, math, sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

archive=Path(sys.argv[1]); analysis=archive/'analysis'; out=analysis/'candidate_comparison'
out.mkdir(parents=True,exist_ok=True)
def rows(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def arr(rs,k):return np.asarray([float(r[k]) for r in rs])
g0=rows(analysis/'G0_first_lap_live/odom.csv')[::100]
g2=rows(analysis/'G2_first_lap_live/odom.csv')[::100]
f0=rows(analysis/'G0_first_lap_live/frenet_10hz.csv')
f2=rows(analysis/'G2_first_lap_live/frenet_10hz.csv')
left=np.genfromtxt('/home/ltc/flyagle/auto-eagle/src/a2rl_launch/boundary/yas_north/left.csv',delimiter=',',names=True)
right=np.genfromtxt('/home/ltc/flyagle/auto-eagle/src/a2rl_launch/boundary/yas_north/right.csv',delimiter=',',names=True)
fig,axs=plt.subplots(1,3,figsize=(17,5.5))
axs[0].plot(left['X'],left['Y'],color='0.6',lw=.7,label='Yas North boundary')
axs[0].plot(right['X'],right['Y'],color='0.6',lw=.7)
axs[0].plot(arr(g0,'x'),arr(g0,'y'),lw=1,label='G0 CUDA-NDT')
axs[0].plot(arr(g2,'x'),arr(g2,'y'),lw=1,label='G2 FAR CUDA-GICP')
axs[0].set_aspect('equal',adjustable='datalim');axs[0].set_title('Map trajectory (whole 925 s run)');axs[0].set_xlabel('map x [m]');axs[0].set_ylabel('map y [m]');axs[0].legend(fontsize=8);axs[0].grid(alpha=.2)
comp=rows(out/'g0_g2_header_aligned_delta.csv')
base=min(int(r['header_ns']) for r in comp)
t=np.asarray([(int(r['header_ns'])-base)/1e9 for r in comp]); d=np.asarray([float(r['dt_g0_g2_m']) for r in comp])
axs[1].plot(t,d,lw=.7);axs[1].axhline(.5,color='r',ls='--',lw=.8);axs[1].set_title('G0 vs G2 ESKF position difference');axs[1].set_xlabel('elapsed sensor time [s]');axs[1].set_ylabel('horizontal difference [m]');axs[1].grid(alpha=.25)
for rs,label in ((f0,'G0'),(f2,'G2')):
 s=arr(rs,'s_m'); d=arr(rs,'d_left_m'); speed=arr(rs,'speed_mps'); mask=speed>5
 axs[2].plot(s[mask],d[mask],lw=.8,label=label)
axs[2].set_title('Boundary-centreline lateral offset (moving)');axs[2].set_xlabel('nearest centreline s [m]');axs[2].set_ylabel('signed offset [m]');axs[2].legend();axs[2].grid(alpha=.25)
fig.suptitle('Loop8 first-lap engineering comparison — not an absolute-accuracy claim',fontsize=13)
fig.tight_layout(); fig.savefig(out/'g0_g2_first_lap.png',dpi=160)

"""Map measured KLT survival onto the independent reference track."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

folder=Path('docs/evidence/loop')
p=np.loadtxt(folder/'route.csv',delimiter=',')
f=np.loadtxt(folder/'features.csv',delimiter=',')
f=f[(f[:,1]>.49)&(f[:,1]<.51)]
x,y=[np.interp(f[:,0]+.25,p[:,0],p[:,i]) for i in (1,2)]
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
fig,(ax,curve)=plt.subplots(1,2,figsize=(13,4.7),width_ratios=[1,1.14],layout='constrained')
colors=LinearSegmentedColormap.from_list('track',['#d96031','#f9c256','#0aa898','#095973'])
for a in (ax,curve):
    a.spines[['top','right']].set_visible(False)
    a.spines[['bottom','left']].set_color('#d5dde3')
    a.tick_params(colors='#486173',length=0,pad=6)
    a.grid(alpha=.16)
    a.set_axisbelow(True)
ax.plot(p[:,1],p[:,2],color='#dfe8ea',lw=8,zorder=1)
ax.plot([0,0],[0,12],ls='--',color='#d3dcdf',lw=2,zorder=1)
sc=ax.scatter(x,y,c=100*f[:,5],s=36,cmap=colors,vmin=50,vmax=100,zorder=2)
ax.scatter([-6],[0],marker='*',color='#142e44',s=160,zorder=3)
ax.text(-6,1,'起点 / 终点',ha='center',color='#142e44')
ax.text(0,6,'59.47 m',ha='center',fontsize=19,color='#142e44',weight='bold',backgroundcolor='white')
ax.set(xlim=(-10.5,10.5),ylim=(-1.5,13.5),aspect='equal',xlabel='X (m)',ylabel='Y (m)')
ax.set_title('公园实测轨迹  ·  颜色表示跟踪 15 帧后的存活率',loc='left',pad=14)
fig.colorbar(sc,ax=ax,orientation='horizontal',shrink=.74,pad=.09,format='%d%%',aspect=35)
curve.plot(f[:,0]-p[0,0],f[:,4]*100,c='#8d9da8',lw=1.2,label='5 帧')
curve.plot(f[:,0]-p[0,0],f[:,5]*100,c='#078b82',lw=1.6,label='15 帧')
curve.axhline(86.37,ls='--',lw=1,c='#1e4959')
curve.legend(ncol=2,loc='lower left',frameon=False)
curve.set(xlabel='仿真时间 (s)',ylabel='留存特征点 (%)',ylim=(0,103),xlim=(0,105))
curve.set_title('194 个窗口  ·  15 帧存活率中位数 86.4%',loc='left',pad=14)
fig.savefig(folder/'klt.png',dpi=135)

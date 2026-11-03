"""Separate teaching illustration, not a city-flight experiment or deck revision."""
from pathlib import Path
import sys,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from geometric_global_planner import Grid,astar

HERE=Path(__file__).resolve().parent
font='/mnt/c/Windows/Fonts/NotoSansKR-Regular.ttf'
font_manager.fontManager.addfont(font)
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'axes.unicode_minus':False})
blocked=np.zeros((9,13),bool)
blocked[2:7,4:9]=True
grid=Grid(blocked,(0.,0.),1.)
start=(1.,4.);goal=(11.,4.)
path,status=astar(grid,start,goal)
assert path is not None and status['status']=='OK'
assert not grid.segment_free(start,goal)
assert all(grid.segment_free(a,b) for a,b in zip(path[:-1],path[1:]))
fig,axes=plt.subplots(1,3,figsize=(18,7.5),dpi=160)
fig.subplots_adjust(left=.04,right=.98,top=.78,bottom=.25,wspace=.24)
navy='#15263d';blue='#245fa6'
fig.text(.04,.94,'지도는 미리 알고, 경로는 A*가 계산한다',fontsize=25,weight='bold',color=navy)
fig.text(.04,.88,'설명용 가상 배치 · 실제 도시 맵이나 비행 측정 결과가 아님',fontsize=13,color='#657386')
titles=['① 맵 파일에서 건물 정보 읽기','② 지나갈 수 없는 칸 표시','③ A*로 빈 칸을 연결하기']
for i,ax in enumerate(axes):
    ax.set_xlim(-.5,12.5);ax.set_ylim(-.5,8.5);ax.set_aspect('equal')
    ax.set_title(titles[i],fontsize=17,color=navy,pad=18)
    ax.set_xticks(np.arange(-.5,13,1),minor=True);ax.set_yticks(np.arange(-.5,9,1),minor=True)
    ax.grid(which='minor',color='#dbe0e6',linewidth=.7)
    ax.tick_params(which='both',bottom=False,left=False,labelbottom=False,labelleft=False)
    for spine in ax.spines.values():spine.set_color('#dbe0e6')
    if i:
        for y,x in np.argwhere(blocked):ax.add_patch(Rectangle((x-.5,y-.5),1,1,facecolor='#e2e7ed',edgecolor='none'))
    ax.add_patch(Rectangle((4.5,2.5),3,3,facecolor='#697889',edgecolor='none'))
    ax.text(6,4,'건물\n높이30m',ha='center',va='center',fontsize=13,color='white')
    for p,label in [(start,'출발'),(goal,'목적지')]:
        ax.scatter(*p,s=75,color=navy,zorder=6)
        ax.annotate(label,p,xytext=(0,-24),textcoords='offset points',ha='center',fontsize=13,color=navy)
    if i==0:
        ax.text(.5,-.20,'위치뿐 아니라 크기·모양·높이를 안다',transform=ax.transAxes,ha='center',fontsize=13)
    elif i==1:
        ax.text(6,7.5,'비행 높이22m → 건물과 겹침',ha='center',fontsize=12,color=blue)
        ax.text(.5,-.20,'짙은 칸: 건물 / 옅은 칸: 추가 여유',transform=ax.transAxes,ha='center',fontsize=13)
    else:
        ax.plot([start[0],goal[0]],[start[1],goal[1]],color='#b4564f',linestyle=':',linewidth=2,zorder=5)
        ax.plot(path[:,0],path[:,1],color=blue,linewidth=3,marker='.',markersize=5,zorder=5)
        ax.text(.5,-.20,'빨간 점선: 막힌 직선 / 파란 선: 계산한 길',transform=ax.transAxes,ha='center',fontsize=13)
fig.text(.04,.12,'출발 전에 아는 것: 건물 배치 + 출발 위치 + 목적지',fontsize=16,color=navy)
fig.text(.04,.065,'A*가 새로 만드는 것: 막힌 칸을 피해 지나갈 중간 위치들의 목록',fontsize=16,color=blue,weight='bold')
fig.text(.04,.018,'비행 중 추가된 빨간 기둥은 이 사전 지도에 없음 → 거리 영상으로 확인하고 주변 계획이 다음 이동을 수정',fontsize=13,color='#526171')
out=HERE/'astar_지도와경로_설명.png'
fig.savefig(out,facecolor='white');plt.close(fig)
(HERE/'astar_지도와경로_설명.json').write_text(json.dumps(dict(illustration_only=True,city_flight_evidence=False,
    algorithm='existing project A*',blocked=blocked.tolist(),path=path.tolist(),status=status),ensure_ascii=False,indent=2))
print(json.dumps(dict(image=str(out),astar_passed=True,straight_blocked=True,illustration_only=True),ensure_ascii=False))

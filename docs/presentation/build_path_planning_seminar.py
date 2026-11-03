#!/usr/bin/env python3
"""Reuse the existing Compact CSS; build a self-contained, evidence-backed deck."""
from pathlib import Path
import base64,html,io,json,re,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from build_html_deck_compact import CSS,uri

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
RESEARCH=ROOT/'artifacts/research_planning_20261011'
VIDEO=ROOT/'artifacts/metropolis_rollout_video_20261012'
NAME='path_planning_seminar_20261012'
PLOT_RECORDS=[]

def card(title,text,color='blue'):
    return f'<div class="box {color}"><h3>{title}</h3><p>{text}</p></div>'

def table(headers,rows):
    return '<table class="table"><thead><tr>'+''.join(f'<th>{x}</th>' for x in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{x}</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table>'

def plot(paths,start,goal,curve=False):
    """Plot recorded world XY without rotation, fitting, smoothing or invented points."""
    plot_font='/mnt/c/Windows/Fonts/NotoSansKR-Regular.ttf'
    font_manager.fontManager.addfont(plot_font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=plot_font).get_name(),'axes.unicode_minus':False,'font.size':14})
    arrays=[np.asarray(p,float)[:,:2] for _,_,p in paths]
    assert all(len(p)>1 and np.isfinite(p).all() for p in arrays)
    directory=HERE/'plots_path_planning';directory.mkdir(exist_ok=True)
    name='selected_prediction_world_xy' if curve else 'astar_and_recorded_odom_world_xy'
    fig,ax=plt.subplots(figsize=(8,4.4),dpi=180,layout='constrained')
    ax.set_facecolor('#f8fbff');ax.grid(color='#dfe5ed',linewidth=.7)
    labels={'A*':'A*로 계산한 경로','odom':'실제 비행 위치 기록','curve':'선택된 예측 경로','first':'첫 구간: 0–0.5초','later':'둘째 구간: 0.5–1초'}
    series=[]
    for (label,color,_),points in zip(paths,arrays):
        ax.plot(points[:,0],points[:,1],color=color,label=labels[label],
                linewidth=2.5 if label!='odom' else 1.5,linestyle='--' if label=='A*' else '-')
        csv=directory/f'{name}_{"astar" if label=="A*" else label}.csv'
        np.savetxt(csv,points,delimiter=',',header='world_x_m,world_y_m',comments='',fmt='%.17g')
        assert np.array_equal(np.loadtxt(csv,delimiter=',',skiprows=1),points)
        series.append(dict(label=label,points=len(points),csv=str(csv.relative_to(ROOT)),
                           csv_sha256=hashlib.sha256(csv.read_bytes()).hexdigest()))
    if curve:
        p=arrays[0];assert len(p)==31
        for index,label in [(0,'t=0'),(15,'t=0.5s'),(30,'t=1.0s')]:
            ax.scatter(*p[index],color='#15263d',s=28,zorder=5)
            ax.annotate(label,p[index],xytext=(0,10),textcoords='offset points',fontsize=11,ha='center')
        ax.scatter(*p[1],color='#db409e',s=30,zorder=6,label='첫 예측 위치 (약 0.033초 뒤)')
        ax.set_title('계획 기록의 1초 예측 궤적 (실제 비행 궤적 아님)',fontsize=14)
    else:
        for p,label in [(start,'출발'),(goal,'목표')]:
            ax.scatter(*p,color='#15263d',s=30,zorder=5)
            ax.annotate(label,p,xytext=(0,10 if label=='출발' else -24),textcoords='offset points',ha='center')
        ax.set_title('계산된 A* 경로와 실제 비행 위치 기록',fontsize=14)
    ax.set_xlabel('지도 가로 위치 (m)');ax.set_ylabel('지도 세로 위치 (m)')
    ax.set_aspect('equal',adjustable='datalim');ax.margins(.15)
    ax.ticklabel_format(useOffset=False,style='plain')
    ax.legend(loc='best',fontsize=10,framealpha=.9)
    filename=directory/f'{name}.png';fig.savefig(filename);plt.close(fig)
    PLOT_RECORDS.append(dict(plot=str(filename.relative_to(ROOT)),renderer='Matplotlib',
                             transform='none: original world XY, equal metre scale',series=series))
    return f'<img class="plot" src="{uri(str(filename.relative_to(ROOT)))}" alt="{name}" style="object-fit:contain">'

def font_css(text):
    # Subset the user's installed Korean font; no network fonts are required.
    from fontTools import subset
    from fontTools.ttLib import TTFont
    chars=html.unescape(re.sub('<[^>]+>','',text))+' 표지 이전 다음 목차 전체화면 부록 발표자 노트 0123456789'
    rules=[]
    for filename,weight in [('NotoSansKR-Regular.ttf','400'),('NotoSansKR-Bold.ttf','700 900')]:
        source=Path('/mnt/c/Windows/Fonts')/filename
        font=TTFont(source);options=subset.Options();options.layout_features=['*']
        sub=subset.Subsetter(options=options);sub.populate(text=chars);sub.subset(font)
        buffer=io.BytesIO();font.save(buffer)
        rules.append(f"@font-face{{font-family:DeckKorean;src:url(data:font/ttf;base64,{base64.b64encode(buffer.getvalue()).decode()}) format('truetype');font-weight:{weight};font-display:block}}")
    return ''.join(rules)+'body{font-family:DeckKorean,"Noto Sans KR",sans-serif}'

def aerial_plot(route,flight):
    """Project recorded 3D positions through the actual overhead camera calibration."""
    from matplotlib import patheffects
    directory=ROOT/'artifacts/presentation_overhead_20261014'
    meta=json.loads((directory/'map_projection.json').read_text())
    source=Path(meta['source_world'])
    assert hashlib.sha256(source.read_bytes()).hexdigest()==meta['source_sha256']
    image_path=directory/'overhead_original_map.png'
    assert hashlib.sha256(image_path.read_bytes()).hexdigest()==meta['image_sha256']
    k=np.array(meta['K']).reshape(3,3);cx,cy,h=meta['camera_pose'][:3]
    def project(points):
        a=np.asarray(points,float);den=h-a[:,2];assert np.all(den>0)
        return np.column_stack((k[0,2]+k[0,0]*(a[:,0]-cx)/den,k[1,2]-k[1,1]*(a[:,1]-cy)/den))
    planned=np.column_stack((route['waypoints_xy'],np.full(len(route['waypoints_xy']),22.)))
    actual=np.asarray(flight['positions'])[:,1:4]
    fig,ax=plt.subplots(figsize=(8,4.4),dpi=200,layout='constrained')
    ax.imshow(plt.imread(image_path));ax.set_axis_off()
    for data,color,label,style in [(actual,'#e6aa28','실제 비행 기록','-'),(planned,'#194db1','A* 계산 경로','--')]:
        p=project(data)
        line,=ax.plot(p[:,0],p[:,1],color=color,linewidth=3 if style=='-' else 1.5,label=label,linestyle=style)
        if style=='-':line.set_path_effects([patheffects.Stroke(linewidth=5,foreground='white'),patheffects.Normal()])
    for x,y,z,label in [(*route['start_xy'],22.,'출발'),(*route['target_xy'],0.,'맥도날드'),(335.,335.,12.06,'서경대 캠퍼스')]:
        p=project([[x,y,z]])[0]
        ax.scatter(*p,s=16,color='white',edgecolors='#15263d',zorder=5)
        ax.annotate(label,p,xytext=(8,-14),textcoords='offset points',fontsize=10,color='#15263d',
                    bbox=dict(facecolor='white',alpha=.9,edgecolor='none',pad=2))
    ax.legend(loc='upper left',fontsize=10,framealpha=.95)
    filename=HERE/'plots_path_planning/actual_map_aerial_route.png'
    fig.savefig(filename);plt.close(fig)
    PLOT_RECORDS.append(dict(plot=str(filename.relative_to(ROOT)),renderer='Matplotlib over Gazebo camera image',
        image=str(image_path.relative_to(ROOT)),image_sha256=meta['image_sha256'],map_sha256=meta['source_sha256'],
        projection_metadata=str((directory/'map_projection.json').relative_to(ROOT)),
        coordinate_mapping='camera K and downward pose; planned route z=22m, actual full recorded XYZ',
        registration_scope='camera-calibrated projection; not independently surveyed ground-control registration'))
    return f'<img class="plot" src="{uri(str(filename.relative_to(ROOT)))}" alt="기존 도시 맵 상공 영상 위 계산 경로와 실제 기록" style="object-fit:contain">'

def build():
    runs=json.loads((RESEARCH/'final_stack_v3/research_regression.json').read_text())['runs']
    assert len(runs)==6 and all(r['expected_outcome_passed'] for r in runs)
    by={r['label']:r for r in runs}
    normal=[r for r in runs if r['kind']=='normal']
    horizon_rows=json.loads((RESEARCH/'rollout_v4/rollout_horizons.json').read_text())['rows']
    medians=[float(np.median([r['planning_ms'] for r in horizon_rows if r['horizon']==n])) for n in (1,2,3)]
    numeric_audit=dict(normal_trials=len(normal),fault_trials=len(runs)-len(normal),
        primitive_samples=sum(r['trajectory_sample_count'] for r in runs),
        primitive_collision_samples=sum(r['trajectory_collision_samples'] for r in runs),
        mesh_overlap_samples=sum(r['mesh_overlap_samples'] for r in runs),
        minimum_primitive_body_clearance_m=min(r['conservative_primitive_body_clearance_lower_bound_m'] for r in runs),
        maximum_normal_yaw_increment_deg=max(r['max_odom_yaw_increment_deg'] for r in normal),
        synthetic_selections=len(horizon_rows),synthetic_unsafe=sum(r['unsafe_selected'] for r in horizon_rows),
        synthetic_per_horizon=[sum(r['horizon']==n for r in horizon_rows) for n in (1,2,3)],
        synthetic_medians_ms=medians)
    assert numeric_audit['normal_trials']==4 and numeric_audit['fault_trials']==2
    assert numeric_audit['primitive_samples']==56591
    assert numeric_audit['primitive_collision_samples']==numeric_audit['mesh_overlap_samples']==0
    assert f"{numeric_audit['minimum_primitive_body_clearance_m']:.3f}"=='0.483'
    assert f"{numeric_audit['maximum_normal_yaw_increment_deg']:.3f}"=='2.000'
    assert numeric_audit['synthetic_selections']==612 and numeric_audit['synthetic_unsafe']==0
    assert numeric_audit['synthetic_per_horizon']==[204,204,204]
    assert [f'{m:.2f}' for m in medians]==['10.50','25.13','109.64']
    comparison=json.loads((RESEARCH/'global_final/global_comparison.json').read_text())
    astar=sum(r['segment_safe'] for r in comparison if r['algorithm']=='astar')
    rrt=sum(r['segment_safe'] for r in comparison if r['algorithm']=='rrtstar')
    assert astar==4 and rrt==10
    route=json.loads((VIDEO/'delivery_route.json').read_text())
    flight=json.loads((VIDEO/'flight_samples.json').read_text())
    plans=[p for _,p in flight['plans'] if p.get('status')=='OK' and p.get('algorithm')=='velocity_rollout']
    selected=next(p for p in plans if abs(p['current_yaw_rate_rps'])>.3 and p['current_speed_mps']>2)
    curve=selected['selected_trajectory_world']
    pathplot=plot([('A*','#0a4ea1',route['waypoints_xy']),('odom','#18883b',[p[1:3] for p in flight['positions']])],route['start_xy'],route['target_xy'])
    forecast=plot([('curve','#0a4ea1',curve),('first','#df7200',curve[:16]),('later','#18883b',curve[15:])],curve[0],curve[-1],True)
    pathplot=aerial_plot(route,flight)
    preview=uri('artifacts/metropolis_rollout_video_20261012/preview_2894.png')
    video=uri('artifacts/metropolis_rollout_video_20261012/metropolis_planning_evidence.mp4')
    sections=[];notes=[];titles=[]
    def add(title,subtitle,body,note,appendix=False):
        number=len(sections)+1;badge=f'B{number-10}' if appendix else f'{number:02d}'
        sections.append(f'<section class="slide" id="slide-{number}" data-appendix="{str(appendix).lower()}"><header class="head"><div class="num">{badge}</div><div class="title" style="padding-top:8px">{title}</div><div class="sub">{subtitle}</div></header><main class="body">{body}</main><div class="footer">종합설계 · 경로생성 · 2026.10.12</div></section>')
        titles.append(title);notes.append(note)

    sections.append('<section class="slide cover" id="slide-1"><div class="cover-inner"><div class="cover-title">종합설계</div><div class="cover-line"></div><div class="cover-project">경로설정</div><div class="cover-name">서현은 <span style="font-size:22px;color:#aebccc">· 2026.10.13</span></div></div></section>')
    titles.append('경로생성');notes.append('오늘은 지난 세미나에서 질문해 주신 경로생성에 초점을 맞춰 진행 상황을 보고드리겠습니다. 전역 경로를 계산하는 A*와, 현재 관측에서 두 스텝을 평가하는 지역 계획기를 연결했습니다. 어떤 좌표를 생성하고 실제로 어떻게 실행했는지, 검증한 범위까지 설명드리겠습니다. 본문10장, 약8~10분을 기준으로 구성했습니다.')

    add('지난 질문 → 이번 구현','기술 이름보다 입력·판단·출력과 검증을 연결',table(['교수님 질문의 의미','이번 답변','설명 위치'],[
        ['출발지부터 목적지까지 경로는?','지도·출발·목표를 입력해 A*로 자동 탐색','04–05'],
        ['비행을 시작하면 직진만 하는가?','새 Depth로 반복 재계획하고 다음 좌표 생성','03·06'],
        ['몇 스텝을 보고, 어디로 이동하는가?','0.5초 × 2구간 평가 → 첫 명령만 실행','06–07'],
        ['DINO·카메라·제어는 각각 무엇을 하는가?','질감 특징 / 거리 관측 / 위치·yaw 명령으로 분리','03'],
        ['경로가 좋고 안전하다는 근거는?','도착·기하 여유·회전·센서 오류를 분리 검사','08·부록'],
    ])+'<div class="statement">핵심: <span class="accent">한 번 정한 직선</span>이 아니라 <span class="good">관측 → 예측 → 다음 좌표 → 재관측</span></div><p class="note">질문은 자동 녹취의 의미 요약이며 직접 인용이 아니다. 출처: 새로운 녹음25.txt, 46:06–59:29 / 1:01:08–1:06:21.</p>',
    '교수님 질문을 다섯 가지로 묶었습니다. 전역 경로를 어떻게 만드는지, 비행 중에도 갱신하는지, 몇 스텝을 평가하는지, 인지와 명령이 어떻게 연결되는지, 결과를 무엇으로 검증하는지입니다. 뒤의 슬라이드에서 각각 구현과 측정 결과로 답하겠습니다. 교수님이 반드시 A*를 요구했다고 해석한 것은 아닙니다.')

    add('인지 → 계획 → 실행을 분리','지도·센서 관측이 실제 이동 좌표로 바뀌는 구조',
    '<div class="flow flow5">'+''.join(f'<div class="step"><div class="n">{n}</div><div class="t">{t}</div><div class="d">{d}</div></div>' for n,t,d in [('입력','기존 도시 지도','SDF + 출발·목표'),('전역','A* 경유 경로','목적지까지 좌표열'),('지역 입력','Depth + odom','FREE / OCCUPIED / UNKNOWN'),('지역 판단','2스텝 곡선 평가','100후보 · 유한 최소비용'),('출력','다음 위치·yaw','첫 명령 적분 → 다시 관측')])+'</div><div class="feedback">실제 odom·새 Depth ─────→ 다음 지역 계획으로 반복</div><div class="grid2">'+
    card('순항 경로생성','전방 Depth가 거리·관측 가능 영역을 제공<br>같은 시각의 Gazebo odom으로 좌표 변환<br><b>DINO 특징을 전역 A* 입력으로 쓰지 않는다.</b>')+
    card('도착 후 착륙 후보 판단','하향 RGB → DINOv2 질감 특징·군집 → 선호 점수<br>하향 Depth → 표면 높이·평탄성·footprint 검사<br><b>질감 선호가 기하 안전 검사를 대신하지 않는다.</b>','green')+'</div><div class="statement">이번 범위: <span class="accent">기하·위치/yaw 운동학</span> · 바람·질량·추력·공기역학 제외</div><p class="note">위치는 Gazebo odom을 사용한다. 비전만으로 위치를 추정하는 SLAM이나 실기체 비행제어를 검증한 것이 아니다.</p>',
    '전역 계획은 알려진 도시 지도에서 계산합니다. 순항 지역 계획은 전방 Depth와 같은 시각의 odom으로 현재 관측을 비용지도로 바꿉니다. DINOv2는 하향 RGB의 질감 특징을 제공하고 착륙 후보의 선호에 사용합니다. DINO가 물체 이름이나 경로 좌표를 직접 출력하지는 않습니다. 실제 움직임은 Gazebo의 위치와 yaw 명령으로 실행하므로, 바람과 추력 같은 역학은 이번 범위에서 제외했습니다.')

    add('왜 A*와 지역 재계획을 결합했는가?','사용자 논문 검토 → 동일 지도 탐색 비교 → 역할별 선택',
    table(['구분','A*','제한된 RRT* 구현'],[['시험','4목적지 × 1회','4목적지 × 3seed'],['경로 탐색 성공',f'<b class="good">{astar}/4</b>',f'{rrt}/12 · 캠퍼스1/3'],['조건','알려진 1m 점유격자·8연결','seed0/1/2 · 최대1,200회 반복'],['이번 선택','고정 도시에서 재현 가능한 전역 경로','대조군 · 모든 RRT*보다 A*가 우수하다는 뜻은 아님']])+
    '<div class="grid2">'+card('전역: A*','알려진 지도에서 목적지까지 경로를 탐색<br>기존 경유점 목록을 복사하지 않는다.')+card('지역: 기하학적 velocity-space rollout','실시간 Depth에서 짧은 곡선 후보를 생성·평가<br>새로 배치된 정적 시험 장애물에는 지역 재계획으로 대응','green')+'</div><p class="note">박유림(2024), 「RRTstar 알고리즘을 활용한 장애물 밀집 환경에서의 UAM 경로생성 연구」의 지도·탐색·pruning 구조 참고. UAM 속도·물리 선회반경은 복사하지 않았다.<br>지역 방식은 DWA에서 착안했지만 물리적 제동 안전 보장이나 완전한 MPC 구현이 아니다.</p>',
    '사용자께서 주신 RRT* 논문을 검토한 다음 두 전역 탐색을 같은 점유격자에서 비교했습니다. 제한된 RRT* 구현은12회 중10회, A*는 네 목적지 모두 경로를 찾았습니다. 고정 지도에서 재현성과 탐색 결과를 확보하는 목적에 A*를 선택했습니다. 이것은 제한된 구현의 비교이지 RRT* 일반의 열등함을 뜻하지 않습니다. 전역 지도에 없던 시험 박스에 대해서는 전방 Depth 기반 지역 재계획이 대응합니다.')

    add('A*: 출발·목표에서 경로를 자동 생성','원본 도시 맵을 유지하고 경유 좌표열을 새로 계산',
    '<div class="grid2" style="grid-template-columns:1.18fr .82fr"><div>'+pathplot+'<p class="note">맥도날드 녹화 비행 원자료. 경로와 궤적을 같은 world 좌표로 표시.<br>붉은 시험 박스는 지도 파일 수정이 아니라 Gazebo 실행 중 배치된다.</p></div><div>'+card('탐색 입력','원본 metropolis_seed0.world<br>출발(-210, −88) → 맥도날드(172, 68)')+card('탐색·후처리','1m 격자 · 8연결 · 모서리 관통 금지<br>고도22m 점유 판정 · 여유1.2m 팽창<br>충돌검사 pruning → 최대12m 간격 경유점')+card('경로를 못 찾으면?','막힌 출발·목표 또는 탐색 실패 시<br>직선으로 바꾸어 진행하지 않는다.','red')+'</div></div><div class="statement">고정한 것은 <span class="accent">목적지와 실험 조건</span> · 고정 경유점 복사가 아니라 <span class="good">실제 A* 탐색</span></div>',
    '왼쪽은 동일 도시에서 계산한 A* 경로와 실제 비행 궤적입니다. 지도는 바꾸지 않았습니다. 전역 탐색은22m 고도 평면의 점유격자에서8연결로 수행하고, 충돌하지 않는 지름길만 후처리합니다. 목적지는 입력 좌표지만 이동 경유점은 탐색으로 생성됩니다. 이 구현의 탐색 실패에는 직선 경로 fallback을 사용하지 않습니다. 단, GLOBAL_PLANNER_WORLD 없이 옛 controller를 단독 실행하는 legacy 호출에는 직선 fallback이 남아 있으므로 검증된 도시 실행기를 사용합니다. 전역 탐색은 완전한3D 상승·하강 계획이 아닙니다.')

    add('몇 스텝? 0.5초씩 두 구간을 예측','N=2 · 총1초 · 후보100개 · 첫 명령만 실행',
    '<div class="grid2" style="grid-template-columns:1.15fr .85fr"><div>'+forecast+'<p class="note">실제 선택된 곡선을 첫 예측 이동 방향 기준으로 회전해 표시했다.<br>예측한 것은 드론의 자기 경로이며 장애물의 미래 이동은 아니다.</p></div><div>'+card('후보 생성','속도 목표4개: 0 / 2 / 4 / 8m/s<br>구간별 회전율 목표5개: −60 / −30 / 0 / 30 / 60°/s<br><b>4 × 5² = 100개의 두 구간 조합</b>')+card('선택','OCCUPIED·UNKNOWN을 지나는 후보 제외<br>첫 구간도 진행 또는 목표 방향 개선 필요<br>남은 유한 후보 중 최소비용 선택','green')+card('실행과 갱신','첫 명령으로 1/30초 뒤 좌표를 적분<br>명목0.25초마다 새 관측으로 재계획<br><b>0.5초 뒤 milestone으로 순간 이동하지 않는다.</b>')+'</div></div><table class="table compact"><tr><th>N1</th><th>N2 · 이번 기본값</th><th>N3</th></tr><tr><td>0.5초 / 20후보 / 중앙값10.50ms</td><td>1초 / 100후보 / 중앙값25.13ms</td><td>1.5초 / 500후보 / 중앙값109.64ms</td></tr></table><p class="note">최종코드 합성 비교: 각204선택, 위험 선택0. 실제 도착 비교가 아니며 N2는 예측범위·계산량의 타협값이다.</p>',
    '기본 스텝은 거리가 아니라 시간입니다. 한 구간0.5초를 두 구간 평가하므로1초 앞을 봅니다. 속도 목표는 horizon 동안 하나를 선택하고 회전율 목표를 각 구간에서 조합하여100후보를 만듭니다. 최고속도에서의 명목 거리는8m지만 가감속과 회전 중 실제 길이는 다릅니다. 두 구간 전체를 실행하지 않고 첫 속도·회전율 명령으로 다음 제어 tick의 좌표를 생성합니다. 새로운 관측에서 다시 평가하는 receding-horizon 방식입니다. 최종코드에서N1/N2/N3를 같은 합성 장면과초기속도로각204회 비교했습니다. N2는예측범위를늘리면서N3의500후보계산부담을줄이는타협값이지최적값으로증명한것은아닙니다.')

    add('예측한 움직임을 실제 다음 좌표로 연결','카메라 보간만이 아니라 실제 위치·yaw 명령을 연속 생성',
    '<div class="grid2">'+card('기법: 예측과 실행의 갱신 규칙 통일','현재 위치·방향·속도·회전율에서 후보 생성<br>속도와 회전율을 제한 보간해 연속 갱신<br>선택한 후보의 첫 명령만 실행<br>새 관측을 반영해 반복 재계획<br><b>곡선 시각화뿐 아니라 실행에도 같은 규칙 적용</b>')+
    card('실제 회전의 측정','최종 정상 비행에서<br><span class="big good">최대2.000° / odom표본</span><br>경유점 전환·착륙에서 yaw를0으로 리셋하지 않음<br>최대회전율60°/s는 명령 보간 정책값','green')+'</div><div class="grid2">'+card('반례1: 목표를 벗어난 뒤 직진','H1 방향 비용보다 선회 벌점이 커지는 편향 발견<br>방향 비용 보완 + 반대 방향 목표 회귀 시험','red')+card('반례2: 개선을 두 번째 구간으로 미룸','첫 구간 정지만 반복하는 지연 문제 발견<br><b>실행할 첫0.5초 구간에도 개선을 요구</b>','red')+'</div><p class="note">센서 손실의 긴급 정지는 정상 이동 보간과 구분한다. 위 수치는 표본 간 yaw 변화이며 물리 가속도 인증이나 모든 경로의 매끄러움 증명이 아니다.</p>',
    '곡선을 그려 보여주는 것만으로는 충분하지 않아 실제 이동에도 같은 적분기를 연결했습니다. 경유점에서 방향을 바로 대입하거나 착륙 시yaw를0으로 돌리는 동작을 제거했습니다. 실제 odom에서 정상 네 비행의 최대 방향 변화는2도였습니다. 중간 실패도 있었습니다. 첫째는 직진이 과도하게 유리한 비용 편향, 둘째는 두 번째 구간에서만 좋아지는 계획을 선택해 첫 정지 명령을 반복하는 문제였습니다. 방향 비용과 첫 구간 비지연 조건으로 수정하고 최종 코드에서 다시 검증했습니다.')

    resultrows=[]
    for key,label in [('mcdonalds_h2','맥도날드'),('civic_h2','시민광장'),('subway_h2','써브웨이'),('campus_h2','서경대 캠퍼스')]:
        r=by[key];resultrows.append([label,f'{r["goal_distance_m"]:.3f}m',f'{r["elapsed_sec"]:.3f}s',f'{r["plan_ms_p95"]:.3f}ms','도착·궤적 통과'])
    add('같은 맵·같은 최종 코드로 검증','네 목적지 각각1회 · 도착과 궤적을 함께 판정',
    table(['목적지','목표 XY 오차','소요시간','지역계획 p95','판정'],resultrows)+
    '<div class="metricrow four"><div class="metric"><b>4 / 4</b><span>정상 도착·궤적 검사<br>오차 기준2m 이내</span></div><div class="metric"><b>0건</b><span>6회 기하 감사 관통·mesh겹침<br>primitive56,591표본</span></div><div class="metric"><b>0.483m</b><span>보수적 primitive<br>기체 여유 하한의 최솟값</span></div><div class="metric"><b>83 / 83</b><span>기존 최종 단위검사<br>합성612선택: 위험0</span></div></div><div class="grid2">'+card('전방 센서 오류','오류6종 정지 창 최대이동0m<br>복구 후 추가 비행 도착: 1/1','green')+card('하방 센서 지속 손실','약30초 hover 후 예상ABORT: 1/1<br><b>착륙 성공이 아니라 올바른 중단 결과</b>','green')+'</div><p class="note">정상4회 + 전방복구1회 + 하방중단1회 = 기대결과6/6. 개발·수정 전 결과는 합산하지 않는다.<br>4개 코스 각1회 검증이며 전체 도시의 안전성·반복 통계·최적성 입증이 아니다. 계획시간은 worker 계산 시간이다.</p>',
    '같은 최종 코드로 네 목적지에 한 번씩 비행했습니다. 도착 오차는 모두2m 이내였고, 캠퍼스도0.725m였습니다. 도착 메시지만으로 성공을 정하지 않고 전체 궤적의 기하 관통과 mesh 표면 겹침을 검사했습니다. 전방 입력 오류 시험은 복구 후 도착했고, 하방 센서 상실 시험은12m에서 유지한 뒤 중단했습니다. 따라서 중단을 정상 도착 성공에 포함하지 않습니다. 56,591표본은 동일코드6회 전체의 primitive 감사 수치이고 반복된 독립 비행 수가 아닙니다. 단위83개와 합성612개도 실제 비행과 분리합니다.')

    add('비행 영상: 예측과 실제 궤적을 함께 확인','원본 metropolis_seed0 · 최신 알고리즘 · 추가 녹화1회 통과',
    f'<div class="grid2 video-grid"><div><video id="flight-demo" controls playsinline preload="metadata" poster="{preview}" aria-label="최종 경로생성 맥도날드 비행"><source src="{video}" type="video/mp4"></video><div class="clips"><button onclick="clip(7,22)">장애물 대응</button><button onclick="clip(30,50)">도심·회전</button><button onclick="clip(104,131.16)">접근·착륙</button></div></div><div>'+card('영상에서 볼 것','노랑: 첫0.5초 예측<br>초록: 남은0.5초 예측<br>분홍: 다음 pose명령<br>파랑: 실제 odom 궤적')+card('녹화 비행 판정','도착오차0m · primitive/mesh겹침0<br>다음 pose245개 명령 대응245/245<br>최대 yaw증분1.267°/표본','green')+'<p class="note">붉은 박스는 실행 중 배치한 정적 시험 장애물이다.<br>출력30fps CFR / 실제 수신22.066fps.<br>프레임 반복이 있으며 영상의30fps를 실제 센서율로 주장하지 않는다.<br>기존6회 회귀와 추가 녹화1회는 분리한다.</p></div></div>',
    '영상은 새 알고리즘으로 추가 녹화한 실제 Gazebo 비행입니다. 전체131초를 모두 재생하기보다 버튼으로 필요한 구간을 선택합니다. 오른쪽의 두 예측 구간과 실제 이동 궤적을 함께 보시면 첫 명령을 실행한 뒤 경로가 갱신되는 것을 확인할 수 있습니다. 빨간 박스는 움직이지 않는 시험 장애물입니다. 실제 수신은22fps 수준이고 출력만30fps이므로 화면 프레임률과 운동학적 경로 연속성을 구분합니다. 드론을 가리는HUD는 넣지 않았습니다.')

    add('이번 결론과 추후 작업','경로생성·다음 좌표·실제 비행의 연결을 확보',
    '<div class="statement"><span class="accent">A* 전역 경로</span> + <span class="accent">2스텝 곡선 재계획</span> → <span class="good">시험한 코스에서 연속 회전·도착 확인</span></div><div class="grid2">'+card('이번에 완료한 것','지도에서 경유 경로 자동 생성<br>현재 관측에서1초 자기 경로 예측<br>첫 명령으로 다음 좌표 생성·반복 실행<br>실제 yaw 연속성 개선·기하 감사<br>센서 무효 시 정지·복구·중단','green')+card('추후 작업','대시보드 판단·궤적 시각화와 조작 편의 개선<br>사용자 장애물 배치 기능 확장<br>다른 출발점·조건별 반복 및 가중치 비교<br>움직이는 장애물·물 등 의미 인식 추가 검증')+'</div><div class="box red"><h3>아직 주장하지 않는 것</h3><p>모든 도시 경로의 안전성 · 가중치와horizon의 최적성 · 장애물 미래 이동 예측 · 완전한3D 전역 계획 · 실기체 역학 비행</p></div><p class="note">같은 시험 조건에서의 구현·검증 결과다. DINO·Depth·A*·제어의 역할을 분리하고 경로생성 피드백에 대한 답을 구체화했다.</p>',
    '정리하면 지도에서 전체 경로를 생성하고, 지역 관측에서 두 스텝을 평가하여 다음 좌표를 명령하는 구조를 구현했습니다. 시험한 네 코스에서는 연속 회전과 도착을 확인했고 입력을 잃었을 때도 동작을 분리 검증했습니다. 다음 단계는 대시보드 시각화와 사용자 조작 편의 개선, 조건별 반복 시험입니다. 모든 경로의 안전성이나 가중치의 최적성을 증명했다고 말씀드리는 것은 아닙니다.')

    add('수치의 근거와 후보 선택 비용','수치 종류를 구분: 기하·실험 정책·측정 기준',
    table(['수치','의미','근거와 한계'],[['22m / 1m / 1.2m','전역 고도 / 격자 / 팽창 여유','고정 도시의 기하 탐색 정책 · 전체3D 계획 아님'],['0.5초 × N2','예측구간·horizon','재계획0.25초의 두 배인 구간 · N2 최적성 미입증'],['8m/s / 12m/s²','최대 명령속도 / 속도 변화','기존 명령속도 유지·연속 보간 정책 · 물리 한도 아님'],['60°/s / 120°/s²','회전율 / 회전율 변화','30Hz에서 최대2°/tick · 0.5초 동안 최대회전율 도달'],['표면 + 0.35m','착륙 origin 높이','허용 단차0.04m + 추가0.01m 보강 · 접촉 착륙 인증 아님'],['XY ≤2m / yaw ≤5°/표본','도착 / 표시 점프 판정','실측 최대1.249m / 2° · 정책 기준과 측정값 구분']])+
    '<div class="box blue"><h3>기법: 위험 후보 제외 후 비용 기반 선택</h3><p>진행·장애물 여유·선회·목표 방향·저속 벌점을 함께 평가한다.<br>장애물·미관측 영역을 통과하거나 첫 구간에 개선이 없는 후보는 제외한다.<br>남은 유한 후보에서 최소비용을 선택하며 전역 최적성을 주장하지 않는다.</p></div>',
    '여기서 명령 변화 한도는 질량이나 추력에서 계산한 값이 아닙니다. 위치 명령을 연속적으로 생성하기 위한 정책값입니다. 비용도 상대 가중치이며, 검증한 최적이라는 표현은 유한 후보 중 최소비용 선택에 한정됩니다. 전역적으로 최적이라는 증명은 없습니다. 착륙 높이는 개발 시험의mesh 반례를 보고0.05m 추가했으며 감사 모델 크기를 줄여서 통과시킨 것은 아닙니다.',True)

    add('실패를 보존하고 최종 버전을 분리','수정 전 성공을 최종 성공률에 섞지 않음',
    table(['단계','실패·반례','수정 / 재검증'],[['전역 지도 구성','지형 전체 경계로 출발 차단 / clipping 입력 오류','고도별 삼각형 clipping 수정 · global_final만 비교'],['초기 H1 최종 스택','직진 편향 · 목표 오차692.213m','방향 비용 보완 · 반대 방향 목표 회귀'],['개발 캠퍼스','도착했지만 기체 mesh5표본 겹침','origin 여유0.30→0.35m · 감사 크기 유지'],['v2 써브웨이','무진행 첫 구간 반복 · 오차263.492m / timeout','첫 구간 진행·방향 개선 조건 · v3 도착1.054m'],['최종 v3','정상4/4 + 센서2회 기대결과2/2','전체 종료0 · down 원 runner종료1은 기대ABORT로 보존']])+
    '<div class="grid2">'+card('독립 감사','primitive: 명시box/cylinder 전체고도 감사<br>mesh: 110개 삼각형 표면 검사<br>도착·센서·yaw·명령 대응은 별도 판정')+card('감사의 한계','mesh 초기 내부 포함·물리 접촉 인증은 아님<br>지형·관측범위·제한된 정적 기억 가정<br>매표본을 독립 비행 trial로 해석하지 않음','red')+'</div>',
    '실패 자료는 삭제하지 않았습니다. 개발 캠퍼스의착륙 메시지는 도착했더라도mesh 감사가 실패했으므로 당시에는 통과로 판정하지 않았습니다. 이후 origin여유를 보강했고 최종 캠퍼스 시험에서 도착·mesh가 함께 통과했습니다. 써브웨이도v2에서는 도착 실패였고 첫 구간 조건을 수정한v3에서 다시 확인했습니다. 이 구분을 지켜 최종 분모는 같은코드6회만 사용했습니다.',True)

    add('피드백 대응과 근거 출처','직접 인용이 아니라 녹취 의미 요약 · 역할과 범위의 답변',
    table(['질문 / 시점','답변','근거'],[['Gazebo·카메라·제어의 역할 / 46:06–48:24','시뮬레이션 odom·RGB/Depth·직접 pose명령을 분리','슬라이드03 · 실제 ROS 토픽'],['경로 생성 / 49:17–50:00','A* 전역 탐색 + 관측 기반 지역 곡선 평가','geometric_global_planner.py'],['각도·다음 좌표·스텝 / 53:54–59:29','N2/1초 · 첫 명령 적분 · 반복 갱신','geometric_rollout_planner.py / mission_controller.py'],['DINO 출력 / 1:01:08–1:02:51','질감 특징·군집·선호 · 객체 이름이나 경로 직접 출력 아님','landing_detector.py / landing_surface_policy.py'],['분할→다음 목표 / 1:02:51–1:04:02','Depth 점유/관측 영역 → 좌표 후보 · RGB 의미분류의 계획 연결은 미검증','local_path_planner.py / rollout'],['실시간·horizon 비교 / 1:04:02–1:07:39','N1/N2/N3 합성 비교 · 실제 yaw·센서 정지 측정','rollout_v4 / final_stack_v3']])+
    '<p class="note">교수 녹취: 새로운 녹음25.txt. 정릉동2.txt는 다른 발표 녹취로 사용하지 않았다.</p><p class="note">문헌: 박유림(한국항공대학교,2024), RRTstar 기반 UAM 경로생성 연구.<br><a href="https://arxiv.org/abs/1105.1186">Karaman &amp; Frazzoli, Sampling-based Algorithms for Optimal Motion Planning</a> · <a href="https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/fox_dieter_1997_1/fox_dieter_1997_1.pdf">Fox et al., The Dynamic Window Approach to Collision Avoidance</a><br>원자료: artifacts/research_planning_20261011/global_final/ · final_stack_v3/ · rollout_v4/ · artifacts/metropolis_rollout_video_20261012/</p>',
    '이 표는 교수님 질문에 대응하는 구현과 원자료입니다. 순항은Depth비용지도를 사용하며 DINO를 전체 경로생성의 핵심으로 잘못 설명하지 않습니다. 녹취는자동전사의 의미를 요약했고 다른발표 녹취를 교수질문 출처로 섞지 않았습니다. 연구논문은알고리즘선정과구조에 참고했지만 사용자의UAM논문을 완전재현하거나 원DWA의제동안전성을 증명한 것은 아닙니다.',True)

    # The presentation speaks in the presenter's own voice; provenance stays in research records.
    opening='오늘 내용은 다음과 같은 의문에서 시작되어서 각각에 대한 답변으로 진행하겠습니다.'
    notes[0]='지도에서 전역 경로를 만들고, 비행 중에는 두 스텝을 예측해 다음 좌표를 갱신하는 구조를 구현했습니다. '+opening
    titles[1]='문제: 고정 경로만으로는 새 장애물에 대응할 수 없다'
    questions=table(['출발한 의문','확인할 핵심'],[
        ['목적지까지의 경로를 자동으로 만들 수 있는가?','고정 경유점 대신 지도 기반 탐색'],
        ['비행을 시작한 뒤에도 경로를 바꿀 수 있는가?','새 관측을 반영한 반복 재계획'],
        ['몇 스텝을 예측하고 다음 좌표는 어떻게 정하는가?','시간 구간 · 후보 평가 · 실행 좌표'],
        ['예측한 곡선을 실제로 연속 실행할 수 있는가?','예측과 실행의 연결 · 회전 변화'],
        ['도착과 안전성을 무엇으로 확인할 것인가?','목표 오차 · 궤적 여유 · 센서 오류 대응'],
    ])+'<div class="statement">답: <span class="accent">A* 전역 경로</span> + <span class="good">관측 → 2스텝 예측 → 다음 좌표 → 재관측</span></div><p class="note">검증 범위: 기존 도시 맵의 기하·위치/yaw 운동학. 바람·추력 등 역학은 제외한다.</p>'
    sections[1]=re.sub(r'<main class="body">.*?</main>',lambda _:f'<main class="body">{questions}</main>',sections[1],flags=re.S)
    sections[1]=sections[1].replace('지난 질문 → 이번 구현',titles[1]).replace('기술 이름보다 입력·판단·출력과 검증을 연결','문제정의 → 답 → 구현 → 검증')
    notes[1]='고정 경로만으로 새로운 장애물에 대응할 수 없다는 문제에서 출발했습니다. '+opening+' 답은 A* 전역 탐색과 관측 기반 두 스텝 재계획을 연결하는 것입니다.'
    sections[3]=sections[3].replace('사용자 논문 검토','문헌 검토')
    notes[3]=notes[3].replace('사용자께서 주신 RRT* 논문','관련 RRT* 연구')
    sections[9]=sections[9].replace('DINO·Depth·A*·제어의 역할을 분리하고 경로생성 피드백에 대한 답을 구체화했다.','경로를 자동 생성하고 관측으로 갱신하는 구조를 구현했다. 결과는 같은 시험 조건의 기하·운동학 검증에 한정된다.')
    titles[12]='핵심 의문에 대한 구현과 근거'
    source_table=table(['의문','답','구현·검증 근거'],[
        ['관측과 실행의 역할은?','odom·RGB/Depth·다음 pose명령을 분리','ROS 토픽 / mission_controller.py'],
        ['경로는 자동 생성되는가?','A* 전역 탐색 + 지역 곡선 평가','geometric_global_planner.py'],
        ['몇 스텝을 보고 어떻게 이동하는가?','2스텝·1초 평가 → 첫 명령 적분 → 재계획','geometric_rollout_planner.py'],
        ['DINO는 무엇을 출력하는가?','질감 특징·군집·선호, 경로 좌표 직접 출력 아님','landing_detector.py'],
        ['관측이 다음 좌표로 연결되는가?','Depth 비용지도 → 후보 평가 → 다음 pose','local_path_planner.py / mission_controller.py'],
        ['예측·실행 결과의 근거는?','N1/N2/N3 합성 비교 · 도착·yaw·센서 검사','rollout_v4 / final_stack_v3'],
    ])
    bibliography=re.search(r'<p class="note">문헌:.*?</p>',sections[12],re.S).group()
    sections[12]=re.sub(r'<main class="body">.*?</main>',lambda _:f'<main class="body">{source_table}{bibliography}</main>',sections[12],flags=re.S)
    sections[12]=sections[12].replace('피드백 대응과 근거 출처',titles[12]).replace('직접 인용이 아니라 녹취 의미 요약 · 역할과 범위의 답변','역할·예측·실행·검증을 실제 코드와 실험 자료에 연결')
    notes[12]='각 의문에 대한 답은 실제 코드와 실험 자료로 확인했습니다. 순항은 Depth 비용지도로 판단하며 DINO는 착륙 후보의 질감 선호를 제공합니다. 문헌은 구조 선정에 참고했지만 UAM 실험을 완전히 재현하거나 원 DWA의 물리 제동 안전성을 증명한 것은 아닙니다.'
    # Move detailed algorithm comparison and integration evidence out of the main talk.
    order=[0,1,2,4,5,7,8,9,3,6,10,11,12]
    sections=[sections[i] for i in order];notes=[notes[i] for i in order];titles=[titles[i] for i in order]
    new_titles={2:'답: 지도·관측을 다음 위치·yaw 명령으로 연결한다',3:'A*가 출발·목표에서 전역 경로를 자동 생성한다',4:'1초 앞의 2스텝을 평가하고 첫 명령만 실행한다',5:'시험한 네 코스에서 도착·궤적 검사를 통과했다',7:'경로생성·재계획 구현 완료, 일반 안전성·최적성은 미입증'}
    for i,title in new_titles.items():
        sections[i]=sections[i].replace(titles[i],title);titles[i]=title
    sections[4]=sections[4].replace('<b>0.5초 뒤 milestone으로 순간 이동하지 않는다.</b>','<b>예측과 같은 적분식으로 위치·yaw를 연속 갱신</b><br>정상4회: 최대yaw변화2.000°/odom표본')
    for i in range(len(sections)):
        sections[i]=sections[i].replace('실제 선택된 곡선을 첫 예측 이동 방향 기준으로 회전해 표시했다.','계획 로그의 선택 궤적을 원래 World XY로 표시했다. 단위: m.').replace('4 × 5² = 100개의 두 구간 조합','속도·구간별 회전율을 조합한 100후보').replace('같은 적분식','같은 갱신 규칙').replace('0.5초 × N2','구간0.5초 · 2스텝')
        notes[i]=notes[i].replace('같은 적분기','같은 위치·방향 갱신 규칙')
    titles[0]='종합설계 · 경로설정'
    horizon_table=re.search(r'<table class="table compact">.*?</table><p class="note">최종코드 합성 비교:.*?</p>',sections[4],re.S).group()
    sections[4]=sections[4].replace(horizon_table,'<div class="statement">100후보의 <span class="accent">1초 곡선</span>을 평가하되, <span class="good">다음 제어 tick 좌표만 실행</span>하고 다시 관측한다.</div><p class="note">N2는 예측범위·계산량의 타협값이며 최적성은 미입증. 표본 간 yaw 변화는 물리 성능 보장이 아니다. N1/N2/N3 비교는 부록에 제시.</p>')
    sections[8]=sections[8].replace('</main>',horizon_table+'</main>')
    # Explain the actual methods and their selection reasons in the main talk.
    def set_body(index,body):
        sections[index]=re.sub(r'<main class="body">.*?</main>',lambda _:f'<main class="body">{body}</main>',sections[index],flags=re.S)
    set_body(2,
        '<div class="statement">전체 길은 <span class="accent">A*</span>로 찾고, 비행 중에는 <span class="good">짧은 경로를 다시 비교</span>한다.</div>'
        '<div class="flow" style="grid-template-columns:repeat(3,1fr)">'
        '<div class="step"><div class="n">① 전체 길 찾기</div><div class="t">지도 + 출발·목표</div><div class="d">목적지까지 이동할 위치 목록 생성</div></div>'
        '<div class="step"><div class="n">② 주변 보고 수정</div><div class="t">거리 카메라 + 현재 위치</div><div class="d">장애물을 피할 짧은 경로 후보 비교</div></div>'
        '<div class="step"><div class="n">③ 조금 이동 후 반복</div><div class="t">다음 위치·방향 명령</div><div class="d">새 관측으로 경로를 다시 선택</div></div></div>'
        '<div class="grid2">'+card('A*: 목적지까지 전체 길을 찾는 알고리즘',
        '지도에서 막힌 곳을 피하며 이동할 위치를 탐색한다.<br><b>선택 이유:</b> 이미 알고 있는 도시 지도에서<br>같은 조건의 경로를 다시 계산하기에 적합하다.')+
        card('지역 계획: 여러 짧은 경로를 비교하는 방법',
        '속도와 회전 방향을 달리해 후보를 만들고,<br>충돌하지 않으면서 목표로 나아가는 후보를 고른다.<br><b>선택 이유:</b> 지도에 없던 장애물에도 관측으로 대응한다.','green')+'</div>'
        '<p class="note">지역 계획은 DWA(속도·회전 후보를 비교하는 방법)에서 착안한 자체 구현이다. 원래 DWA의 물리적 제동 안전 보장을 재현한 것은 아니다.</p>'
        '<p class="note">착륙 단계의 DINOv2는 사진의 질감 특징을 비교한다. 경로 좌표를 직접 만들지는 않으며, 착륙 가능 여부는 거리·높이 검사로 따로 확인한다.</p>')
    set_body(3,
        '<div class="grid2" style="grid-template-columns:1.18fr .82fr"><div>'+pathplot+
        '<p class="note">기존 맵을 실제로 위에서 촬영한 화면에 계산 경로와 비행 기록을 겹쳤다.<br>맥도날드 비행 사례다. 캠퍼스 표시는 위치 안내이며 이 선이 캠퍼스 비행을 뜻하지 않는다.</p></div><div>'+
        card('어떤 방법인가? · A* (에이스타)',
        '이동한 거리와 목표까지 남은 거리를 함께 보고<br>탐색할 위치의 우선순위를 정한다.<br>지도에서 막힌 곳을 피해 전체 길을 찾는다.')+
        card('왜 선택했는가?',
        '지도와 목적지가 정해진 이번 실험에 적합하다.<br>같은 지도 비교에서 네 목적지 모두 길을 찾았다.<br><b>다른 알고리즘보다 항상 우수하다는 뜻은 아니다.</b>','green')+
        card('실제로 무엇을 만드는가?',
        '입력: 지도·출발 위치·목표 위치<br>출력: 이동할 위치 목록<br>길을 못 찾으면 직선으로 바꿔 진행하지 않는다.')+'</div></div>'
        '<div class="statement">목적지는 정해도, <span class="accent">이동 경로는 미리 적어둔 좌표를 복사하지 않고 탐색해서 만든다.</span></div>')
    set_body(4,
        '<div class="grid2" style="grid-template-columns:1.15fr .85fr"><div>'+forecast+
        '<p class="note">실제로 선택된 예측 기록1개의 예시다. 실제 실행 경로와 구분한다.<br>드론이 갈 경로를 예측하며, 장애물의 미래 움직임은 예측하지 않는다.</p></div><div>'+
        card('어떤 방법인가? · 짧은 경로 후보 비교',
        '속도·회전 방향을 바꾸어 <b>100개 후보</b>를 만든다.<br><b>0.5초씩 2구간, 총1초</b> 동안의 움직임을 비교한다.<br>장애물 또는 확인하지 못한 공간을 지나는 후보는 뺀다.')+
        card('왜 2스텝인가?',
        '바로 다음 구간뿐 아니라 그다음 진행도 보기 위해서다.<br>3스텝보다 후보 수·계산 부담을 줄이는 선택이다.<br><b>예측 범위와 계산량의 절충이며 최적값 증명은 아니다.</b>','green')+
        card('어떻게 움직이는가?',
        '좋은 후보의 첫 명령으로 다음 위치를 정한다.<br>예측과 실행에 같은 위치·방향 갱신 규칙을 쓴다.<br>목표 주기0.25초마다 새 관측으로 다시 선택한다.')+'</div></div>'
        '<div class="statement"><span class="accent">1초 앞을 비교</span>하지만 한 번에 전부 실행하지 않고, <span class="good">조금 이동 → 다시 관측 → 다시 선택</span>한다.</div>'
        '<p class="note">DWA에서 착안한 자체 구현. 정상4회에서 기록 사이 최대 방향 변화2.000°. 실제 기체의 물리 성능을 보장하는 수치는 아니다.</p>')
    notes[2]='전체 길 찾기와 가까운 장애물 대응을 나눴습니다. A*, 에이스타는 지도에서 막힌 곳을 피해 목적지까지 길을 찾는 알고리즘입니다. 기존 지도와 목적지가 정해져 있어 이 방법을 선택했습니다. 비행 중에는 속도와 회전 방향이 다른 여러 짧은 경로를 비교해 새 장애물에 대응합니다. 이 지역 방법은 DWA에서 착안한 자체 구현이며, 원래 DWA의 물리적 제동 안전 보장을 구현했다고 주장하지 않습니다. 착륙에 쓰는 DINOv2는 사진의 질감 특징을 비교하는 모델이지 경로 좌표를 만드는 알고리즘은 아닙니다.'
    notes[3]='A*는 이동한 거리와 목표까지 남은 거리를 함께 보고 탐색할 위치의 우선순위를 정합니다. 지도에서 막힌 곳을 피하며 목적지까지 이동할 위치 목록을 만듭니다. 이미 알고 있는 도시 지도에서 경로를 재현할 수 있고, 같은 지도 비교에서 네 목적지 모두 길을 찾아 선택했습니다. 그래프는 계산 경로와 실제 위치 기록입니다. 경유 위치를 손으로 고정한 것이 아닙니다. 전역 탐색은 정해진 높이의 평면에서 수행하며 상승·하강 전체를 한 번에 계획하는 것은 아닙니다. 검증한 도시 실행에서는 탐색 실패 시 직선으로 대신 진행하지 않습니다.'
    notes[4]='비행 중에는 앞으로 1초 동안 갈 수 있는 짧은 경로100개를 비교합니다. 0.5초씩 두 구간을 보며, 장애물이나 아직 확인하지 못한 공간을 지나는 후보는 제외합니다. 2스텝은 바로 다음 구간 이후의 진행도 보면서 3스텝의 계산 부담을 줄이려는 선택입니다. 최적이라고 증명한 값은 아닙니다. 고른 후보를 전부 실행하지 않고 첫 명령으로 조금 이동한 다음 새 관측으로 다시 선택합니다. 따라서 출발한 뒤 끝까지 같은 직선만 따라가는 구조가 아닙니다.'
    notes[5]='같은 최종 코드로 네 목적지에 한 번씩 비행했고, 모두 목표에서2m 이내에 도착했습니다. 캠퍼스의 목표 위치 오차는0.725m였습니다. 도착 표시뿐 아니라 이동 기록을 따라 장애물과 기체가 겹치는지 확인했습니다. 전방 센서 오류 시험은 복구 후 도착했고, 아래쪽 센서 상실 시험은12m 높이에서 대기하다 중단했습니다. 이 중단은 정상 도착 성공에 포함하지 않습니다. 정상 비행4회와 센서 오류2회의 전체 위치 기록56,591개를 검사했으며, 이를56,591번 비행한 것으로 계산하지 않습니다. 코드 기능 검사83개와 가상 장면의 후보 선택612회도 실제 비행과 구분합니다.'
    notes[6]='영상은 같은 도시 맵에서 추가로 녹화한 컴퓨터 시뮬레이션 비행입니다. 필요한 구간만 선택해 예측한 경로와 실제 이동을 봅니다. 빨간 박스는 움직이지 않는 시험 장애물입니다. 실제 영상 수신은 초당 약22장이며 저장 영상은 초당30장이라 반복되는 화면이 있습니다. 영상의 끊김과 이동 경로의 연속성은 별도로 확인했습니다. 드론을 가리는 설명 상자는 넣지 않았습니다.'
    # Translate prose only; retain filenames, data keys and academic reference titles.
    easy_terms=[('기하학적 velocity-space rollout','속도·회전별 짧은 경로 후보 비교'),('receding-horizon','조금 실행한 뒤 다시 계획하는'),
        ('Gazebo odom','시뮬레이션 위치 기록'),('odom표본','위치 기록 사이'),('odom','위치 기록'),
        ('FREE / OCCUPIED / UNKNOWN','빈 공간 / 장애물 / 미확인 공간'),('OCCUPIED/UNKNOWN','장애물·미확인 공간'),('OCCUPIED·UNKNOWN','장애물·미확인 공간'),
        ('RGB/Depth','사진/거리 영상'),('하향 RGB','아래쪽 사진'),('전방 Depth','전방 거리 영상'),('하향 Depth','아래쪽 거리 영상'),('Depth','거리 영상'),('RGB','사진'),
        ('위치/yaw 운동학','위치·방향의 움직임'),('yaw','방향'),('회전율','회전 속도'),('horizon','미리 보는 시간 범위'),
        ('velocity_rollout','짧은 경로 후보 비교'),('rollout','짧은 경로 후보 비교'),('pose명령','위치·방향 명령'),('pose','위치·방향'),
        ('제어 tick','이동 갱신 시점'),('milestone','예측 구간 끝'),('footprint','기체가 차지하는 범위'),('pruning','불필요한 경유점 줄이기'),
        ('primitive','단순 도형 장애물'),('mesh','건물 표면 모델'),('origin','기체 중심'),('fallback','대체 경로'),('legacy','이전 버전'),
        ('p95','95% 처리시간'),('기하 감사','장애물과 기체 겹침 검사'),('기하·운동학','공간·위치·방향'),('기하 안전','공간 안전'),
        ('합성','가상 장면'),('유한 최소비용','비교 가능한 후보 중 가장 낮은 점수'),('유한 후보','한정된 후보'),('비용지도','장애물·이동 가능 영역 지도'),
        ('단위검사','코드 기능 검사'),('표본','기록'),('World XY','지도 가로·세로 좌표'),('world 좌표','지도 좌표'),
        ('N1/N2/N3','1·2·3스텝'),('N1','1스텝'),('N2','2스텝'),('N3','3스텝'),('H1','1스텝 조건'),
        ('전역','전체'),('지역','주변'),('운동학','위치·방향의 움직임'),('목표 XY 오차','목표 위치 오차'),
        ('UNKNOWN','미확인 공간'),('ABORT','비행 중단'),('LANDED','착륙 완료'),('CFR','일정한 영상 저장 간격'),('HUD','화면 설명 상자'),
        ('기체 중심여유','기체 중심의 높이 여유'),('원 runner','개별 시험 프로그램'),('runner','시험 프로그램'),('trial','시험'),('seed','난수 시작조건')]
    def easy(text):
        for old,new in easy_terms:text=text.replace(old,new)
        text=re.sub(r'(?<![가-힣])기하(?=[· /]|$)','공간',text)
        for old,new in [('연구을','연구를'),('규칙를','규칙을'),('방향를','방향을'),('건물 표면 모델가','건물 표면 모델이'),('건물 표면 모델 표면','건물 표면'),('기체 중심여유','기체 중심의 높이 여유')]:text=text.replace(old,new)
        return text
    for i,section in enumerate(sections):
        pieces=re.split(r'(<[^>]*>)',section)
        sections[i]=''.join(p if p.startswith('<') or any(s in p for s in ('.py','.json','https://','artifacts/')) else easy(p) for p in pieces)
        sections[i]=sections[i].replace('2026.10.12','2026.10.16').replace('2026.10.13','2026.10.16')
        notes[i]=easy(notes[i]);titles[i]=easy(titles[i])
    sections[5]=sections[5].replace('</main>','<p class="note">95% 처리시간: 측정한 계산의95%가 이 시간 이내에 끝났다. 목표 위치 오차는 지도 가로·세로 거리다. 센서 오류2회는 정상 도착4회와 별도로 평가했다.</p></main>')
    sections[8]=sections[8].replace('<main class="body">','<main class="body"><p class="note"><b>비교 방법 RRT*:</b> 무작위 위치로 경로 후보를 넓히고 연결을 개선하는 탐색 방법이다. 이번 고정 지도에서는 제한된 구현 비교 결과와 재현성을 바탕으로 A*를 선택했다.</p>')
    sections[5]=sections[5].replace('<b>0.483m</b>','<b>약0.483m</b>')
    sections[7]=sections[7].replace(titles[7],'경로는 자동 생성·갱신하며, 검증은 시험한 조건에 한정된다')
    titles[7]='경로는 자동 생성·갱신하며, 검증은 시험한 조건에 한정된다'
    sections[1]=sections[1].replace(titles[1],'발표 흐름과 출발한 의문')
    titles[1]='발표 흐름과 출발한 의문'
    set_body(1,table(['단계','오늘 확인할 내용'],[
        ['01 · 문제정의','고정 경로만으로 새로운 장애물에 대응할 수 있는가?'],
        ['02 · 방법과 설계','A*로 전체 길 찾기 + 직접 구현한 짧은 경로 후보 비교'],
        ['03 · 선택 이유','기존 지도에 맞는 방법 · 2스텝의 예측 범위와 계산 부담'],
        ['04 · 검증','실제 위치 기록 · 도착 오차 · 장애물 겹침 · 센서 오류 대응']])+
        '<div class="statement">핵심 의문: <b>목적지까지 길을 만들고, 비행 중 주변을 보며 다음 위치를 바꿀 수 있는가?</b></div>'+
        '<p>답은 전체 경로 탐색과 반복 경로 선택을 나누는 것이다. 예측한 경로를 조금 실행하고, 새 관측으로 다시 선택한다.</p>'+
        '<p class="note">A*는 기존 알고리즘을 구현해 사용했다. 주변 경로 선택·실행 연결·센서 오류 처리는 이번 조건에 맞게 구현했다. 바람·추력 등 역학은 이번 범위에서 제외한다.</p>')
    notes[1]='오늘은 문제정의, 방법과 설계, 선택 이유, 검증의 순서로 진행하겠습니다. 핵심 의문은 목적지까지 길을 만들고 비행 중 주변을 보며 다음 위치를 바꿀 수 있는가입니다. 기존 알고리즘 A*와 직접 구현한 짧은 경로 후보 비교를 연결했고, 왜 그 구조를 선택했는지와 어디까지 검증했는지를 구분하겠습니다.'
    sections[6]=sections[6].replace('</main>','<p class="note">우측 패널은 RViz나 실행 중 화면이 아니라, 비행 중 수신·저장한 계산 결과를 녹화 후 해당 시점의 영상에 겹친 것이다. 빨간 기둥은 비행 중 추가한 고정 시험 장애물이다.</p></main>')
    notes[6]+=' 우측은 RViz가 아니라 비행 중 수신한 계획과 위치 기록을 녹화 후 합성한 패널입니다. 후보 수와 유효 후보 수는 실제 계산 결과, 재계획 간격은 설정 주기, age는 계획 수신 이후 경과 시간, ms는 계산 소요 시간입니다. 빨간 기둥은 추가한 뒤 고정되어 있습니다.'
    sections[1]=sections[1].replace('A*로 전체 길 찾기 + 직접 구현한 짧은 경로 후보 비교','<span class="accent">A*</span>로 전체 길 찾기 + <span class="accent">직접 구현한</span> 짧은 경로 후보 비교')
    sections[3]=sections[3].replace('<span class="accent">이동 경로는 미리 적어둔 좌표를 복사하지 않고 탐색해서 만든다.</span>','이동 경로는 미리 적어둔 좌표를 복사하지 않고 <span class="accent">탐색해서 만든다.</span>')
    sections[4]=sections[4].replace('좋은 후보의 첫 명령으로 다음 위치를 정한다.','좋은 후보의 <span class="accent">첫 명령</span>으로 다음 위치를 정한다.')
    sections[4]=sections[4].replace('<b>0.5초씩 2구간, 총1초</b>','<b class="accent">0.5초씩 2구간, 총1초</b>')
    for i,section in enumerate(sections):
        section=re.sub(r'id="slide-\d+"',f'id="slide-{i+1}"',section)
        if i:
            section=re.sub(r'data-appendix="\w+"',f'data-appendix="{str(i>=8).lower()}"',section)
            number_html=f'<div class="num appendix-num"><span>부록</span><strong>{i-7}</strong></div>' if i>=8 else f'<div class="num">{i:02d}</div>'
            section=re.sub(r'<div class="num">.*?</div>',number_html,section)
        sections[i]=section
    assert not any(word in ''.join(sections)+''.join(notes) for word in ('교수','피드백','녹취','녹음','설명 위치'))

    extra='''
.body{height:690px}.grid2{margin:14px 0}.box{margin-bottom:12px}.three{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}.flow5{grid-template-columns:repeat(5,1fr)}.four{grid-template-columns:repeat(4,1fr);margin:15px 0}.feedback{text-align:center;padding:15px;font-weight:800;font-size:20px;color:var(--blue)}.plot{width:100%;height:410px;font-family:DeckKorean,sans-serif}.big{display:block;font-size:36px;margin:20px 0}.formula{font-family:DeckKorean,monospace;font-size:22px;font-weight:700;line-height:1.7}.table{font-size:18px}.table td{padding:13px 12px}.table.compact td,.table.compact th{padding:6px 12px;font-size:16px}.note{font-size:15px}.video-grid{grid-template-columns:1.55fr .85fr}.video-grid video{width:100%;height:515px;background:#071a68;object-fit:contain}.clips{display:flex;gap:12px;padding:14px 0}.clips button{padding:12px 18px;border:0;background:var(--blue);color:#fff;font:700 17px DeckKorean;cursor:pointer}.cover-inner{padding-top:160px}.cover-title{font-size:92px}.cover-project{font-size:36px}.nav{bottom:6px;right:8px;align-items:center}.nav button{padding:8px 12px;font:700 13px DeckKorean}.counter{font:700 14px DeckKorean;color:var(--navy);background:#fff;padding:8px 12px;border-radius:5px}.presentation{overflow:hidden}.presentation .deck{padding:0}.presentation .slide{display:none;position:fixed;left:50%;top:50%;transform:translate(-50%,-50%) scale(var(--scale,1));transform-origin:center}.presentation .slide.active{display:block}.presentation .nav{box-shadow:none}#notes{display:none;position:fixed;bottom:60px;left:5vw;width:90vw;background:#fff;border:3px solid var(--navy);padding:20px;font-size:18px;z-index:50;max-height:40vh;overflow:auto}#notes.open{display:block}@page{size:1600px 900px;margin:0}@media print{body{margin:0!important;overflow:visible!important}.presentation .slide{display:block!important;position:relative!important;left:0!important;top:0!important;transform:none!important;margin:0!important;break-after:page}.nav,#notes{display:none!important}.deck{gap:0!important;padding:0!important}}
'''
    scripts='''
const slides=[...document.querySelectorAll('.slide')];let index=0,clipEnd=null;
function fit(){document.documentElement.style.setProperty('--scale',Math.min((innerWidth-28)/1600,(innerHeight-48)/900))}
function update(){slides.forEach((s,i)=>s.classList.toggle('active',i===index));document.getElementById('counter').textContent=index===0?'표지':index<8?`${index} / 7`:`부록 ${index-7} / 5`;document.getElementById('notes').textContent=NOTES[index]}
function go(delta){document.querySelector('video').pause();index=Math.max(0,Math.min(slides.length-1,index+delta));update();if(!document.body.classList.contains('presentation'))slides[index].scrollIntoView({block:'start'})}
function clip(start,end){const video=document.getElementById('flight-demo');clipEnd=end;video.currentTime=start;video.play().catch(()=>{})}
document.getElementById('flight-demo').addEventListener('timeupdate',e=>{if(clipEnd!==null&&e.target.currentTime>=clipEnd){e.target.pause();clipEnd=null}});
function overview(){document.body.classList.toggle('presentation');fit();update()}
function fullscreen(){if(document.fullscreenElement)document.exitFullscreen();else document.documentElement.requestFullscreen().catch(()=>{})}
document.addEventListener('keydown',e=>{if(['VIDEO','INPUT','TEXTAREA','BUTTON'].includes(document.activeElement.tagName))return;let used=true;if(['ArrowRight','ArrowDown','PageDown',' '].includes(e.key))go(1);else if(['ArrowLeft','ArrowUp','PageUp'].includes(e.key))go(-1);else if(e.key==='Home'){index=0;update()}else if(e.key==='End'){index=7;update()}else if(e.key.toLowerCase()==='a'){index=8;update()}else if(e.key.toLowerCase()==='o')overview();else if(e.key.toLowerCase()==='f')fullscreen();else if(e.key.toLowerCase()==='n')document.getElementById('notes').classList.toggle('open');else used=false;if(used)e.preventDefault()});
window.addEventListener('resize',fit);fit();update();
'''
    font=font_css(''.join(sections)+''.join(notes))
    styles=CSS+extra+font+'.cover{background:#15263d;border-color:#15263d}.cover-inner{padding-top:245px}.cover-title{font-size:88px;letter-spacing:-2px}.cover-line{background:#879bb3;width:92px;height:4px}.cover-project{font-size:34px;color:#c6d0dc;font-weight:400}'
    styles+='''
    :root{--key:#245fa6;--blue:#344b65;--green:#344b65;--red:#344b65;--orange:#344b65;--navy:#15263d}
    .slide:not(.cover){border:2px solid #d8dde4;padding:34px 52px 30px}
    .head{padding-left:100px;height:115px}.num{left:0;top:0;width:76px;height:66px;background:none;color:var(--navy);font-size:48px;font-weight:700;line-height:1}
    .num.appendix-num{height:82px;flex-direction:column;gap:4px}.appendix-num span{font-size:18px;font-weight:700}.appendix-num strong{font-size:48px;line-height:1;font-weight:700}
    .title{font-size:38px;line-height:1.22;letter-spacing:-1px;font-weight:700}.sub{color:#697582;font-size:17px;margin-top:10px}
    .box,.box.blue,.box.green,.box.red,.box.gray{background:transparent;border:0;border-top:1px solid #d6dce3;border-radius:0;padding:16px 0}
    .box h3{font-weight:700;font-size:20px}.box p{line-height:1.65}.big{font-size:31px;font-weight:700}
    .statement{background:none;box-shadow:none;border-bottom:1px solid #d6dce3;text-align:left;padding:14px 0;font-size:21px;font-weight:400}
    .accent,.statement .good{color:var(--key);font-weight:700}
    .step{background:none;border:0;border-bottom:1px solid #d6dce3;border-radius:0}.flow{gap:28px}.step:not(:last-child):after{display:block;content:"→";right:-24px;top:36px;font-size:24px;font-weight:400;color:var(--key)}
    .metric{background:none;border-top:1px solid #d6dce3;padding:14px 0}.metric b{font-size:25px;font-weight:700}
    .metric:first-child b{color:var(--key)}
    .table th{background:#f2f4f6;color:#25364a;border-bottom:1px solid #bdc7d2}.table td{border:0;border-bottom:1px solid #e1e5e9}.table tr:nth-child(even) td{background:none}
    .clips button,.nav button{background:#344b65;border-radius:2px;box-shadow:none}.feedback{font-weight:400}.grid2{gap:32px}
    '''
    document=f'<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>서현은 · 경로생성 세미나</title><style>{styles}</style></head><body class="presentation"><div class="deck">'+''.join(sections)+'</div><aside id="notes"></aside><nav class="nav"><span id="counter" class="counter"></span><button onclick="go(-1)">이전</button><button onclick="go(1)">다음</button><button onclick="overview()">전체 보기</button><button onclick="fullscreen()">전체화면</button><button onclick="index=10;update()">부록</button></nav><script>const NOTES='+json.dumps(notes,ensure_ascii=False)+';'+scripts+'</script></body></html>'
    output=HERE/(NAME+'.html');output.write_text(document,encoding='utf-8')
    document=document.replace('onclick="index=10;update()"','onclick="index=8;update()"')
    output.write_text(document,encoding='utf-8')
    notes_text='# 경로생성 세미나 발표 대본\n\n본문8장. 부록5장은 선택 참조용이며 본문 발표에 포함하지 않는다. F:전체화면 / 방향키:이동 / A:부록 / N:대본 / O:전체보기. 각 장은 문제정의와 결론부터 말하고 그림·측정값으로 뒷받침한다. 영상은 필요한 구간만 선택 재생한다. 발표시간은 리허설로 확인한다.\n'
    for i,(title,note) in enumerate(zip(titles,notes),1):notes_text+=f'\n## {i}. {title}\n\n{note}\n'
    (HERE/'speaker_notes_path_planning_20261012.md').write_text(notes_text,encoding='utf-8')
    render_dir=HERE/'render_path_planning_20261012_html';render_dir.mkdir(exist_ok=True)
    for i,section in enumerate(sections,1):
        # The live deck embeds video. Static render pages use its exact poster.
        static=re.sub(r'<video\b.*?</video>',f'<img class="video-poster" src="{preview}" style="width:100%;height:515px;object-fit:contain;background:#071a68">',section,flags=re.S)
        (render_dir/f'slide_{i:02d}.html').write_text(f'<!doctype html><html lang="ko"><head><meta charset="utf-8"><style>{styles}body{{margin:0;background:white}}.deck{{padding:0;gap:0}}</style></head><body><div class="deck">{static}</div></body></html>',encoding='utf-8')
    plot_provenance=dict(plots=PLOT_RECORDS,selected_plan_index=next(i for i,(_,p) in enumerate(flight['plans']) if p is selected),
        selected_plan_record_time=next(t for t,p in flight['plans'] if p is selected),
        selection_rule='first OK velocity_rollout with abs(current_yaw_rate_rps)>0.3 and current_speed_mps>2; illustrative turning case, not a representative statistical claim',
        sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (VIDEO/'delivery_route.json',VIDEO/'flight_samples.json')})
    evidence=dict(presentation_date='2026-10-16',main_slides=8,appendix_slides=5,font_family='Noto Sans KR',font_embedded=True,main_numbering='cover unnumbered, content 01 through 07; appendix 부록1 through 부록5',plot_provenance=plot_provenance,numeric_audit=numeric_audit,pdf_status='conversion_authorized_by_user',template='build_html_deck_compact.py:CSS with calm monochrome overrides',embedded_video=True,embedded_korean_font=True,
        sources=['artifacts/research_planning_20261011/global_final/global_comparison.json','artifacts/research_planning_20261011/final_stack_v3/research_regression.json','artifacts/metropolis_rollout_video_20261012/flight_samples.json','artifacts/metropolis_rollout_video_20261012/metropolis_planning_evidence.mp4'],normal_flights=4,expected_fault_outcomes=2,normal_trials_per_goal=1,titles=titles)
    (HERE/'path_planning_evidence_20261012.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(dict(output=str(output),slides=len(sections),bytes=output.stat().st_size),ensure_ascii=False))

if __name__=='__main__':build()

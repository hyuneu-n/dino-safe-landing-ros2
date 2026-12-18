"""ROS-independent dashboard state, freshness and destination capability checks."""
import copy
from collections import deque
import json
import math
from pathlib import Path
import threading
import time

LIMITS = {'odom': .8, 'mission': 2., 'planning': .8, 'front_depth': .8,
          'down_depth': .8, 'chase': 2., 'landing': 2., 'pca': 2., 'raw': 2., 'candidates': .8,
          'selected_path': .8, 'costmap': .8, 'setpoint': .8, 'landing_status': 2.}


def prior_validation(ledger, world_hash):
    try:
        data = json.loads(Path(ledger).read_text())
        if data['protocol']['frozen_sha256']['worlds/generated/metropolis_seed0.world'] != world_hash:
            return {}
        counts = {}
        for row in data['runs']:
            if row.get('kind') == 'normal' and row.get('expected_outcome_passed') and row.get('strict_passed'):
                counts[row['destination']] = counts.get(row['destination'], 0)+1
        return {key: count for key, count in counts.items() if count >= 3}
    except (OSError, KeyError, TypeError, ValueError):
        return {}


class SharedState:
    def __init__(self, manifest, city=None, validated=None):
        self.lock = threading.RLock()
        self.started = time.time()
        self.mission = 'CONNECTING'
        self.planning = {'status': 'WAITING'}
        self.odom, self.odom_time = None, 0.
        self.motion = {}
        self.motion_history = deque(maxlen=80)
        self.obstacles = []
        self.target = self.selected_destination = None
        self.trajectory = []
        self.images = {'chase': None, 'landing': None, 'pca': None, 'raw': None}
        self.destinations = manifest.get('landing_spots', [])
        self.city = city or {}
        self.validated = validated or {}
        self.samples = {}
        self.route = {}
        self.candidates = []
        self.selected_path = []
        self.costmap = None
        self.setpoint = None
        self.landing_status = {}
        self.landing_evidence = None
        self.flight_events = None
        self.goal_request = None
        self.events=deque(maxlen=200)
        self.event_id=0
        self.last_event_values={}

    def record_event(self,kind,message,phase=None):
        self.event_id+=1
        event=dict(id=self.event_id,time=time.time(),kind=kind,message=str(message),phase=phase)
        self.events.append(event)
        if self.flight_events is not None:self.flight_events.append(event)

    def observe_mission(self,value):
        names={'IDLE':'목적지 대기','WAITING_FOR_DESTINATION':'목적지 대기','TAKEOFF':'이륙 중','CRUISE':'목적지로 비행 중','ARRIVE':'목적지 접근 · 착륙 높이 조정','SCAN':'착륙 가능한 지면 탐색 중','DESCEND':'착륙 중 · 하강','LANDED':'착륙 완료','ABORTED':'비행 중단 · 위치 유지'}
        phase=value.split(' ')[0]
        if phase=='TAKEOFF' and self.flight_events is None:
            self.flight_events=[]
            self.trajectory=[]
            self.target=None
            self.landing_evidence=None
        mode='REPLAN' if ' REPLAN ' in value else 'REOBSERVE' if ' REOBSERVE ' in value else ''
        signature=(phase,'NO_FRESH_GOAL_BOUNDED_TARGET' in value,mode,value if phase=='ABORTED' else '')
        if self.last_event_values.get('mission')!=signature:
            message=names.get(phase,value)
            if mode=='REPLAN':message='추가 장애물 반영 · 전체 우회 경로 재계산 중'
            elif mode=='REOBSERVE':message='이동 경로 없음 · 제자리 재관측 중'
            if 'NO_TRANSLATION_PROGRESS' in value:message+=' — 단기 우회 중 이동 진전 없음'
            elif 'GLOBAL_REPLAN_FAILED' in value:message+=' — 추가 장애물 배치에서 전체 우회 경로 없음'
            if 'NO_FRESH_GOAL_BOUNDED_TARGET' in value:message+=' — 목적지 주변 최신 안전 착륙 후보 없음'
            self.record_event('mission',message,phase)
            self.last_event_values['mission']=signature
        self.mission=value
        self.touch('mission')

    def touch(self, name, stamp=None, valid=True, reason=None, now=None):
        now = time.monotonic() if now is None else now
        previous = self.samples.get(name)
        if stamp is not None:
            if not math.isfinite(stamp) or (previous and previous.get('stamp') is not None and stamp <= previous['stamp']):
                return False  # duplicate/out-of-order frames never refresh their age
        self.samples[name] = dict(received=now, stamp=stamp, valid=valid, reason=reason)
        return True

    def health(self, now=None):
        now = time.monotonic() if now is None else now
        result = {}
        for name, limit in LIMITS.items():
            item = self.samples.get(name)
            if item is None:
                result[name] = dict(state='missing', age_s=None)
            else:
                age = max(0., now-item['received'])
                state = 'stale' if age > limit else 'ok' if item['valid'] else 'invalid'
                result[name] = dict(state=state, age_s=round(age, 3), reason=item['reason'], source_stamp=item['stamp'])
        return result

    def record_odom(self, point, stamp, yaw, now=None):
        now = time.monotonic() if now is None else now
        valid = all(math.isfinite(v) for v in (*point, yaw))
        if not self.touch('odom', stamp, valid=valid, now=now) or not valid:
            return False
        self.odom = list(point)
        self.odom_time = now
        self.motion_history.append((stamp, point[:2]))
        while len(self.motion_history) > 2 and self.motion_history[1][0] < stamp-.3:
            self.motion_history.popleft()
        pairs = list(self.motion_history)
        duration = pairs[-1][0]-pairs[0][0]
        distance = sum(math.hypot(b[1][0]-a[1][0], b[1][1]-a[1][1]) for a,b in zip(pairs, pairs[1:]))
        self.motion = dict(speed_mps=distance/duration if duration > 0 else 0., yaw_rad=yaw,
                           speed_window_s=duration, speed_source='measured_odom_position_deltas')
        if not self.trajectory or sum((point[i]-self.trajectory[-1][i])**2 for i in range(3)) > .25:
            self.trajectory.append(list(point))
            self.trajectory = self.trajectory[-10000:]
        return True

    def destination_status(self, spot, now=None):
        now = time.monotonic() if now is None else now
        if spot['id'] not in self.validated:
            return False, '아직 검증되지 않은 목적지'
        if self.odom is None or now-self.odom_time > .8:
            return False, '현재 위치 수신 대기'
        if self.health(now)['mission']['state'] != 'ok':
            return False, '미션 상태 수신 대기'
        if self.mission.split(' ')[0] not in (('IDLE','WAITING_FOR_DESTINATION','TAKEOFF','CRUISE','LANDED') if self.route.get('ground_only') else ('IDLE','WAITING_FOR_DESTINATION','TAKEOFF','CRUISE')):
            return False, '도착 절차 중에는 변경할 수 없습니다'
        if self.route.get('world_sha256') != self.city.get('world_sha256') or not self.city.get('world_sha256'):
            return False, '지도와 비행 설정 확인 대기'
        if not self.route.get('ground_only') and abs(float(spot.get('z', 0))-float(self.route.get('surface_z_m', -999))) > .01:
            return False, '다른 지면 높이: 해당 목적지 모드로 시작하세요'
        return True, '이전 H2 정상 비행 3회 검증'

    def destination_list(self, now=None):
        with self.lock:
            return [dict(s, enabled=self.destination_status(s, now)[0],
                         availability=self.destination_status(s, now)[1],
                         prior_h2_passes=self.validated.get(s['id'], 0)) for s in self.destinations]

    def set_route(self, value):
        self.route = value
        target = value.get('target_xy', [])
        spot = next((s for s in self.destinations if len(target) == 2 and
                     math.hypot(s['x']-target[0], s['y']-target[1]) < .01), None)
        if not spot and self.route.get('ground_only') and len(target)==2:
            spot=dict(id='custom',label='지도에서 선택한 지상 목적지',x=target[0],y=target[1],z=value.get('surface_z_m',0))
        if spot:
            self.selected_destination = {k: spot[k] for k in ('id', 'label', 'x', 'y', 'z')}
        if self.goal_request and target == self.goal_request.get('target_xy'):
            self.goal_request.update(state='accepted', reason='전체 경로 생성 완료')

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            health = self.health(now)
            # Backward-compatible field, now explicitly requires a current receipt.
            connected = self.odom is not None and now-self.odom_time <= .8 and health['odom']['state'] == 'ok'
            if self.goal_request and self.goal_request['state'] == 'pending' and now-self.goal_request['created'] > 20:
                self.goal_request.update(state='timeout', reason='경로 응답 시간 초과')
            return copy.deepcopy(dict(connected=connected, mission=self.mission, planning=self.planning,
                odom=self.odom, motion=self.motion, target=self.target,
                selected_destination=self.selected_destination, trajectory=self.trajectory[-10000:],
                obstacles=self.obstacles, uptime=time.time()-self.started, health=health,
                route=self.route, candidates=self.candidates, selected_path=self.selected_path,
                costmap=self.costmap, setpoint=self.setpoint, landing_status=self.landing_status,
                landing_evidence=self.landing_evidence, goal_request=self.goal_request, destinations=self.destination_list(now),events=list(self.events),
                sample_wall=time.time(), obstacle_bounds=[-260, -130, 240, 120]))




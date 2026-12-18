"""Ground preview/confirmation transaction; no direct flight or landing command."""
import math
import threading
import time
import uuid
from collections import OrderedDict
from ground_policy import GroundPolicy
from mission_goal import prepare_goal

class GroundService:
    def __init__(self,world,city,shared,policy=None,planner=None):
        self.world=world;self.shared=shared
        self.policy=policy or GroundPolicy.from_world(world,city)
        self.planner=planner or prepare_goal
        self.tokens=OrderedDict();self.guard=threading.Lock()

    def ready(self):
        s=self.shared
        if not s.route.get('ground_only'):raise ValueError('지상 목적지 모드로 시뮬레이터를 시작하세요')
        if s.route.get('world_sha256')!=s.city.get('world_sha256'):raise ValueError('지도와 비행 설정이 일치하지 않습니다')
        if s.odom is None or time.monotonic()-s.odom_time>.8 or s.health()['mission']['state']!='ok':raise ValueError('최신 드론 위치와 미션 상태가 필요합니다')
        if s.mission.split(' ')[0] not in ('IDLE','WAITING_FOR_DESTINATION','TAKEOFF','CRUISE','LANDED'):raise ValueError('현재 비행 단계에서는 목적지를 바꿀 수 없습니다. 중단 상태라면 시연 초기화 후 다시 선택하세요')
        if s.goal_request and s.goal_request['state']=='pending':raise ValueError('이전 목적지 응답을 기다리고 있습니다')

    def signature(self):
        return tuple((o['name'],o['status']) for o in self.shared.obstacles)

    def preview(self,body):
        if not self.guard.acquire(False):raise RuntimeError('다른 경로를 확인하고 있습니다. 잠시 후 다시 선택하세요')
        try:
            with self.shared.lock:
                self.ready();ground=self.policy.resolve(body.get('x'),body.get('y'),extra=self.shared.obstacles)
                start=tuple(self.shared.odom[:2]);signature=self.signature();extra=[dict(o) for o in self.shared.obstacles]
            _,path,status=self.planner(self.world,start,(ground['x'],ground['y']),**({'extra':extra} if extra else {}))
            if path is None:raise ValueError('이 지점까지 이동할 경로가 없습니다: '+str(status.get('status','NO_PATH')))
            token=uuid.uuid4().hex
            with self.shared.lock:
                self.ready()
                if signature!=self.signature():raise ValueError('장애물 배치가 바뀌었습니다. 경로를 다시 확인하세요')
                self.tokens[token]=(ground,time.monotonic()+30,signature)
                while len(self.tokens)>16:self.tokens.popitem(last=False)
            return dict(ok=True,token=token,destination=ground,path=path.tolist(),expires_in=30,
                        note='경로 확인 결과입니다. 실제 착륙지는 하방 관측으로 다시 선정합니다.')
        finally:self.guard.release()

    def confirm(self,body):
        with self.shared.lock:
            self.ready()
            token=body.get('token')
            if not isinstance(token,str):raise ValueError('경로를 먼저 확인하세요')
            item=self.tokens.get(token)
            if item is None or item[1]<time.monotonic():raise ValueError('경로 확인이 만료됐습니다. 목적지를 다시 선택하세요')
            g,_,signature=item
            coords=[body.get('x'),body.get('y')]
            if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in coords) or math.hypot(coords[0]-g.get('requested_xy',[g['x'],g['y']])[0],coords[1]-g.get('requested_xy',[g['x'],g['y']])[1])>1e-6:raise ValueError('확인한 목적지 좌표와 다릅니다')
            if signature!=self.signature():raise ValueError('장애물 배치가 바뀌었습니다. 경로를 다시 확인하세요')
            current=dict(self.policy.validate(g['x'],g['y'],extra=self.shared.obstacles),requested_xy=g.get('requested_xy',coords),offset_m=g.get('offset_m',0))
            del self.tokens[body['token']]
            return dict(current,id='map_'+uuid.uuid4().hex[:8])



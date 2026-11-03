"""Serial H2 campus validation/demo with owned PIDs and external progress heartbeat."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/'artifacts/dashboard_finalization_20261102'


def main():
    ap=argparse.ArgumentParser();ap.add_argument('name');ap.add_argument('--record',action='store_true');ap.add_argument('--verified',type=Path);args=ap.parse_args()
    if Path(args.name).name!=args.name:ap.error('name must be a directory basename')
    out=BASE/args.name
    if out.exists():raise SystemExit('Use a new run name; never overwrite trials')
    for port in (11589,18082):
        with socket.socket() as probe:
            probe.settimeout(.2)
            if probe.connect_ex(('127.0.0.1',port))==0:raise SystemExit(f'Port {port} in use; preserve existing processes')
    if args.record:
        if not args.verified:ap.error('--record requires --verified')
        verified=json.loads(args.verified.read_text())
        if not verified.get('passed'):raise SystemExit('Prior campus validation did not pass')
    out.mkdir(parents=True)
    world=ROOT/'worlds/generated/metropolis_seed0.world'
    world_hash=hashlib.sha256(world.read_bytes()).hexdigest()
    if world_hash!='9039ac7e019b4e0411a4988a18be3ea32a7223df854c09a72aef637f2e115f09':raise SystemExit('Original map hash mismatch')
    paths=['mission_goal.py','mission_controller.py','motion_feedback.py','geometric_rollout_planner.py','local_path_planner.py',
           'geometric_global_planner.py','landing_detector.py','landing_geometry.py','landing_policy.py','landing_surface_policy.py',
           'dashboard/dashboard_server.py','dashboard/telemetry.py','dashboard/city_map.py','dashboard/app.js','dashboard/map.js','dashboard/styles.css','dashboard/index.html','dashboard/fonts/NotoSansKR.ttf',
           'eval/run_metropolis_obstacle.sh','eval/capture_dashboard_browser.py']
    hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}
    protocol=dict(name=args.name,started_wall=time.time(),world_sha256=world_hash,sources_sha256=hashes,
        horizon=2,segment_sec=.5,prediction_sec=1.,arrival_tolerance_m=2.,surface_z_m=12.,
        expected_target_xy=[340,330],scope='One original-city campus run, same start and a spawned static obstacle; no physics/real-aircraft guarantee',
        record=args.record,previous_validation=str(args.verified) if args.verified else None)
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2))
    env=os.environ.copy();env.update(VALIDATION_DESTINATION='campus_delivery',VALIDATION_ARRIVAL_TOLERANCE='2',
        LOCAL_PLANNER_ALGORITHM='velocity_rollout',LOCAL_PLANNER_HORIZON='2',LOCAL_PLANNER_CONFIG_JSON='{}',MOTION_CONFIG_JSON='{}',
        CONTROL_LOG=str(out/'control.jsonl'),DASHBOARD_WAIT_FOR_DESTINATION='1',ENABLE_INTRUDER_DEMO='0')
    browser_env=env.copy();browser_env['PYTHONPATH']=str(Path.home()/'.cache/safe_landing_browser_deps')+(':'+env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    children=[];codes={};logs=[]
    def interrupted(signum, frame):
        (out/'interruption.json').write_text(json.dumps(dict(signal=signum,wall=time.time(),status='interrupted_no_success_claim'),indent=2))
        raise InterruptedError('External termination signal '+str(signum))
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGINT, interrupted)
    def heartbeat(stage):
        data=dict(updated=datetime.datetime.now().isoformat(),stage=stage,run=args.name,
            pids=[dict(pid=p.pid,role=role,returncode=p.poll()) for role,p in children],logs=[str(p) for p in logs])
        (BASE/'progress.json').write_text(json.dumps(data,indent=2))
        (BASE/'progress.md').write_text('# 대시보드 최종 마무리\n\n갱신: '+data['updated']+'\n\n- 완료: 기준선52·신규회귀/API·합성브라우저 검사, 실제 지도/경로/센서 UI 구현\n- 진행: '+stage+'\n- 회차: '+args.name+'\n- 다음: 전체 기하/메시/제어 감사 → 실제 녹화·PNG·문서\n\n현재 PID/로그:\n'+ '\n'.join(f'- {role}: PID {p.pid}, exit {p.poll()}' for role,p in children)+'\n'+ '\n'.join('- '+str(p) for p in logs)+'\n\n이전 실패 로그는 보존. 성공 판정은 validation_summary.json 확인.\n')
    def run_with_heartbeat(command, label, **kwargs):
        process = subprocess.Popen(command, **kwargs)
        children.append((label, process))
        while process.poll() is None:
            heartbeat(label+' 실행 중')
            time.sleep(5)
        return process.returncode
    try:
        log=out/'runner.log';logs.append(log)
        with log.open('w') as f:
            p=subprocess.Popen(['bash','eval/run_metropolis_obstacle.sh',str(out)],cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(('flight_runner',p))
        log=out/'browser_capture.log';logs.append(log)
        cmd=[sys.executable,'eval/capture_dashboard_browser.py',str(out),'--select-campus']+(['--record'] if args.record else [])
        with log.open('w') as f:
            cap=subprocess.Popen(cmd,cwd=ROOT,env=browser_env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(('live_browser',cap));heartbeat('학교 H2 종단 비행·실시간 브라우저 자료 수집')
        start=time.monotonic()
        while p.poll() is None or cap.poll() is None:
            if time.monotonic()-start>480:raise TimeoutError('owned run deadline 480s')
            heartbeat('학교 H2 비행/실시간 화면 수집 및 기존 감사 실행')
            time.sleep(5)
        codes.update(flight_runner=p.returncode,live_browser=cap.returncode)
        for name,script in [('mesh','audit_mesh_flight.py'),('motion','audit_motion_continuity.py'),('control','audit_control_feedback.py')]:
            heartbeat(name+' 감사')
            with (out/(name+'_audit.log')).open('w') as f:
                codes[name]=run_with_heartbeat([sys.executable,'eval/'+script,str(out)],name+'_audit',cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
        if args.record and (out/'live_browser_report.json').exists():
            video=json.loads((out/'live_browser_report.json').read_text()).get('native_video')
            if video:
                heartbeat('실제 브라우저 녹화 인코딩/디코딩 검사')
                target=out/'campus_live_dashboard.mp4'
                with (out/'video_encode.log').open('w') as f:
                    codes['video_encode']=run_with_heartbeat(['ffmpeg','-y','-i',video,'-c:v','libx264','-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(target)],'video_encode',stdout=f,stderr=subprocess.STDOUT)
                with (out/'video_probe.json').open('w') as f:
                    codes['video_probe']=run_with_heartbeat(['ffprobe','-v','error','-show_entries','format=duration,size:stream=width,height,r_frame_rate','-of','json',str(target)],'video_probe',stdout=f)
                with (out/'video_decode.log').open('w') as f:
                    codes['video_decode']=run_with_heartbeat(['ffmpeg','-v','error','-i',str(target),'-f','null','-'],'video_decode',stdout=f,stderr=subprocess.STDOUT)
        current={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}
        check=json.loads((out/'flight_check.json').read_text()) if (out/'flight_check.json').exists() else {}
        full=json.loads((out/'full_flight_audit.json').read_text()) if (out/'full_flight_audit.json').exists() else {}
        geometry=full.get('collision_free') is True and (full.get('minimum_surface_clearance_m') or 0)>.5
        passed=bool(codes and all(v==0 for v in codes.values()) and check.get('passed') and geometry and current==hashes and hashlib.sha256(world.read_bytes()).hexdigest()==world_hash)
        result=dict(passed=passed,exit_codes=codes,sources_unchanged=current==hashes,map_unchanged=hashlib.sha256(world.read_bytes()).hexdigest()==world_hash,
                    expected_target_xy=[340,330],geometry=full,flight_check=check)
        (out/'validation_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        heartbeat('완료: 합격' if passed else '실패: 로그/validation_summary.json 보존')
        print(json.dumps(dict(run=args.name,passed=passed,exit_codes=codes)))
        return 0 if passed else 1
    finally:
        for role,p in reversed(children):
            if p.poll() is None:
                # Only these newly owned process groups. Never broad kill existing sessions.
                os.killpg(p.pid,signal.SIGTERM)
                try:p.wait(timeout=15)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()

if __name__=='__main__':raise SystemExit(main())

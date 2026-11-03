#!/usr/bin/env python3
"""Summarize observed evidence, never infer global safety/optimality."""
import argparse
import json
from pathlib import Path
import statistics
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


def main():
    ap=argparse.ArgumentParser();ap.add_argument('directory',type=Path);args=ap.parse_args()
    out=args.directory
    sweep=json.loads((out/'parameter_sweep.json').read_text())
    holdout=json.loads((out/'parameter_holdout.json').read_text())
    matrix=json.loads((out/'city_matrix.json').read_text())
    # Recompute derived margins from preserved raw outputs after interruption.
    from eval.run_city_parameter_validation import summarize
    specs=json.loads((out/'protocol.json').read_text())['specs']
    matrix['runs']=[summarize(out/row['label'],next(s for s in specs if s['label']==row['label']),
                              row['exit_code'],row['mesh_audit_exit_code']) for row in matrix['runs']]
    (out/'city_matrix.json').write_text(json.dumps(matrix,indent=2))
    groups=[]
    for name in ('base','radius08','grid025'):
        rows=[r for r in matrix['runs'] if r['configuration']==name and r['destination']=='mcdonalds_delivery']
        complete=[r for r in rows if 'elapsed_sec' in r]
        groups.append(dict(name=name,trials=len(rows),strict_passes=sum(r['strict_passed'] for r in rows),
                           median_elapsed_sec=statistics.median(r['elapsed_sec'] for r in complete) if complete else None,
                           worst_goal_distance_m=max((r['goal_distance_m'] for r in complete),default=None),
                           minimum_primitive_surface_clearance_m=min((r['minimum_horizontal_surface_clearance_m'] for r in complete),default=None),
                           median_of_run_plan_medians_ms=statistics.median(r['plan_ms_median'] for r in complete if 'plan_ms_median' in r) if complete else None,
                           worst_run_plan_p95_ms=max((r['plan_ms_p95'] for r in complete if 'plan_ms_p95' in r),default=None)))
    paired=[]
    for name in ('radius08','grid025'):
        for ahead in (18,22,26):
            baseline=next((r for r in matrix['runs'] if r['label']==f'base_a{ahead}'),None)
            row=next((r for r in matrix['runs'] if r['label']==f'{name}_a{ahead}'),None)
            if baseline and row and 'elapsed_sec' in row:
                paired.append(dict(configuration=name,ahead=ahead,both_strict_passed=baseline['strict_passed'] and row['strict_passed'],
                                   elapsed_difference_sec=row['elapsed_sec']-baseline['elapsed_sec'],
                                   clearance_difference_m=row['minimum_horizontal_surface_clearance_m']-baseline['minimum_horizontal_surface_clearance_m']))
    result=dict(city_completed=matrix['completed'],city_planned=matrix['planned'],
                city_strict_passes=sum(r['strict_passed'] for r in matrix['runs']),
                parameter_groups=groups,paired_comparisons=paired,
                synthetic_normal_trial_count=len(sweep['records'])+len(holdout['records']),
                synthetic_normal_unsafe_selections=sum(r['unsafe_selected'] for r in sweep['records']+holdout['records']),
                synthetic_normal_selected_count=sum(r['status']=='OK' for r in sweep['records']+holdout['records']),
                synthetic_normal_no_path_count=sum(r['status']=='NO_PATH' for r in sweep['records']+holdout['records']),
                adversarial_trial_count=len(sweep['adversarial']),
                adversarial_unsafe_selections=sum(r['unsafe_selected'] for r in sweep['adversarial']),
                safety_verdict='NOT validated for sensor failures; explicit counterexamples remain.',
                optimality_verdict='Only minimum of enumerated candidates verified; bounded one-factor and 3-config city comparisons do not establish joint/global optimum.',
                interrupted_runs=['base_a26_interrupted_01'],
                limitations=['Designed finite cases are not an IID population sample; success proportions are descriptive, not a general safety probability.',
                             'Synthetic scenes assume radial-range depth; actual sensor optical-z/range convention and extrinsic/time calibration remain unverified. Synthetic and real sensor evidence are separate.',
                             'All routes share the original feeder waypoints; extra destinations extend the final leg, not independently planned global routes.',
                             'Kinematic Gazebo position commands, no dynamics/physical touchdown validation.',
                             'Mesh surface audit is conservative sampled envelope vs triangle surfaces, not initial solid containment.'])
    result['overall_validation_passed']=bool(matrix['completed']==matrix['planned'] and
        result['city_strict_passes']==matrix['completed'] and result['adversarial_unsafe_selections']==0)
    (out/'validation_summary.json').write_text(json.dumps(result,indent=2))
    lines=['# 경로생성 안전성·설정 비교 원자료 요약','',
           f"도시 strict 통과: {result['city_strict_passes']}/{result['city_completed']} (예정 {result['city_planned']})",'',
           '| 시험 | 통과 | 도착 오차(m) | box/cylinder 최소 표면 거리(m) | mesh 겹침 표본 | 시간(s) | 계획 p95(ms) |',
           '|---|---|---:|---:|---:|---:|---:|']
    def fmt(row,key):
        value=row.get(key)
        return '미측정' if value is None else f'{value:.3f}'
    for row in matrix['runs']:
        lines.append(f"| {row['label']} | {row['strict_passed']} | {fmt(row,'goal_distance_m')} | {fmt(row,'minimum_horizontal_surface_clearance_m')} | {row.get('mesh_overlap_samples','미측정')} | {fmt(row,'elapsed_sec')} | {fmt(row,'plan_ms_p95')} |")
    lines.extend(['',f"정상 합성 관측: {result['synthetic_normal_trial_count']}개 선택 시험, unsafe {result['synthetic_normal_unsafe_selections']}개. 정지/경로 없음도 별도 원자료에 기록.",
                  f"기본 설정 adversarial: {result['adversarial_trial_count']}개 중 unsafe {result['adversarial_unsafe_selections']}개. 안전성 전체 통과가 아님.",'',
                  '19개 설정의 단일 인자 sweep과 3개 설정의 도시 비교다. 전역 최적성/전 도시 안전성/실기체 비행 증명이 아니다.','',
                  '중단: `base_a26_interrupted_01`, 완료 결과가 없으므로 성공·실패 분모에서 제외하고 별도 보존.'])
    (out/'validation_summary.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()

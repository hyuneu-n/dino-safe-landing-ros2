#!/usr/bin/env python3
"""Combine flight/check and altitude audit without modifying original evidence."""
import argparse
import json
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('directory', type=Path)
args = parser.parse_args()
flight = json.loads((args.directory/'flight_check.json').read_text())
audit = json.loads((args.directory/'full_flight_audit.json').read_text())
result = {
    'overall_passed': bool(flight.get('passed') and audit.get('collision_free')),
    'world': flight.get('world'), 'goal': flight.get('goal'),
    'elapsed_sec': flight['elapsed_sec'], 'final_position': flight['final_position'],
    'goal_distance_m': flight['goal_distance_m'],
    'trajectory_collision_samples': audit['collision_samples'],
    'trajectory_sample_count': audit['sample_count'],
    'minimum_horizontal_surface_clearance_m': audit['minimum_surface_clearance_m'],
    'geometry_scope': audit['limitation'],
    'source_files': ['flight_check.json','full_flight_audit.json'],
}
(args.directory/'run_result.json').write_text(json.dumps(result,indent=2))
print(f"overall_passed={result['overall_passed']}: {args.directory}")

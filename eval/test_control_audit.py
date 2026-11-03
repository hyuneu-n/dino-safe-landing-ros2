"""Audit classification tests, not simulator evidence."""
import json

from eval.audit_control_feedback import summarize


def test_oversampled_pose_is_not_long_hesitation(tmp_path):
    data = dict(positions=[[0., 0., 0., 22.], [.02, 0., 0., 22.], [.04, .2, 0., 22.]],
                orientations=[[0., 0., 'CRUISE'], [.02, 0., 'CRUISE'], [.04, 0., 'CRUISE']], plans=[])
    (tmp_path/'flight_samples.json').write_text(json.dumps(data))
    result = summarize(tmp_path)
    assert result['stationary_events_ge_150ms'] == []
    assert result['cruise_low_translation_wall_s'] == .02


def test_long_hold_keeps_reason_instead_of_claiming_planner_failure(tmp_path):
    data = dict(positions=[[0., 0., 0., 22.], [.2, 0., 0., 22.], [.22, .1, 0., 22.]],
                orientations=[[0., 0., 'CRUISE STOP — NO_SENSOR'],
                              [.2, 0., 'CRUISE STOP — NO_SENSOR'], [.22, 0., 'CRUISE']], plans=[])
    (tmp_path/'flight_samples.json').write_text(json.dumps(data))
    event, = summarize(tmp_path)['stationary_events_ge_150ms']
    assert event['duration_s'] == .2
    assert event['reasons'] == ['CRUISE STOP — NO_SENSOR']

"""Measured-pose timing and command feedback tests, without ROS transport."""
import ast
import math
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from geometric_rollout_planner import MotionConfig, motion_step, rollout, rollout_batch
from motion_feedback import PoseFeedback


def test_feedback_requires_new_finite_observation():
    f = PoseFeedback()
    assert f.consume(10., 1/30) == (None, 'STALE_ODOM')
    assert f.observe(1., (0., 0., 7., 0.), 10.)
    assert f.consume(10., 1/30) == (1/30, 'READY')
    assert f.consume(10.01, 1/30) == (None, 'WAIT_ODOM')
    assert not f.observe(1., (5., 0., 7., 0.), 10.02)
    assert not f.observe(2., (math.nan, 0., 7., 0.), 10.02)
    assert f.pose == (0., 0., 7., 0.)


def test_feedback_measured_dt_gap_cap_and_timeout():
    f = PoseFeedback()
    f.observe(1., (0., 0., 7., 0.), 10.)
    f.consume(10., 1/30)
    f.observe(1.04, (0., 0., 7., 0.), 10.04)
    assert f.consume(10.04, 1/30)[0] == pytest.approx(.04)
    f.observe(2., (0., 0., 7., 0.), 10.1)
    assert f.consume(10.1, 1/30)[0] == .1
    assert f.consume(11., 1/30) == (None, 'STALE_ODOM')


@pytest.mark.parametrize('dt', [0., -1., math.nan, math.inf])
def test_bad_dt_rejected(dt):
    with pytest.raises(ValueError):
        motion_step(np.zeros(5), 8., 0., dt)


@pytest.mark.parametrize('segment,horizon', [(.5, 2), (1., 2), (1.5, 2), (1., 1), (1/3, 3)])
def test_variable_segments_match_scalar_batch(segment, horizon):
    cfg = MotionConfig(segment_sec=segment)
    yaw = (30.,) * horizon
    scalar, _, _ = rollout((0., 0., .2, 4., .1), 8., yaw, cfg)
    batch = rollout_batch((0., 0., .2, 4., .1), np.array([(8., *yaw)]), horizon, cfg)
    np.testing.assert_allclose(scalar, batch[0], atol=1e-12)
    assert len(scalar) == round(segment/cfg.sample_sec)*horizon+1


@pytest.mark.parametrize('kwargs', [dict(segment_sec=0), dict(sample_sec=-1),
    dict(speed_targets=(9.,)), dict(yaw_targets=(70.,)), dict(weight_heading=-1)])
def test_bad_motion_configuration(kwargs):
    with pytest.raises(ValueError):
        MotionConfig(**kwargs)


def extracted_method(name, **globals_):
    path = Path(__file__).resolve().parents[1] / 'mission_controller.py'
    cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef))
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), globals_)
    return globals_[name]


def test_odom_updates_measured_pose_not_command_target():
    obj = SimpleNamespace(feedback=PoseFeedback(), odom_history=[], log_control=Mock())
    pose = SimpleNamespace(position=SimpleNamespace(x=3., y=4., z=7.),
                           orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
                          pose=SimpleNamespace(pose=pose))
    callback = MethodType(extracted_method('on_odom', math=math,
                          time=SimpleNamespace(monotonic=lambda:10.)), obj)
    callback(msg)
    assert obj.pos == [3., 4., 7.]
    assert obj.heading == 0.
    assert len(obj.odom_history) == 1
    callback(msg)
    assert len(obj.odom_history) == 1


def test_service_failure_aborts_and_stops_commands():
    obj = SimpleNamespace(log_control=Mock(), say=Mock(), state='CRUISE',
                          command_speed=8., command_yaw_rate=.5)
    response = SimpleNamespace(success=False, status_message='missing entity')
    callback = MethodType(extracted_method('on_pose_response'), obj)
    callback(SimpleNamespace(result=lambda:response), 1)
    assert obj.state == 'ABORTED'
    assert obj.command_speed == obj.command_yaw_rate == 0.


def test_gazebo_set_entity_success_response_has_no_status_message():
    obj = SimpleNamespace(log_control=Mock(), say=Mock(), state='CRUISE')
    callback = MethodType(extracted_method('on_pose_response'), obj)
    callback(SimpleNamespace(result=lambda:SimpleNamespace(success=True)), 1)
    assert obj.state == 'CRUISE'
    obj.say.assert_not_called()


def control_gate(now):
    obj = SimpleNamespace(feedback=PoseFeedback(), pose_future=None, control_started=0.,
                          state='TAKEOFF', log_control=Mock(), say=Mock(), tick=Mock(),
                          command_sequence=0, set_pose=Mock(), pos=[0.,0.,7.], heading=0.)
    callback = MethodType(extracted_method('control_tick', RATE_HZ=30.,
                          time=SimpleNamespace(monotonic=lambda:now)), obj)
    return obj, callback


def test_initial_dds_discovery_waits_without_sending_motion():
    obj, callback = control_gate(1.5)
    callback()
    assert obj.state == 'TAKEOFF'
    obj.tick.assert_not_called()


def test_missing_initial_odom_eventually_aborts():
    obj, callback = control_gate(5.1)
    callback()
    assert obj.state == 'ABORTED'
    obj.tick.assert_not_called()


def test_stale_odom_after_discovery_has_short_timeout():
    obj, callback = control_gate(1.5)
    obj.feedback.observe(.1, (0., 0., 7., 0.), .1)
    callback()
    assert obj.state == 'ABORTED'
    obj.tick.assert_not_called()


def test_pending_service_does_not_consume_measurement():
    obj, callback = control_gate(.5)
    obj.feedback.observe(.2, (0., 0., 7., 0.), .2)
    obj.pose_future = SimpleNamespace(done=lambda:False)
    obj.pose_submitted = .2
    obj.command_sequence = 2
    callback()
    assert obj.feedback.consumed_stamp is None
    obj.tick.assert_not_called()


def test_first_service_warmup_does_not_move_or_enter_state_machine():
    obj, callback = control_gate(.2)
    obj.feedback.observe(.1, (0., 0., 7., 0.), .1)
    callback()
    obj.set_pose.assert_called_once_with(0., 0., 7., yaw=0.)
    obj.tick.assert_not_called()


def test_first_service_can_wait_for_initial_discovery_but_runtime_cannot():
    for sequence, expected in [(1, 'TAKEOFF'), (2, 'ABORTED')]:
        obj, callback = control_gate(1.2)
        obj.pose_future = SimpleNamespace(done=lambda:False)
        obj.pose_submitted = .1
        obj.command_sequence = sequence
        callback()
        assert obj.state == expected
        obj.tick.assert_not_called()


def test_initial_service_also_has_finite_timeout():
    obj, callback = control_gate(5.2)
    obj.pose_future = SimpleNamespace(done=lambda:False)
    obj.pose_submitted = .1
    obj.command_sequence = 1
    callback()
    assert obj.state == 'ABORTED'


def message():
    vector = lambda: SimpleNamespace(x=0., y=0., z=0., w=1.)
    return SimpleNamespace(header=SimpleNamespace(), state=SimpleNamespace(
        pose=SimpleNamespace(position=vector(), orientation=vector())),
        pose=SimpleNamespace(position=vector(), orientation=vector()),
        transform=SimpleNamespace(translation=vector(), rotation=vector()))


def test_set_pose_keeps_measured_state_and_publishes_command_separately():
    obj = SimpleNamespace(heading=0., state='CRUISE', pos=[1., 2., 22.],
        pose_future=None, command_sequence=0, control_dt=.04, feedback=PoseFeedback(),
        log_control=Mock(), cli=Mock(), pub_sp=Mock(), tf_br=Mock(),
        on_pose_response=Mock(), say=Mock())
    obj.get_clock = lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:None))
    obj.cli.call_async.return_value = SimpleNamespace(done=lambda:False, add_done_callback=Mock())
    callback = MethodType(extracted_method('set_pose', math=math,
        time=SimpleNamespace(monotonic=lambda:10.), DRONE_NAME='delivery_drone',
        SetEntityState=SimpleNamespace(Request=message), PoseStamped=message,
        TransformStamped=message), obj)
    callback(1.2, 2.3, 22., yaw=.1)
    assert obj.pos == [1., 2., 22.]
    sent = obj.pub_sp.publish.call_args.args[0]
    assert (sent.pose.position.x, sent.pose.position.y) == (1.2, 2.3)
    assert obj.last_command_pose == [1.2, 2.3, 22., .1]
    assert obj.cli.call_async.call_count == 1
    callback(2., 3., 22., yaw=.2)
    assert obj.cli.call_async.call_count == 1
    obj.pose_future = None
    callback(math.nan, 2., 22.)
    assert obj.state == 'ABORTED'
    assert obj.cli.call_async.call_count == 1

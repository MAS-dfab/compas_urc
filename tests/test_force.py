import time

import pytest
from compas.geometry import Frame

import compas_urc as urc
from compas_urc import driver
from fake_robot import FakeRobot


def connect(robot):
    ur = urc.URClient('127.0.0.1', rtde_port=robot.rtde_port, script_port=robot.script_port)
    ur.connect()
    return ur


def test_get_force_immediate_and_in_sequence():
    robot = FakeRobot()
    ur = connect(robot)
    with robot.lock:
        robot.outputs['actual_TCP_force'] = [1.0, 2.0, -15.0, 0.1, 0.2, 0.3]
    time.sleep(0.05)  # one RTDE cycle
    assert ur.send(urc.GetForce(immediate=True)).result(1) == [1.0, 2.0, -15.0, 0.1, 0.2, 0.3]
    assert ur.send_and_wait(urc.GetForce(), timeout=2) == [1.0, 2.0, -15.0, 0.1, 0.2, 0.3]
    ur.close()


def test_zero_force_sensor():
    robot = FakeRobot()
    ur = connect(robot)
    with robot.lock:
        robot.outputs['actual_TCP_force'] = [0.0, 0.0, -20.0, 0.0, 0.0, 0.0]
    ur.send_and_wait(urc.ZeroForceSensor(), timeout=2)
    assert ur.send_and_wait(urc.GetForce(), timeout=2) == [0.0] * 6
    ur.close()


def test_force_mode_parameters_and_order():
    robot = FakeRobot()
    ur = connect(robot)
    ur.send(urc.ForceMode(Frame([100, 200, 300], [1, 0, 0], [0, 1, 0]), 'z', -10.0, 20.0))
    ur.send(urc.WaitTime(0.0))
    ur.send_and_wait(urc.GetJoints(), timeout=2)
    assert robot.force_mode is not None
    pose, axis, force, speed = robot.force_mode
    assert pose[:3] == pytest.approx([0.1, 0.2, 0.3])  # mm -> m
    assert (axis, force, speed) == (2, -10.0, pytest.approx(0.02))  # mm/s -> m/s
    ur.send_and_wait(urc.EndForceMode(), timeout=2)
    assert robot.force_mode is None
    codes = [code for code, _ in robot.executed_log]
    assert codes.index(driver.CODE_FORCE_MODE) < codes.index(driver.CODE_WAIT_TIME) < codes.index(driver.CODE_END_FORCE_MODE)
    ur.close()


def test_force_mode_checks_arguments():
    with pytest.raises(ValueError):
        urc.ForceMode(Frame.worldXY(), 'rx', -10.0, 20.0)
    with pytest.raises(ValueError):
        urc.ForceMode(Frame.worldXY(), 'z', -10.0, 0.0)


def test_driver_script_has_force_codes():
    script = driver.generate_driver_script(24, 4, 50)
    assert 'force_mode(pose_at(i), selection, wrench, 2, limits)' in script
    assert 'end_force_mode()' in script
    assert 'zero_ftsensor()' in script
    assert 'write_result(get_tcp_force())' in script

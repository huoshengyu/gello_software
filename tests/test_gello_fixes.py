from unittest.mock import MagicMock

import numpy as np
import pytest

from gello.dynamixel.driver import DynamixelDriver, FakeDynamixelDriver
from gello.robots.onrobot_gripper_tcp import OnRobotGripper


def test_fake_dynamixel_driver_set_joints_and_scalar_torque():
    drv = FakeDynamixelDriver([1, 2, 3])
    with pytest.raises(RuntimeError):
        drv.set_joints([0.1, 0.2, 0.3])
    drv.set_torque_mode(True)
    drv.set_joints([0.1, -0.2, 0.3])
    assert np.allclose(drv.get_joints(), [0.1, -0.2, 0.3])


def test_dynamixel_driver_fake_fallback_set_joints():
    drv = DynamixelDriver([1, 2], port="/nonexistent_port", use_fake_fallback=True)
    assert drv._is_fake
    drv.set_torque_mode(True)
    drv.set_joints([0.5, -0.5])
    assert np.allclose(drv.get_joints(), [0.5, -0.5])


def test_onrobot_gripper_tcp_rg2ft_get_var_calibrate_and_restart():
    gripper = OnRobotGripper()
    fake_client = MagicMock()

    def make_resp(val, error=False):
        resp = MagicMock()
        resp.isError.return_value = error
        resp.registers = [val]
        return resp

    busy_seq = iter([1, 0, 1, 0, 1, 0])
    width_seq = iter([420, 5, 995, 250])

    def fake_read(address, count=1, **kwargs):
        if address == OnRobotGripper.REG["Busy"]:
            return make_resp(next(busy_seq, 0))
        if address == OnRobotGripper.REG["GripDetected"]:
            return make_resp(0)
        if address == OnRobotGripper.REG["ActualWidth"]:
            return make_resp(next(width_seq, 250))
        return make_resp(0)

    fake_client.read_holding_registers.side_effect = fake_read
    fake_client.write_register.return_value = make_resp(0)
    fake_client.write_registers.return_value = make_resp(0)

    gripper.client = fake_client
    gripper.auto_calibrate(log=False)
    assert gripper.get_closed_position() == 5
    assert gripper.get_open_position() == 995
    assert gripper._get_var("ActualWidth") == 250

    gripper.restartPowerCycle()
    fake_client.write_registers.assert_called_once()
    assert fake_client.write_registers.call_args.kwargs["values"] == [2]

#!/usr/bin/env python3
"""Module to control OnRobot's RG2-FT smart gripper over Modbus TCP.

Adapted from:
https://github.com/ian-chuang/OnRobot-RG2FT-ROS/tree/4d13e98dfa870c6a670f24120ff6c3998229c2b6
https://github.com/fraunhoferhhi/Ros2-OnRobot-RG2-FT/blob/main/onrobot_rg_control/modbusTcp/comModbusTcp.py
https://github.com/tonydle/OnRobot_ROS2_Driver/blob/main/include/onrobot_driver/RG.hpp

Complete OnRobot RG2-FT Modbus TCP/RTU Register Map Reference (Unit/Device ID 65, Compute Box 63):
Writable Holding Registers (FC 03/06/16/23):
  - 0x0000 (0)   : SetZero (uint16, 0=normal, 1=tare left/right FT sensors & reset)
  - 0x0002 (2)   : TargetForce (uint16, 1/10 N, range 0..400 => 0.0..40.0 N)
  - 0x0003 (3)   : TargetWidth (uint16, 1/10 mm, range 0..1000 => 0.0..100.0 mm)
  - 0x0004 (4)   : Control (uint16, 1=Grip, 8=Stop, 16=GripWithOffset)
  - 0x0005 (5)   : ProximityOffsetL (int16/uint16, 1/10 mm, custom proximity offset left)
  - 0x0006 (6)   : ProximityOffsetR (int16/uint16, 1/10 mm, custom proximity offset right)

Read-Only Sensor & Status Registers (Input/Holding block 0x0101..0x011B):
  - 0x0101 (257) : StatusL (uint16, left finger/sensor status flags; 0 = OK)
  - 0x0103 (259) : FxL (int16, 1/10 N)    | 0x0104 (260) : FyL | 0x0105 (261) : FzL
  - 0x0106 (262) : TxL (int16, 1/100 Nm)  | 0x0107 (263) : TyL | 0x0108 (264) : TzL
  - 0x010A (266) : StatusR (uint16, right finger/sensor status flags; 0 = OK)
  - 0x010C (268) : FxR (int16, 1/10 N)    | 0x010D (269) : FyR | 0x010E (270) : FzR
  - 0x010F (271) : TxR (int16, 1/100 Nm)  | 0x0110 (272) : TyR | 0x0111 (273) : TzR
  - 0x0112 (274) : ProximityStatusL (uint16; 0 = OK) | 0x0113 (275) : ProximityValueL (uint16, 1/10 mm)
  - 0x0115 (277) : ProximityStatusR (uint16; 0 = OK) | 0x0116 (278) : ProximityValueR (uint16, 1/10 mm)
  - 0x0118 (280) : ActualWidth (uint16, 1/10 mm between inner aluminum fingers, range 0..1000)
  - 0x0119 (281) : Busy (uint16, 1 = gripper moving, 0 = idle)
  - 0x011A (282) : GripDetected (uint16, 1 = object/force detected, 0 = none)
  - 0x011B (283) : IsZero (uint16, 1 = FT zero routine active/completed, 0 = inactive)

Note: Standard non-FT OnRobot RG2/RG6 models use a different register map (TargetForce=0,
TargetWidth=1, Control=2, ActualWidthWithOffset=267; see submodules/onrobot_driver/src/RG.cpp).
"""

import inspect
import sys
import threading
import time
import struct
from enum import Enum
from typing import OrderedDict, Tuple, Union

try:
    from pymodbus.client import ModbusTcpClient as ModbusClient
except ImportError:
    try:
        from pymodbus.client import ModbusTCPClient as ModbusClient
    except ImportError:
        from pymodbus.client.sync import ModbusTcpClient as ModbusClient


class OnRobotGripper:
    """communication sends commands and receives the status of RG gripper.

    Attributes:
        client (pymodbus.client.sync.ModbusClient):
            instance of ModbusClient to establish modbus connection
        lock (threading.Lock):
            instance of the threading.Lock to achieve exclusive control

        connectToDevice: Connects to the client device (gripper).
        disconnectFromDevice: Closes connection.
        sendCommand: Sends a command to the Gripper.
        getStatus: Sends a request to read and returns the gripper status.
    """

    # Registers
    DEVICE_ID = 65
    REG = {
        "SetZero": 0,
        "TargetForce": 2,
        "TargetWidth": 3,
        "Control": 4,
        "ProximityOffsetL": 5,
        "ProximityOffsetR": 6,
        "StatusL": 257,
        "FxL": 259,
        "FyL": 260,
        "FzL": 261,
        "TxL": 262,
        "TyL": 263,
        "TzL": 264,
        "StatusR": 266,
        "FxR": 268,
        "FyR": 269,
        "FzR": 270,
        "TxR": 271,
        "TyR": 272,
        "TzR": 273,
        "ProximityStatusL": 274,
        "ProximityValueL": 275,
        "ProximityStatusR": 277,
        "ProximityValueR": 278,
        "ActualWidth": 280,
        "Busy": 281,
        "GripDetected": 282,
        "IsZero": 283,
    }

    # Command values
    CMD = {
        "Grip": 1,
        "Stop": 8,
        "GripWithOffset": 16,
    }

    def __init__(self):
        self.client = None
        self.lock = threading.Lock()
        self._min_position = 0
        self._max_position = 1000
        self._min_speed = 0  # No speed control
        self._max_speed = 0  # No speed control
        self._min_force = 0
        self._max_force = 400

    def _modbus_unit_kwarg(self, fn, unit_id: int = None) -> dict:
        target_id = self.DEVICE_ID if unit_id is None else int(unit_id)
        params = inspect.signature(fn).parameters
        if "device_id" in params:
            return {"device_id": target_id}
        if "slave" in params:
            return {"slave": target_id}
        return {"unit": target_id}

    def connect(
        self, hostname: str, port: Union[int, str], socket_timeout: float = 10.0
    ) -> bool:
        """Connects to the client device (gripper).

        Args:
            hostname (str): IP address (e.g. '192.168.1.1')
            port (int | str): port number (e.g. 502)
        """
        self.client = ModbusClient(
            hostname,
            port=int(port),
            timeout=socket_timeout,
        )
        connected = bool(self.client.connect())
        if not connected:
            print("Unable to connect to {}:{}".format(hostname, port))
        return connected

    def disconnect(self) -> None:
        """Closes connection."""
        if self.client is not None:
            self.client.close()
            self.client = None

    def _set_vars(self, var_dict: OrderedDict[str, Union[int, float]]) -> bool:
        """Sends the appropriate command via socket to set the value of n variables, and waits for its 'ack' response.

        :param var_dict: Dictionary of variables to set (variable_name, value).
        :return: True on successful reception of ack, false if no ack was received, indicating the set may not
        have been effective.
        """
        assert self.client is not None
        success = True
        unit_kw = self._modbus_unit_kwarg(self.client.write_register)
        # atomic commands send/rcv
        with self.lock:
            for variable, value in var_dict.items():
                address = self.REG[variable]
                write_result = self.client.write_register(
                    address=address, value=int(value), **unit_kw
                )
                if write_result is None or write_result.isError():
                    success = False
        return success

    def _set_var(self, variable: str, value: Union[int, float]) -> bool:
        """Sends the appropriate command via socket to set the value of a variable, and waits for its 'ack' response.

        :param variable: Variable to set.
        :param value: Value to set for the variable.
        :return: True on successful reception of ack, false if no ack was received, indicating the set may not
        have been effective.
        """
        return self._set_vars(OrderedDict([(variable, value)]))

    def _get_var(self, variable: str) -> int:
        """Sends the appropriate command to retrieve the value of a variable from the gripper.

        :param variable: Name of the variable to retrieve.
        :return: Value of the variable as integer.
        """
        assert self.client is not None
        unit_kw = self._modbus_unit_kwarg(self.client.read_holding_registers)
        # atomic commands send/rcv
        with self.lock:
            response = self.client.read_holding_registers(
                address=self.REG[variable], count=1, **unit_kw
            )
        if (
            response is None
            or response.isError()
            or not getattr(response, "registers", None)
        ):
            raise RuntimeError(
                f"Failed to read RG2-FT register '{variable}' ({self.REG[variable]})"
            )
        return int(response.registers[0])

    def _reset(self, timeout_s: float = 5.0) -> None:
        """Reset the gripper."""
        self._set_var("SetZero", 1)
        self._set_var("Control", self.CMD["Stop"])
        deadline = time.monotonic() + timeout_s
        while (
            self._get_var("IsZero") != 1
            or self._get_var("StatusL") != 0
            or self._get_var("StatusR") != 0
            or self._get_var("ProximityStatusL") != 0
            or self._get_var("ProximityStatusR") != 0
        ):
            if time.monotonic() >= deadline:
                raise TimeoutError("Timed out waiting for RG2-FT reset.")
            self._set_var("SetZero", 1)
            self._set_var("Control", self.CMD["Stop"])
            time.sleep(0.05)
        time.sleep(0.5)

    def activate(self, auto_calibrate: bool = True, timeout_s: float = 5.0):
        """Resets the activation flag in the gripper, and sets it back to one, clearing previous fault flags."""
        if not self.is_active():
            self._reset(timeout_s=timeout_s)
            deadline = time.monotonic() + timeout_s
            while self._get_var("IsZero") != 1 or self._get_var("Busy") != 0:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Timed out waiting for RG2-FT zero routine.")
                time.sleep(0.01)

            self._set_var("SetZero", 0)
            time.sleep(1.0)
            deadline = time.monotonic() + timeout_s
            while (
                self._get_var("IsZero") != 0
                or self._get_var("StatusL") != 0
                or self._get_var("StatusR") != 0
                or self._get_var("ProximityStatusL") != 0
                or self._get_var("ProximityStatusR") != 0
            ):
                if time.monotonic() >= deadline:
                    raise TimeoutError("Timed out waiting for RG2-FT activation clear.")
                time.sleep(0.01)

        # auto-calibrate position range if desired
        if auto_calibrate:
            self.auto_calibrate()

    def is_active(self):
        """Returns whether the gripper is active."""
        status = (
            self._get_var("IsZero") == 0
            and self._get_var("StatusL") == 0
            and self._get_var("StatusR") == 0
            and self._get_var("ProximityStatusL") == 0
            and self._get_var("ProximityStatusR") == 0
        )
        return status

    def get_min_position(self) -> int:
        """Returns the minimum position the gripper can reach (open position)."""
        return self._min_position

    def get_max_position(self) -> int:
        """Returns the maximum position the gripper can reach (closed position)."""
        return self._max_position

    def get_open_position(self) -> int:
        """Returns what is considered the open position for gripper (maximum position value)."""
        return self.get_max_position()

    def get_closed_position(self) -> int:
        """Returns what is considered the closed position for gripper (minimum position value)."""
        return self.get_min_position()

    def is_open(self):
        """Returns whether the current position is considered as being fully open."""
        return self.get_current_position() >= self.get_open_position()

    def is_closed(self):
        """Returns whether the current position is considered as being fully closed."""
        return self.get_current_position() <= self.get_closed_position()

    def get_current_position(self) -> int:
        """Returns the current position as returned by the physical hardware."""
        return self._get_var("ActualWidth")

    def auto_calibrate(self, log: bool = True) -> None:
        """Attempts to calibrate the closed (min) and open (max) positions by moving to both limits.

        :param log: Whether to print the results to log.
        """
        # first try to open in case we are holding an object
        position, status = self.move_and_wait_for_pos(self.get_open_position(), 64, 100)
        if self._get_var("GripDetected"):
            raise RuntimeError(f"Calibration failed opening to start: {str(status)}")

        # try to close as far as possible, and record the minimum (closed) width
        position, status = self.move_and_wait_for_pos(
            self.get_closed_position(), 64, 100
        )
        if self._get_var("GripDetected"):
            raise RuntimeError(
                f"Calibration failed because of an object: {str(status)}"
            )
        assert position <= self._max_position
        closed_pos = max(0, position)

        # try to open as far as possible, and record the maximum (open) width
        position, status = self.move_and_wait_for_pos(self.get_open_position(), 64, 100)
        if self._get_var("GripDetected"):
            raise RuntimeError(
                f"Calibration failed because of an object: {str(status)}"
            )
        assert position >= closed_pos
        self._min_position = closed_pos
        self._max_position = position

        if log:
            print(
                f"Gripper auto-calibrated to [{self.get_min_position()}, {self.get_max_position()}]"
            )

    def move(self, position: int, speed: int = 0, force: int = 0) -> Tuple[bool, int]:
        """Sends commands to start moving towards the given position, with the specified speed and force.

        :param position: Position to move to [min_position, max_position]
        :param speed: Speed to move at [min_speed, max_speed]
        :param force: Force to use [min_force, max_force]
        :return: A tuple with a bool indicating whether the action it was successfully sent, and an integer with
        the actual position that was requested, after being adjusted to the min/max calibrated range.
        """
        position = int(position)
        speed = int(speed)
        force = int(force)

        def clip_val(min_val, val, max_val):
            return max(min_val, min(val, max_val))

        clip_pos = clip_val(self._min_position, position, self._max_position)
        clip_spe = clip_val(self._min_speed, speed, self._max_speed)
        clip_for = clip_val(self._min_force, force, self._max_force)

        # moves to the given position with the given speed and force
        var_dict = OrderedDict(
            [
                ("TargetWidth", clip_pos),
                # ('TargetSpeed', clip_spe), # RG2-FT gripper lacks speed control
                ("TargetForce", clip_for),
                ("Control", 1),
            ]
        )
        succ = self._set_vars(var_dict)
        time.sleep(0.008)  # need to wait (dont know why)
        return succ, clip_pos

    def move_and_wait_for_pos(
        self, position: int, speed: int = 0, force: int = 0, timeout_s: float = 5.0
    ) -> Tuple[int, int]:  # noqa
        """Sends commands to start moving towards the given position, with the specified speed and force, and then waits for the move to complete.

        :param position: Position to move to [min_position, max_position]
        :param speed: Speed to move at [min_speed, max_speed]
        :param force: Force to use [min_force, max_force]
        :return: A tuple with an integer representing the last position returned by the gripper after it notified
        that the move had completed, a status indicating how the move ended (see ObjectStatus enum for details). Note
        that it is possible that the position was not reached, if an object was detected during motion.
        """
        position = int(position)
        speed = int(speed)
        force = int(force)

        set_ok, cmd_pos = self.move(position, speed, force)
        if not set_ok:
            raise RuntimeError("Failed to set variables for move.")

        deadline = time.monotonic() + timeout_s
        ack_deadline = min(deadline, time.monotonic() + 0.15)
        # Wait briefly for gripper Busy assertion (avoids full timeout on no-op moves)
        while not self._get_var("Busy"):
            if time.monotonic() >= ack_deadline:
                break
            time.sleep(0.001)

        # wait until not moving
        cur_obj = self._get_var("GripDetected")
        while self._get_var("Busy"):
            cur_obj = self._get_var("GripDetected")
            if time.monotonic() >= deadline:
                raise TimeoutError("Timed out waiting for RG2-FT move to complete.")
            time.sleep(0.005)

        # report the actual position and the object status
        final_pos = self._get_var("ActualWidth")
        final_obj = cur_obj
        return final_pos, final_obj

    def restartPowerCycle(self) -> None:
        """Restarts the power cycle of Compute Box.

        Necessary is Safety Switch of the grippers are pressed
        Writing 2 to this field powers the tool off
        for a short amount of time and then powers them back
        """
        assert self.client is not None
        message = [2]
        restart_address = 63
        unit_kw = self._modbus_unit_kwarg(
            self.client.write_registers, unit_id=restart_address
        )

        # Sending [2] to address 0x0 resets compute box (address 63) power cycle
        with self.lock:
            result = self.client.write_registers(address=0, values=message, **unit_kw)
        if result is None or result.isError():
            raise RuntimeError("Failed to trigger Compute Box power cycle.")


def main():
    # test open and closing the gripper
    gripper = OnRobotGripper()
    gripper.connect(hostname="192.168.1.1", port=502)
    gripper.activate()
    print(gripper.get_current_position())
    gripper.move_and_wait_for_pos(20, 0, 1)
    time.sleep(0.2)
    print(gripper.get_current_position())
    gripper.move_and_wait_for_pos(980, 0, 1)
    time.sleep(0.2)
    print(gripper.get_current_position())
    gripper.move_and_wait_for_pos(20, 0, 1)
    time.sleep(0.2)
    print(gripper.get_current_position())
    gripper.disconnect()


if __name__ == "__main__":
    main()

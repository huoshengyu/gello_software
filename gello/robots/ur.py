from typing import Dict, Optional
import time

import numpy as np

from gello.robots.robot import Robot


class URRobot(Robot):
    """A class representing a UR robot."""

    def __init__(
        self,
        robot_ip: str = "192.168.1.102",
        no_gripper: bool = False,
        gripper_type: str = "onrobot",
        max_connect_retries: int = 10,
        onrobot_ip: str = "192.168.1.1",
        onrobot_port: int = 502,
        robotiq_port: int = 63352,
        robotiq_force: int = 50,
    ):
        import rtde_control
        import rtde_receive

        print("Launching UR robot with %s gripper..." % (gripper_type))
        self.robot = None
        last_exc = None
        for attempt in range(max(1, int(max_connect_retries))):
            try:
                self.robot = rtde_control.RTDEControlInterface(robot_ip)
                break
            except Exception as e:
                last_exc = e
                print(
                    f"RTDE connect attempt {attempt + 1}/{max_connect_retries} to {robot_ip} failed: {e}"
                )
                time.sleep(1.0)
        if self.robot is None:
            raise RuntimeError(
                f"Failed to connect RTDEControlInterface to {robot_ip}"
            ) from last_exc

        self.r_inter = rtde_receive.RTDEReceiveInterface(robot_ip)
        self.gripper = None
        if not no_gripper:
            if gripper_type == "robotiq":
                from gello.robots.robotiq_gripper import RobotiqGripper

                self.gripper = RobotiqGripper()
                self.gripper.connect(hostname=robot_ip, port=robotiq_port)
                self.gripper.activate()
                print("gripper connected")
            elif gripper_type == "onrobot":
                from gello.robots.onrobot_gripper_tcp import OnRobotGripper

                self.gripper = OnRobotGripper()
                self.gripper.connect(hostname=onrobot_ip, port=onrobot_port)
                self.gripper.activate()
                print("gripper connected")
            else:
                raise ValueError(f"Unsupported gripper_type '{gripper_type}'")

        self._free_drive = False
        self._use_gripper = not no_gripper
        self._gripper_type = gripper_type
        self._robotiq_force = int(np.clip(robotiq_force, 1, 255))
        self._last_gripper_pos = 0.0
        self._last_gripper_cmd: Optional[float] = None

        # Joint command parameters
        self.velocity = 0.25
        self.acceleration = 0.5
        self.dt = 1.0 / 500  # 2ms
        self.lookahead_time = 0.2
        self.gain = 100

    def num_dofs(self) -> int:
        """Get the number of joints of the robot.

        Returns:
            int: The number of joints of the robot.
        """
        if self._use_gripper:
            return 7
        return 6

    def _get_gripper_pos(self) -> float:
        if not self._use_gripper or self.gripper is None:
            return 0.0
        raw_pos = float(self.gripper.get_current_position())
        min_pos = float(self.gripper.get_min_position())
        max_pos = float(self.gripper.get_max_position())
        span = max(max_pos - min_pos, 1.0)
        norm = float(np.clip((raw_pos - min_pos) / span, 0.0, 1.0))
        if self._gripper_type == "onrobot":
            # OnRobot RG2-FT reports 0=closed .. 1000=open; invert to match GELLO [0=open, 1=closed]
            norm = 1.0 - norm
        self._last_gripper_pos = norm
        return norm

    def get_joint_state(self) -> np.ndarray:
        """Get the current state of the follower robot.

        Returns:
            T: The current state of the follower robot.
        """
        robot_joints = self.r_inter.getActualQ()
        if self._use_gripper:
            gripper_pos = self._get_gripper_pos()
            pos = np.append(robot_joints, gripper_pos)
        else:
            pos = robot_joints
        return np.array(pos, dtype=float)

    def command_joint_state(self, joint_state: np.ndarray) -> None:
        """Command the follower robot to a given state.

        Args:
            joint_state (np.ndarray): The state to command the follower robot to.
        """
        # Joint commands
        robot_joints = joint_state[:6]
        t_start = self.robot.initPeriod()
        self.robot.servoJ(
            robot_joints,
            self.velocity,
            self.acceleration,
            self.dt,
            self.lookahead_time,
            self.gain,
        )
        if self._use_gripper and self.gripper is not None:
            gripper_target_pos = float(np.clip(joint_state[-1], 0.0, 1.0))
            prev_cmd = (
                self._last_gripper_cmd
                if self._last_gripper_cmd is not None
                else self._last_gripper_pos
            )
            gripper_delta_pos = gripper_target_pos - prev_cmd
            if abs(gripper_delta_pos) > 1e-3:
                gripper_delta_factor = np.sin(
                    np.clip(abs(gripper_delta_pos * 1.1) - 0.10, 0, 1) * np.pi / 2
                )
                min_pos = float(self.gripper.get_min_position())
                max_pos = float(self.gripper.get_max_position())
                span = max(max_pos - min_pos, 1.0)
                if self._gripper_type == "onrobot":
                    gripper_command_pos = int(
                        round(min_pos + (1.0 - gripper_target_pos) * span)
                    )
                    gripper_command_speed = 0
                    gripper_command_force = (
                        100  # 10.0 N in 0.1 N units (RG2-FT max 400)
                    )
                else:
                    gripper_command_pos = int(
                        round(min_pos + gripper_target_pos * span)
                    )
                    gripper_command_speed = int(
                        round(min(0.9, gripper_delta_factor) * 255)
                    )
                    gripper_command_force = self._robotiq_force
                self.gripper.move(
                    gripper_command_pos, gripper_command_speed, gripper_command_force
                )
                self._last_gripper_cmd = gripper_target_pos
                self._last_gripper_pos = gripper_target_pos
        self.robot.waitPeriod(t_start)

    def freedrive_enabled(self) -> bool:
        """Check if the robot is in freedrive mode.

        Returns:
            bool: True if the robot is in freedrive mode, False otherwise.
        """
        return self._free_drive

    def set_freedrive_mode(self, enable: bool) -> None:
        """Set the freedrive mode of the robot.

        Args:
            enable (bool): True to enable freedrive mode, False to disable it.
        """
        if enable and not self._free_drive:
            self._free_drive = True
            self.robot.freedriveMode()
        elif not enable and self._free_drive:
            self._free_drive = False
            self.robot.endFreedriveMode()

    def get_observations(self) -> Dict[str, np.ndarray]:
        joints = self.get_joint_state()
        robot_vel = list(self.r_inter.getActualQd())
        if self._use_gripper:
            velocities = np.append(robot_vel, 0.0)
            gripper_pos = np.array([joints[-1]], dtype=float)
        else:
            velocities = np.array(robot_vel, dtype=float)
            gripper_pos = np.array([0.0], dtype=float)
        pos_quat = np.zeros(7)
        return {
            "joint_positions": joints,
            "joint_velocities": velocities,
            "ee_pos_quat": pos_quat,
            "gripper_position": gripper_pos,
        }


def main():
    robot_ip = "192.168.1.102"
    gripper_type = "onrobot"
    ur = URRobot(robot_ip, no_gripper=True, gripper_type=gripper_type)
    print(ur)
    ur.set_freedrive_mode(True)
    print(ur.get_observations())


if __name__ == "__main__":
    main()

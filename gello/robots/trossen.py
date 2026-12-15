from typing import Dict
import time
import numpy as np

# Interbotix/Trossen Packages
try:
    from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
except ImportError:
    from interbotix_xs_modules.arm import InterbotixManipulatorXS

from gello.robots.robot import Robot


class TrossenRobot(Robot):
    """A class representing a Trossen robot."""

    def __init__(
        self,
        robot_model: str = "vx300s",
        no_gripper: bool = False,
        gripper_type: str = "trossen",
    ):

        print("Launching Trossen %s..." % (robot_model))
        self.robot = None
        last_exc = None
        for attempt in range(10):
            try:
                if not no_gripper:
                    self.robot = InterbotixManipulatorXS(robot_model, "arm", "gripper")
                else:
                    self.robot = InterbotixManipulatorXS(robot_model, "arm")
                break
            except Exception as e:
                last_exc = e
                print(f"Trossen connect attempt {attempt + 1}/10 failed: {e}")
                time.sleep(1.0)
        if self.robot is None:
            raise RuntimeError(
                f"Failed to connect to Trossen '{robot_model}'"
            ) from last_exc

        [print("connect") for _ in range(4)]

        self._free_drive = False
        # self.robot.endFreedriveMode()
        self._use_gripper = not no_gripper

        self.velocity = 0.5
        self.acceleration = 0.5

    def num_dofs(self) -> int:
        """Get the number of joints of the robot.

        Returns:
            int: The number of joints of the robot.
        """
        if self._use_gripper:
            return 7
        return 6

    def _get_gripper_pos(self) -> float:
        # Copied with edits from interbotix_xs_modules
        # interbotix_ros_toolboxes/interbotix_xs_toolbox/interbotix_xs_modules/src/interbotix_xs_modules/gripper.py
        with self.robot.gripper.core.js_mutex:
            gripper_pos = self.robot.gripper.core.joint_states.position[
                self.robot.gripper.left_finger_index
            ]
        return gripper_pos

    def get_joint_state(self) -> np.ndarray:
        """Get the current state of the follower robot.

        Returns:
            T: The current state of the follower robot.
        """
        with self.robot.arm.core.js_mutex:
            robot_joints = [
                self.robot.arm.core.joint_states.position[
                    self.robot.arm.core.js_index_map[name]
                ]
                for name in self.robot.arm.group_info.joint_names
            ]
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
        moving_time = 0.1
        accel_time = moving_time / 2

        delay = 0  # Blocking time for gripper commands

        robot_joints = joint_state[:6]
        self.robot.arm.set_joint_positions(
            robot_joints, moving_time=moving_time, accel_time=accel_time, blocking=False
        )
        if self._use_gripper:
            gripper_proportion = (
                max(joint_state[-1], 0.5) - 0.75
            ) * 4  # State range [1, 0.5] maps to effort range [1, -1]
            gripper_effort = (
                gripper_proportion * self.robot.gripper.gripper_value
            )  # Scale no higher than target gripper pressure
            self.robot.gripper.gripper_controller(gripper_effort, delay)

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
            # self.robot.freedriveMode()
        elif not enable and self._free_drive:
            self._free_drive = False
            # self.robot.endFreedriveMode()

    def get_observations(self) -> Dict[str, np.ndarray]:
        joints = self.get_joint_state()
        with self.robot.arm.core.js_mutex:
            raw_vel = self.robot.arm.core.joint_states.velocity
            arm_vel = [
                (
                    raw_vel[self.robot.arm.core.js_index_map[name]]
                    if raw_vel and self.robot.arm.core.js_index_map[name] < len(raw_vel)
                    else 0.0
                )
                for name in self.robot.arm.group_info.joint_names
            ]
        if self._use_gripper:
            velocities = np.append(arm_vel, 0.0)
            gripper_pos = np.array([joints[-1]], dtype=float)
        else:
            velocities = np.array(arm_vel, dtype=float)
            gripper_pos = np.array([0.0], dtype=float)
        pos_quat = np.zeros(7)
        return {
            "joint_positions": joints,
            "joint_velocities": velocities,
            "ee_pos_quat": pos_quat,
            "gripper_position": gripper_pos,
        }


def main():
    robot_model = "vx300s"
    gripper_type = "trossen"
    trossen = TrossenRobot(
        robot_model=robot_model, no_gripper=False, gripper_type=gripper_type
    )
    print(trossen)
    trossen.set_freedrive_mode(True)
    print(trossen.get_observations())


if __name__ == "__main__":
    main()

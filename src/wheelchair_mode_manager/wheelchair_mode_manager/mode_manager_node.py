#!/usr/bin/env python3

import os
import re
import shlex
import signal
import subprocess
import time
import threading
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Bool


class WheelchairModeManager(Node):
    def __init__(self):
        super().__init__('wheelchair_mode_manager')

        self.declare_parameter('bringup_package', 'waypoint_bringup')
        self.declare_parameter('mapping_launch', 'mapping_mode.launch.py')
        self.declare_parameter('localization_launch', 'localization_mode.launch.py')

        # Navigation stack launched after Localization Mode becomes active.
        self.declare_parameter('navigation_package', 'waypoint_follower')
        self.declare_parameter('navigation_launch', 'waypoint_follower.launch.py')
        self.declare_parameter('auto_start_navigation_after_localization', True)
        self.declare_parameter('navigation_startup_grace_sec', 1.50)

        self.declare_parameter('map_directory', str(Path.home() / 'wheelchair_maps'))
        self.declare_parameter('default_map_name', 'current_map')
        self.declare_parameter('ros_distro', os.environ.get('ROS_DISTRO', 'jazzy'))
        self.declare_parameter(
            'workspace_setup',
            str(Path.home() / 'ros2_ws' / 'install' / 'setup.bash')
        )

        # Timings for robust shutdown.
        self.declare_parameter('monitor_period_sec', 1.0)
        self.declare_parameter('startup_grace_sec', 0.75)
        self.declare_parameter('sigint_timeout_sec', 8.0)
        self.declare_parameter('sigterm_timeout_sec', 4.0)
        self.declare_parameter('sigkill_timeout_sec', 3.0)

        self.bringup_package = self.get_parameter('bringup_package').value
        self.mapping_launch = self.get_parameter('mapping_launch').value
        self.localization_launch = self.get_parameter('localization_launch').value

        self.navigation_package = self.get_parameter('navigation_package').value
        self.navigation_launch = self.get_parameter('navigation_launch').value
        self.auto_start_navigation_after_localization = bool(
            self.get_parameter('auto_start_navigation_after_localization').value
        )
        self.navigation_startup_grace_sec = float(
            self.get_parameter('navigation_startup_grace_sec').value
        )

        self.map_directory = Path(self.get_parameter('map_directory').value).expanduser()
        self.selected_map_name = self.get_parameter('default_map_name').value
        self.ros_distro = self.get_parameter('ros_distro').value
        self.workspace_setup = Path(self.get_parameter('workspace_setup').value).expanduser()

        self.monitor_period_sec = float(self.get_parameter('monitor_period_sec').value)
        self.startup_grace_sec = float(self.get_parameter('startup_grace_sec').value)
        self.sigint_timeout_sec = float(self.get_parameter('sigint_timeout_sec').value)
        self.sigterm_timeout_sec = float(self.get_parameter('sigterm_timeout_sec').value)
        self.sigkill_timeout_sec = float(self.get_parameter('sigkill_timeout_sec').value)

        self.current_mode = 'IDLE'
        self.current_process: Optional[subprocess.Popen] = None

        # Separate process for planner + waypoint follower launch.
        self.navigation_process: Optional[subprocess.Popen] = None
        self.navigation_mode = 'NAVIGATION_STACK'

        self.process_lock = threading.RLock()

        # Reliable command QoS.
        command_qos = QoSProfile(depth=10)
        command_qos.reliability = ReliabilityPolicy.RELIABLE

        # Transient local status QoS para kapag nag-reconnect yung app,
        # makuha niya pa rin yung latest status.
        status_qos = QoSProfile(depth=10)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.mode_cmd_sub = self.create_subscription(
            String,
            '/wheelchair/mode_cmd',
            self.handle_mode_command,
            command_qos
        )

        self.selected_map_sub = self.create_subscription(
            String,
            '/wheelchair/selected_map',
            self.handle_selected_map,
            command_qos
        )

        self.status_pub = self.create_publisher(
            String,
            '/wheelchair/mode_status',
            status_qos
        )

        self.waypoint_cancel_pub = self.create_publisher(
            Bool,
            '/waypoint_follower/cancel',
            command_qos
        )

        self.monitor_timer = self.create_timer(
            self.monitor_period_sec,
            self.monitor_process
        )

        self.publish_status('IDLE')
        self.publish_status(f'SELECTED_MAP_{self.selected_map_name}')
        self.get_logger().info('Wheelchair Mode Manager started.')

    # -------------------------
    # Status helpers
    # -------------------------

    def publish_status(self, status: str):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.get_logger().info(f'Status: {status}')

    def safe_status_suffix(self, raw: str, max_len: int = 80) -> str:
        cleaned = re.sub(r'[^A-Za-z0-9_-]+', '_', str(raw).strip())
        cleaned = cleaned.strip('_')
        if not cleaned:
            cleaned = 'EMPTY'
        return cleaned[:max_len].upper()

    # -------------------------
    # Map helpers
    # -------------------------

    def sanitize_map_name(self, raw_name: str):
        raw_name = raw_name.strip()

        if raw_name == '':
            return None

        # Accept "lobby", "lobby.yaml", or "/home/user/wheelchair_maps/lobby.yaml"
        # but only keep the filename para bawal path traversal.
        name = Path(raw_name).name

        for ext in ['.yaml', '.pgm', '.posegraph']:
            if name.endswith(ext):
                name = name[:-len(ext)]

        # Allow letters, numbers, underscore, dash only.
        if not re.match(r'^[A-Za-z0-9_-]+$', name):
            return None

        return name

    def handle_selected_map(self, msg: String):
        map_name = self.sanitize_map_name(msg.data)

        if map_name is None:
            self.publish_status('ERROR_INVALID_SELECTED_MAP')
            return

        with self.process_lock:
            # Important: changing selected map while localization is already active
            # can make the app think a different map is running.
            if self.current_mode != 'IDLE':
                self.publish_status(f'ERROR_CANNOT_CHANGE_MAP_WHILE_{self.current_mode}')
                return

            self.selected_map_name = map_name
            self.publish_status(f'SELECTED_MAP_{self.selected_map_name}')

    def get_selected_map_base_path(self) -> Path:
        return self.map_directory / self.selected_map_name

    def validate_selected_map_for_localization(self) -> bool:
        map_base = self.get_selected_map_base_path()
        map_yaml = Path(str(map_base) + '.yaml')
        map_posegraph = Path(str(map_base) + '.posegraph')

        if not self.map_directory.exists():
            self.publish_status('ERROR_MAP_DIRECTORY_NOT_FOUND')
            self.get_logger().error(f'Map directory does not exist: {self.map_directory}')
            return False

        if not map_yaml.exists():
            self.publish_status('ERROR_MAP_YAML_NOT_FOUND')
            self.get_logger().error(f'Missing YAML map: {map_yaml}')
            return False

        if not map_posegraph.exists():
            self.publish_status('ERROR_MAP_POSEGRAPH_NOT_FOUND')
            self.get_logger().error(f'Missing posegraph map: {map_posegraph}')
            return False

        return True

    # -------------------------
    # Environment / command helpers
    # -------------------------

    def get_ros_setup_path(self) -> Path:
        return Path('/opt/ros') / self.ros_distro / 'setup.bash'

    def validate_runtime_environment(self) -> bool:
        ros_setup = self.get_ros_setup_path()

        if not ros_setup.exists():
            self.publish_status('ERROR_ROS_SETUP_NOT_FOUND')
            self.get_logger().error(f'ROS setup file not found: {ros_setup}')
            return False

        if not self.workspace_setup.exists():
            self.publish_status('ERROR_WORKSPACE_SETUP_NOT_FOUND')
            self.get_logger().error(f'Workspace setup file not found: {self.workspace_setup}')
            return False

        return True

    def build_shell_command(self, cmd_list):
        ros_setup = self.get_ros_setup_path()
        cmd = ' '.join(shlex.quote(str(part)) for part in cmd_list)

        return (
            f'source {shlex.quote(str(ros_setup))} && '
            f'source {shlex.quote(str(self.workspace_setup))} && '
            f'exec {cmd}'
        )

    def run_sourced_command_capture(self, cmd_list, timeout_sec: float = 2.0):
        """
        Runs a sourced ROS command and returns stdout text.
        Used only for lightweight checks like ros2 node list.
        """
        if not self.validate_runtime_environment():
            return None

        shell_cmd = self.build_shell_command(cmd_list)

        try:
            result = subprocess.run(
                ['bash', '-lc', shell_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=timeout_sec
            )
            if result.returncode != 0:
                self.get_logger().warn(
                    f'Command failed: {shell_cmd}\nSTDERR: {result.stderr.strip()}'
                )
                return None

            return result.stdout

        except subprocess.TimeoutExpired:
            self.get_logger().warn(f'Command timed out: {shell_cmd}')
            return None
        except Exception as e:
            self.get_logger().warn(f'Command error: {e}')
            return None

    # -------------------------
    # Process lifecycle helpers
    # -------------------------

    def cleanup_if_exited_locked(self, publish: bool = True) -> bool:
        """
        Returns True if a stale/exited main mode process was cleaned up.
        Must be called while holding self.process_lock.
        """
        if self.current_process is None:
            return False

        return_code = self.current_process.poll()

        if return_code is None:
            return False

        exited_mode = self.current_mode
        self.get_logger().warn(
            f'{exited_mode} launch already exited with return code {return_code}.'
        )

        self.current_process = None
        self.current_mode = 'IDLE'

        if publish:
            self.publish_status(f'{exited_mode}_EXITED')
            if return_code not in (0, -signal.SIGINT, -signal.SIGTERM):
                safe_rc = self.safe_status_suffix(str(return_code))
                self.publish_status(f'ERROR_{exited_mode}_EXITED_RC_{safe_rc}')
            self.publish_status('IDLE')

        return True

    def cleanup_navigation_if_exited_locked(self, publish: bool = True) -> bool:
        """
        Returns True if a stale/exited navigation stack process was cleaned up.
        Must be called while holding self.process_lock.
        """
        if self.navigation_process is None:
            return False

        return_code = self.navigation_process.poll()

        if return_code is None:
            return False

        self.get_logger().warn(
            f'{self.navigation_mode} launch already exited with return code {return_code}.'
        )

        self.navigation_process = None

        if publish:
            self.publish_status(f'{self.navigation_mode}_EXITED')
            if return_code not in (0, -signal.SIGINT, -signal.SIGTERM):
                safe_rc = self.safe_status_suffix(str(return_code))
                self.publish_status(f'ERROR_{self.navigation_mode}_EXITED_RC_{safe_rc}')

        return True

    def terminate_process_group(self, process: subprocess.Popen, mode_name: str) -> bool:
        """
        Robust shutdown:
        1. SIGINT - graceful ROS launch shutdown
        2. SIGTERM - stronger terminate
        3. SIGKILL - final hard kill

        Returns True if the process is no longer running.
        """
        if process.poll() is not None:
            return True

        pgid = None

        try:
            pgid = os.getpgid(process.pid)
        except ProcessLookupError:
            self.get_logger().warn(f'{mode_name} process no longer exists.')
            return True
        except Exception as e:
            self.get_logger().warn(f'Could not get process group for {mode_name}: {e}')

        def send_signal(sig):
            try:
                if process.poll() is not None:
                    return

                if pgid is not None:
                    os.killpg(pgid, sig)
                else:
                    process.send_signal(sig)

            except ProcessLookupError:
                pass
            except Exception as e:
                self.get_logger().warn(
                    f'Failed to send signal {sig} to {mode_name}: {e}'
                )

        try:
            self.get_logger().info(f'Sending SIGINT to {mode_name} launch...')
            send_signal(signal.SIGINT)
            process.wait(timeout=self.sigint_timeout_sec)
            return True

        except subprocess.TimeoutExpired:
            self.get_logger().warn(
                f'{mode_name} did not stop after SIGINT. Sending SIGTERM...'
            )

        try:
            send_signal(signal.SIGTERM)
            process.wait(timeout=self.sigterm_timeout_sec)
            return True

        except subprocess.TimeoutExpired:
            self.get_logger().warn(
                f'{mode_name} did not stop after SIGTERM. Sending SIGKILL...'
            )

        try:
            send_signal(signal.SIGKILL)
            process.wait(timeout=self.sigkill_timeout_sec)
            return True

        except subprocess.TimeoutExpired:
            self.get_logger().error(
                f'{mode_name} process group still did not stop after SIGKILL.'
            )
            return False

        except Exception as e:
            self.get_logger().error(f'Error while killing {mode_name}: {e}')
            return process.poll() is not None

    def start_launch(self, mode_name: str, cmd_list) -> bool:
        with self.process_lock:
            # Fix race condition: if launch crashed but monitor timer hasn't noticed yet,
            # clean it before deciding whether node is busy.
            self.cleanup_if_exited_locked(publish=True)

            if self.current_process is not None or self.current_mode != 'IDLE':
                self.publish_status(f'ERROR_BUSY_CURRENT_MODE_{self.current_mode}')
                return False

            if not self.validate_runtime_environment():
                return False

            shell_cmd = self.build_shell_command(cmd_list)

            self.publish_status(f'STARTING_{mode_name}')
            self.get_logger().info(f'Starting {mode_name}: {shell_cmd}')

            try:
                process = subprocess.Popen(
                    ['bash', '-lc', shell_cmd],
                    start_new_session=True
                )

                self.current_process = process
                self.current_mode = mode_name

            except Exception as e:
                self.current_process = None
                self.current_mode = 'IDLE'
                self.publish_status(f'ERROR_STARTING_{mode_name}')
                self.get_logger().error(f'Failed to start {mode_name}: {e}')
                return False

        # Small grace period para mahuli agad yung obvious launch failures:
        # wrong launch file, package not found, bad params, missing setup, etc.
        time.sleep(self.startup_grace_sec)

        with self.process_lock:
            if self.current_process is process:
                return_code = process.poll()

                if return_code is not None:
                    self.get_logger().error(
                        f'{mode_name} launch exited during startup. Return code: {return_code}'
                    )
                    self.current_process = None
                    self.current_mode = 'IDLE'
                    self.publish_status(f'ERROR_STARTING_{mode_name}')
                    self.publish_status(f'{mode_name}_EXITED')
                    self.publish_status('IDLE')
                    return False

                self.publish_status(f'{mode_name}_ACTIVE')
                return True

        return False

    def publish_waypoint_cancel(self):
        try:
            msg = Bool()
            msg.data = True
            self.waypoint_cancel_pub.publish(msg)
            self.get_logger().info('Published /waypoint_follower/cancel before shutdown.')
        except Exception as e:
            self.get_logger().warn(f'Could not publish waypoint cancel: {e}')

    def are_navigation_nodes_running(self) -> bool:
        """
        Avoid duplicate navigation stack launches.
        Checks for existing planner/follower nodes.
        """
        output = self.run_sourced_command_capture(['ros2', 'node', 'list'], timeout_sec=2.0)

        if output is None:
            return False

        return (
            '/waypoint_follower_node' in output
            or '/lightweight_planner_node' in output
        )

    def start_navigation_stack(self) -> bool:
        with self.process_lock:
            self.cleanup_navigation_if_exited_locked(publish=True)

            if self.navigation_process is not None:
                self.publish_status('NAVIGATION_READY')
                self.get_logger().info('Navigation stack is already running.')
                return True

            # Only start navigation stack when Localization Mode is active.
            if self.current_mode != 'LOCALIZATION' or self.current_process is None:
                self.publish_status('ERROR_NAVIGATION_REQUIRES_LOCALIZATION')
                return False

            if self.current_process.poll() is not None:
                self.publish_status('ERROR_LOCALIZATION_NOT_RUNNING')
                return False

        # Do this outside the lock because it runs a subprocess check.
        if self.are_navigation_nodes_running():
            self.get_logger().warn(
                'Navigation nodes already exist. Not launching another copy.'
            )
            self.publish_status('NAVIGATION_READY')
            return True

        if not self.validate_runtime_environment():
            return False

        cmd = [
            'ros2',
            'launch',
            self.navigation_package,
            self.navigation_launch
        ]

        shell_cmd = self.build_shell_command(cmd)

        self.publish_status('STARTING_NAVIGATION_STACK')
        self.get_logger().info(f'Starting NAVIGATION_STACK: {shell_cmd}')

        try:
            process = subprocess.Popen(
                ['bash', '-lc', shell_cmd],
                start_new_session=True
            )
        except Exception as e:
            self.publish_status('NAVIGATION_FAILED')
            self.get_logger().error(f'Failed to start NAVIGATION_STACK: {e}')
            return False

        with self.process_lock:
            self.navigation_process = process

        time.sleep(self.navigation_startup_grace_sec)

        with self.process_lock:
            if self.navigation_process is process:
                return_code = process.poll()

                if return_code is not None:
                    self.navigation_process = None
                    self.publish_status('NAVIGATION_FAILED')
                    self.publish_status('NAVIGATION_STACK_EXITED')
                    self.get_logger().error(
                        f'NAVIGATION_STACK exited during startup. Return code: {return_code}'
                    )
                    return False

                self.publish_status('NAVIGATION_READY')
                return True

        return False

    def stop_navigation_stack(self):
        with self.process_lock:
            self.cleanup_navigation_if_exited_locked(publish=True)

            if self.navigation_process is None:
                return

            process = self.navigation_process
            self.publish_status('STOPPING_NAVIGATION_STACK')

        # Tell follower to clear active route before shutting down.
        self.publish_waypoint_cancel()
        time.sleep(0.2)

        stopped = self.terminate_process_group(process, self.navigation_mode)

        with self.process_lock:
            if self.navigation_process is process:
                if stopped:
                    self.navigation_process = None
                    self.publish_status('NAVIGATION_STACK_STOPPED')
                else:
                    self.publish_status('ERROR_STOP_FAILED_NAVIGATION_STACK')

    def stop_current_launch(self):
        # Always stop navigation stack first because it depends on localization.
        self.stop_navigation_stack()

        with self.process_lock:
            self.cleanup_if_exited_locked(publish=True)

            if self.current_process is None:
                self.current_mode = 'IDLE'
                self.publish_status('IDLE')
                return

            process = self.current_process
            mode_name = self.current_mode
            self.publish_status('STOPPING_ALL')

        stopped = self.terminate_process_group(process, mode_name)

        with self.process_lock:
            # Only clear if this is still the same process.
            if self.current_process is process:
                if stopped:
                    self.current_process = None
                    self.current_mode = 'IDLE'
                    self.publish_status('IDLE')
                else:
                    self.publish_status(f'ERROR_STOP_FAILED_{mode_name}')

    # -------------------------
    # Mode commands
    # -------------------------

    def start_mapping(self):
        try:
            self.map_directory.mkdir(parents=True, exist_ok=True)
        except Exception as e:
            self.publish_status('ERROR_CREATING_MAP_DIRECTORY')
            self.get_logger().error(f'Could not create map directory {self.map_directory}: {e}')
            return

        cmd = [
            'ros2',
            'launch',
            self.bringup_package,
            self.mapping_launch
        ]

        self.start_launch('MAPPING', cmd)

    def start_localization(self):
        if not self.validate_selected_map_for_localization():
            return

        map_base = str(self.get_selected_map_base_path())
        map_yaml = map_base + '.yaml'

        cmd = [
            'ros2',
            'launch',
            self.bringup_package,
            self.localization_launch,
            f'map_file:={map_base}',
            f'map_yaml:={map_yaml}'
        ]

        started = self.start_launch('LOCALIZATION', cmd)

        if started and self.auto_start_navigation_after_localization:
            # Give localization a short moment to start publishing /map and TF.
            # Your app can still wait for NAVIGATION_READY before enabling Execute Path.
            self.start_navigation_stack()

    def restart_mapping(self):
        self.stop_current_launch()
        self.start_mapping()

    def restart_localization(self):
        self.stop_current_launch()
        self.start_localization()

    def handle_mode_command(self, msg: String):
        command = msg.data.strip().upper()
        self.get_logger().info(f'Received command: {command}')

        if command == 'START_MAPPING':
            self.start_mapping()

        elif command == 'START_LOCALIZATION':
            self.start_localization()

        elif command in ['START_NAVIGATION', 'START_NAVIGATION_STACK']:
            self.start_navigation_stack()

        elif command in ['STOP_NAVIGATION', 'STOP_NAVIGATION_STACK']:
            self.stop_navigation_stack()

        elif command in ['STOP_ALL', 'STOP', 'STOP_CURRENT']:
            self.stop_current_launch()

        elif command == 'RESTART_MAPPING':
            self.restart_mapping()

        elif command == 'RESTART_LOCALIZATION':
            self.restart_localization()

        elif command == 'STATUS':
            with self.process_lock:
                self.cleanup_if_exited_locked(publish=True)
                self.cleanup_navigation_if_exited_locked(publish=True)
                self.publish_status(self.current_mode)
                self.publish_status(f'SELECTED_MAP_{self.selected_map_name}')

                if self.navigation_process is not None and self.navigation_process.poll() is None:
                    self.publish_status('NAVIGATION_READY')
                else:
                    self.publish_status('NAVIGATION_NOT_RUNNING')

        else:
            safe_command = self.safe_status_suffix(command)
            self.publish_status(f'ERROR_UNKNOWN_COMMAND_{safe_command}')

    def monitor_process(self):
        with self.process_lock:
            # Monitor navigation stack first.
            if self.navigation_process is not None and self.navigation_process.poll() is not None:
                return_code = self.navigation_process.returncode
                self.get_logger().warn(
                    f'{self.navigation_mode} launch exited. Return code: {return_code}'
                )

                self.navigation_process = None
                self.publish_status(f'{self.navigation_mode}_EXITED')

                if return_code not in (0, -signal.SIGINT, -signal.SIGTERM):
                    safe_rc = self.safe_status_suffix(str(return_code))
                    self.publish_status(f'ERROR_{self.navigation_mode}_EXITED_RC_{safe_rc}')

            # Monitor main mode process.
            if self.current_process is None:
                return

            if self.current_process.poll() is None:
                return

            exited_mode = self.current_mode
            return_code = self.current_process.returncode

            self.get_logger().warn(
                f'{exited_mode} launch exited. Return code: {return_code}'
            )

            self.current_process = None
            self.current_mode = 'IDLE'

            self.publish_status(f'{exited_mode}_EXITED')

            if return_code not in (0, -signal.SIGINT, -signal.SIGTERM):
                safe_rc = self.safe_status_suffix(str(return_code))
                self.publish_status(f'ERROR_{exited_mode}_EXITED_RC_{safe_rc}')

            self.publish_status('IDLE')

    def destroy_node(self):
        try:
            self.stop_current_launch()
        except Exception as e:
            self.get_logger().error(f'Error during shutdown cleanup: {e}')

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WheelchairModeManager()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as e:
        node.get_logger().error(f'Unhandled exception in WheelchairModeManager: {e}')
        raise

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

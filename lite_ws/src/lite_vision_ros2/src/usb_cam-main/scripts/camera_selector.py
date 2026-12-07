#!/usr/bin/env python3

# Copyright 2026 TeamLite-DeepCybo
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import glob
import os
from pathlib import Path
import re
import signal
import select
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

try:
    import cv2
    import numpy as np
    PREVIEW_IMPORT_ERROR = None
except ImportError as exc:
    cv2 = None
    np = None
    PREVIEW_IMPORT_ERROR = exc

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None


ROLE_BY_INPUT = {
    'L': ('wrist_left', 'wrist_left_namespace'),
    'R': ('wrist_right', 'wrist_right_namespace'),
    'H': ('head', 'head_namespace'),
}

QUIT_INPUTS = {'Q', 'QUIT', 'EXIT'}
VALID_SELECTION_INPUTS = set(ROLE_BY_INPUT) | {'N'} | QUIT_INPUTS


def natural_key(path):
    return [
        int(part) if part.isdigit() else part
        for part in re.split(r'(\d+)', path)
    ]


def video_index(path):
    match = re.search(r'(\d+)$', path)
    return match.group(1) if match else re.sub(r'\W+', '_', path).strip('_')


def normalize_namespace(namespace):
    namespace = str(namespace).strip()
    if not namespace:
        raise ValueError('namespace must not be empty')
    if not namespace.startswith('/'):
        namespace = '/' + namespace
    return namespace.rstrip('/') or '/'


def namespaced_topic(namespace, topic):
    namespace = normalize_namespace(namespace)
    if namespace == '/':
        return '/' + topic.lstrip('/')
    return namespace + '/' + topic.lstrip('/')


def node_name(prefix, role):
    name = re.sub(r'[^A-Za-z0-9_]', '_', f'{prefix}_{role}')
    if not re.match(r'[A-Za-z_]', name):
        name = '_' + name
    return name


def default_camera_params_file():
    if get_package_share_directory is not None:
        try:
            return str(Path(get_package_share_directory('usb_cam')) / 'config' / 'params_1.yaml')
        except Exception:
            pass
    return str(Path(__file__).resolve().parents[1] / 'config' / 'params_1.yaml')


def is_video_capture_device(device):
    try:
        result = subprocess.run(
            ['v4l2-ctl', '-d', device, '--all'],
            check=False,
            capture_output=True,
            text=True)
    except FileNotFoundError:
        return True

    if result.returncode != 0:
        return False

    device_caps = result.stdout
    if 'Device Caps' in device_caps:
        device_caps = device_caps.split('Device Caps', 1)[1]
        if 'Media Driver Info' in device_caps:
            device_caps = device_caps.split('Media Driver Info', 1)[0]
    return 'Video Capture' in device_caps


class CameraSelector(Node):

    def __init__(self):
        super().__init__('camera_selector')

        self.declare_parameter('wrist_left_namespace', '')
        self.declare_parameter('wrist_right_namespace', '')
        self.declare_parameter('head_namespace', '')
        self.declare_parameter(
            'probe_namespace',
            '/deepcybo/lite/camera/probe')
        self.declare_parameter('camera_params_file', '')
        self.declare_parameter('device_glob', '/dev/video*')
        self.declare_parameter('capture_only', True)
        self.declare_parameter('stop_after_all_roles', True)
        self.declare_parameter('probe_wait_sec', 1.0)
        self.declare_parameter('node_name_prefix', 'usb_cam')
        self.declare_parameter('cleanup_busy_devices_on_start', True)
        self.declare_parameter('cleanup_process_match', 'usb_cam_node_exe')
        self.declare_parameter('cleanup_wait_sec', 3.0)

        self.final_processes = []
        self.child_processes = []
        self.process_groups = {}
        self.probe_process = None
        self.preview_frame = None
        self.preview_subscription = None
        self.cleaned_up = False

    def string_param(self, name):
        return str(self.get_parameter(name).value)

    def bool_param(self, name):
        return bool(self.get_parameter(name).value)

    def float_param(self, name):
        return float(self.get_parameter(name).value)

    @property
    def camera_params_file(self):
        configured = self.string_param('camera_params_file').strip()
        if configured:
            return configured
        return default_camera_params_file()

    def namespace_for_input(self, user_input):
        _, param_name = ROLE_BY_INPUT[user_input]
        return normalize_namespace(self.string_param(param_name))

    def validate_required_namespaces(self):
        missing = [
            param_name
            for _, param_name in ROLE_BY_INPUT.values()
            if not self.string_param(param_name).strip()
        ]
        if missing:
            raise ValueError(
                'Missing required namespace parameters: ' + ', '.join(missing))

    def enumerate_devices(self):
        devices = sorted(glob.glob(self.string_param('device_glob')), key=natural_key)
        if not self.bool_param('capture_only'):
            return devices

        capture_devices = []
        skipped = []
        for device in devices:
            if is_video_capture_device(device):
                capture_devices.append(device)
            else:
                skipped.append(device)

        if skipped:
            print('Skipped non-capture V4L2 nodes: ' + ', '.join(skipped), flush=True)
        return capture_devices

    def camera_command(self, device, namespace, name):
        camera_params_file = self.camera_params_file
        if not Path(camera_params_file).exists():
            raise FileNotFoundError(f'Camera parameter file not found: {camera_params_file}')

        return [
            'ros2', 'run', 'usb_cam', 'usb_cam_node_exe',
            '--ros-args',
            '--params-file', camera_params_file,
            '-r', f'__ns:={normalize_namespace(namespace)}',
            '-r', f'__node:={name}',
            '-p', f'video_device:={device}',
        ]

    def start_camera(self, device, namespace, name, label):
        command = self.camera_command(device, namespace, name)
        print()
        print(f'Starting {label}: {device}', flush=True)
        print(f'Topic: {namespaced_topic(namespace, "image_raw/compressed")}', flush=True)
        print('Command: ' + ' '.join(command), flush=True)
        process = subprocess.Popen(command, start_new_session=True)
        self.child_processes.append(process)
        # start_new_session=True makes the child process group id equal to the
        # wrapper pid. Keep it even if the ros2 wrapper exits before cleanup.
        self.process_groups[process.pid] = process.pid
        return process

    def pids_using_device(self, device):
        try:
            result = subprocess.run(
                ['fuser', device],
                check=False,
                capture_output=True,
                text=True)
        except FileNotFoundError:
            return []

        return sorted({
            int(token)
            for token in result.stdout.split()
            if token.isdigit()
        })

    def process_command(self, pid):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as cmdline_file:
                cmdline = cmdline_file.read().replace(b'\0', b' ').decode(
                    errors='replace').strip()
            if cmdline:
                return cmdline
        except OSError:
            pass

        try:
            with open(f'/proc/{pid}/comm', 'r', encoding='utf-8') as comm_file:
                return comm_file.read().strip()
        except OSError:
            return ''

    def should_cleanup_busy_pid(self, pid):
        match = self.string_param('cleanup_process_match').strip()
        command = self.process_command(pid)
        return not match or match in command

    def cleanup_busy_devices(self, devices):
        if not self.bool_param('cleanup_busy_devices_on_start'):
            return

        busy_process_groups = {}
        skipped_busy = []
        for device in devices:
            for pid in self.pids_using_device(device):
                if pid == os.getpid():
                    continue
                command = self.process_command(pid)
                if not self.should_cleanup_busy_pid(pid):
                    skipped_busy.append((device, pid, command))
                    continue

                try:
                    pgid = os.getpgid(pid)
                except ProcessLookupError:
                    continue
                busy_process_groups.setdefault(pgid, []).append((device, pid, command))

        if not busy_process_groups and not skipped_busy:
            return

        if busy_process_groups:
            print('Cleaning up stale camera holders before probing:', flush=True)
            for pgid, holders in sorted(busy_process_groups.items()):
                holder_text = ', '.join(
                    f'{device}:pid={pid}' for device, pid, _ in holders)
                print(f'  process_group={pgid} ({holder_text})', flush=True)
                self.stop_process_group(pgid, f'busy camera holder pgid={pgid}')

            deadline = time.monotonic() + self.float_param('cleanup_wait_sec')
            while time.monotonic() < deadline:
                if not any(self.pids_using_device(device) for device in devices):
                    print('Camera devices released.', flush=True)
                    break
                time.sleep(0.1)

        remaining = [
            (device, self.pids_using_device(device))
            for device in devices
            if self.pids_using_device(device)
        ]
        if remaining:
            print('Warning: some candidate devices are still busy:', flush=True)
            for device, pids in remaining:
                details = ', '.join(
                    f'{pid}:{self.process_command(pid)}' for pid in pids)
                print(f'  {device}: {details}', flush=True)

        if skipped_busy:
            print(
                'Skipped busy processes that do not match cleanup_process_match:',
                flush=True)
            for device, pid, command in skipped_busy:
                print(f'  {device}: pid={pid} command={command}', flush=True)

    def start_preview(self, topic):
        self.stop_preview()
        self.preview_frame = None
        if cv2 is None or np is None:
            print(
                f'Live preview is unavailable: {PREVIEW_IMPORT_ERROR}. '
                f'Use rqt_image_view on {topic}.',
                flush=True)
            return False

        self.preview_subscription = self.create_subscription(
            CompressedImage, topic, self.on_preview_image, 10)
        return True

    def stop_preview(self):
        if self.preview_subscription is not None:
            self.destroy_subscription(self.preview_subscription)
            self.preview_subscription = None
        self.preview_frame = None
        if cv2 is not None:
            try:
                cv2.destroyWindow('camera_selector_probe')
            except cv2.error:
                pass

    def on_preview_image(self, msg):
        if cv2 is None or np is None:
            return
        encoded = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if frame is not None:
            self.preview_frame = frame

    def spin_preview_once(self, device, topic):
        if cv2 is None or np is None or self.preview_subscription is None:
            return None

        rclpy.spin_once(self, timeout_sec=0.03)

        if self.preview_frame is None:
            frame = np.zeros((360, 640, 3), dtype=np.uint8)
            cv2.putText(
                frame, 'Waiting for camera frames...',
                (30, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (230, 230, 230), 2)
            cv2.putText(
                frame, topic,
                (30, 205), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (190, 190, 190), 1)
        else:
            frame = self.preview_frame.copy()

        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (frame.shape[1], 76), (0, 0, 0), -1)
        frame = cv2.addWeighted(overlay, 0.45, frame, 0.55, 0)
        cv2.putText(
            frame, device,
            (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(
            frame, 'Press L/R/H/N in terminal after identifying this camera',
            (12, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        try:
            cv2.imshow('camera_selector_probe', frame)
            key = cv2.waitKey(1) & 0xff
        except cv2.error as exc:
            print(
                f'OpenCV preview failed: {exc}. Use rqt_image_view on {topic}.',
                flush=True)
            self.stop_preview()
            return None

        if key in (ord('l'), ord('L')):
            return 'L'
        if key in (ord('r'), ord('R')):
            return 'R'
        if key in (ord('h'), ord('H')):
            return 'H'
        if key in (ord('n'), ord('N')):
            return 'N'
        if key in (ord('q'), ord('Q'), 27):
            return 'Q'
        return None

    def process_group_exists(self, pgid):
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True

    def wait_process_group_exit(self, pgid, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if not self.process_group_exists(pgid):
                return True
            time.sleep(0.1)
        return not self.process_group_exists(pgid)

    def wait_process(self, process, timeout=None):
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            raise
        except ChildProcessError:
            return

    def stop_process_group(self, pgid, label):
        try:
            if self.process_group_exists(pgid):
                print(f'Stopping {label} with SIGINT', flush=True)
                os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            pass

        if self.wait_process_group_exit(pgid, self.float_param('cleanup_wait_sec')):
            return

        try:
            if self.process_group_exists(pgid):
                print(f'Stopping {label} with SIGTERM', flush=True)
                os.killpg(pgid, signal.SIGTERM)
        except ProcessLookupError:
            pass

        if self.wait_process_group_exit(pgid, 1.0):
            return

        try:
            if self.process_group_exists(pgid):
                print(f'Stopping {label} with SIGKILL', flush=True)
                os.killpg(pgid, signal.SIGKILL)
            return
        except ProcessLookupError:
            return

    def stop_process(self, process):
        if process is None:
            return

        pgid = self.process_groups.get(process.pid, process.pid)
        if process.poll() is not None:
            self.wait_process(process)

        self.stop_process_group(pgid, f'child pid={process.pid}')

        try:
            self.wait_process(process, timeout=1.0)
        except subprocess.TimeoutExpired:
            pass
        self.process_groups.pop(process.pid, None)

    def cleanup_processes(self):
        if self.cleaned_up:
            return
        self.cleaned_up = True
        self.stop_preview()
        self.stop_process(self.probe_process)
        for process in reversed(self.child_processes):
            self.stop_process(process)

    def handle_signal(self, signum, _frame):
        print()
        print(f'Received signal {signum}; stopping camera selector...', flush=True)
        raise KeyboardInterrupt

    def install_signal_handlers(self):
        signal.signal(signal.SIGINT, self.handle_signal)
        signal.signal(signal.SIGTERM, self.handle_signal)

    def print_invalid_selection(self, answer, prompt):
        display = answer if answer else '<empty>'
        print(
            f"Invalid input '{display}'. No camera assignment was changed. "
            'Please enter L, R, H, N, or Q.',
            flush=True)
        print(prompt, end='', flush=True)

    def prompt_role(self, device, assigned_roles, topic, process):
        preview_enabled = self.start_preview(topic)
        if preview_enabled:
            print(
                'Live preview window: camera_selector_probe '
                '(terminal input is still active)',
                flush=True)

        prompt = (
            f'Classify {device}: '
            'L=left wrist, R=right wrist, H=head, N=ignore, Q=quit > ')
        print(prompt, end='', flush=True)
        while True:
            if process is not None and process.poll() is not None:
                print()
                print(
                    f'Probe node for {device} exited early with code '
                    f'{process.returncode}; skipping this device.',
                    flush=True)
                return None

            answer = self.spin_preview_once(device, topic)
            if answer is None:
                readable, _, _ = select.select([sys.stdin], [], [], 0.05)
                if not readable:
                    continue
                answer = sys.stdin.readline().strip().upper()
            else:
                print(answer, flush=True)

            if answer not in VALID_SELECTION_INPUTS:
                self.print_invalid_selection(answer, prompt)
                continue

            if answer in QUIT_INPUTS:
                raise KeyboardInterrupt
            if answer == 'N':
                return None

            role, _ = ROLE_BY_INPUT[answer]
            if role in assigned_roles:
                print(f'{role} is already assigned to {assigned_roles[role]["device"]}.', flush=True)
                print(prompt, end='', flush=True)
                continue
            return answer

    def print_assignments(self, assigned_roles):
        if not assigned_roles:
            print('No target camera was assigned.', flush=True)
            return

        print()
        print('Camera assignments:', flush=True)
        for role in ('wrist_left', 'wrist_right', 'head'):
            assignment = assigned_roles.get(role)
            if assignment is None:
                print(f'  {role}: not assigned', flush=True)
                continue
            print(
                f'  {role}: {assignment["device"]} -> {assignment["namespace"]} '
                f'({namespaced_topic(assignment["namespace"], "image_raw/compressed")})',
                flush=True)

    def run(self):
        self.validate_required_namespaces()
        devices = self.enumerate_devices()
        if not devices:
            print('No /dev/video* capture devices found.', flush=True)
            return

        print('Candidate capture devices: ' + ', '.join(devices), flush=True)
        print('Probe topic: ' + namespaced_topic(
            self.string_param('probe_namespace'),
            'image_raw/compressed'), flush=True)
        self.cleanup_busy_devices(devices)

        assigned_roles = {}
        all_roles = {role for role, _ in ROLE_BY_INPUT.values()}

        try:
            for device in devices:
                if self.bool_param('stop_after_all_roles') and all_roles.issubset(assigned_roles):
                    break

                probe_name = node_name(
                    self.string_param('node_name_prefix'),
                    f'probe_video{video_index(device)}')
                self.probe_process = self.start_camera(
                    device,
                    self.string_param('probe_namespace'),
                    probe_name,
                    'probe camera')
                time.sleep(self.float_param('probe_wait_sec'))

                if self.probe_process.poll() is not None:
                    print(
                        f'Probe node for {device} exited early with code '
                        f'{self.probe_process.returncode}; skipping this device.',
                        flush=True)
                    self.stop_process(self.probe_process)
                    self.probe_process = None
                    continue

                probe_topic = namespaced_topic(
                    self.string_param('probe_namespace'),
                    'image_raw/compressed')
                selection = self.prompt_role(
                    device, assigned_roles, probe_topic, self.probe_process)
                self.stop_preview()
                self.stop_process(self.probe_process)
                self.probe_process = None

                if selection is None:
                    print(f'Ignored {device}.', flush=True)
                    continue

                role, _ = ROLE_BY_INPUT[selection]
                namespace = self.namespace_for_input(selection)
                final_name = node_name(self.string_param('node_name_prefix'), role)
                process = self.start_camera(device, namespace, final_name, role)
                time.sleep(0.5)
                if process.poll() is not None:
                    print(
                        f'Camera node for {role} exited early with code {process.returncode}; '
                        'assignment was not kept.',
                        flush=True)
                    continue

                self.final_processes.append(process)
                assigned_roles[role] = {
                    'device': device,
                    'namespace': namespace,
                    'process': process,
                }

            self.print_assignments(assigned_roles)
            if self.final_processes:
                print()
                print('Camera nodes are running. Press Ctrl+C to stop them.', flush=True)
                while any(process.poll() is None for process in self.final_processes):
                    time.sleep(1.0)
        except KeyboardInterrupt:
            print()
            print('Stopping camera selector and child camera nodes...', flush=True)
        finally:
            self.cleanup_processes()


def main(args=None):
    rclpy.init(args=args)
    selector = CameraSelector()
    selector.install_signal_handlers()
    try:
        selector.run()
    finally:
        selector.cleanup_processes()
        selector.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)

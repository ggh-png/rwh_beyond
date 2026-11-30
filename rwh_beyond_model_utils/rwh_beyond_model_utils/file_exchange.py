"""Two-stage inference exchange. A ready file is published after all its inputs."""
from contextlib import nullcontext, suppress
from copy import copy
import io
import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import subprocess
from tempfile import TemporaryDirectory, TemporaryFile
from threading import Event, Lock, Thread
import time
from uuid import uuid4

import numpy as np
from PIL import Image

from .zmq_client import ProtocolError, RequestCanceled, ServerError

VERSION = 2
REQUEST_ID = re.compile(r'[0-9]{14}|[0-9]{8}T[0-9]{6}Z-[0-9a-f]{16,32}')
BUNDLE_REQUEST_ID = re.compile(r'[0-9]{14}')
ATTEMPT_KEY = re.compile(r'([A-Za-z0-9_-]{1,32})\.(sam|grasp)\.attempt([0-9]{2,6})')
VIEW = re.compile(r'[a-zA-Z0-9_-]{1,32}')
MAX_FILE = 32 * 1024 * 1024
SAM = 'sam'
GRASP = 'grasp'


def json_bytes(data):
    return json.dumps(data, ensure_ascii=False, allow_nan=False).encode()


def atomic_write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f'.{path.name}.{uuid4().hex}.part')
    try:
        temporary.write_bytes(data)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def png_bytes(array):
    target = io.BytesIO()
    Image.fromarray(array).save(target, format='PNG')
    return target.getvalue()


def read_png(data, mode):
    with Image.open(io.BytesIO(data), formats=['PNG']) as img:
        if img.mode != mode or img.width * img.height > 2073600:
            raise ProtocolError(f'Expected a {mode} PNG of at most 2073600 pixels')
        return np.asarray(img).copy()


def pcd_bytes(xyz):
    points = np.asarray(xyz, dtype='<f4')
    if points.ndim != 2 or points.shape[1] != 3 or not 1 <= len(points) <= 200000 or not np.isfinite(points).all():
        raise ProtocolError('Expected finite XYZ points with shape (1..200000, 3)')
    count = len(points)
    return (f'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
            f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n'
            ).encode() + points.tobytes()


def read_pcd(data):
    header, marker, body = data.partition(b'DATA binary\n')
    if not marker or len(header) > 1024:
        raise ProtocolError('Expected binary PCD')
    fields = dict(line.split(maxsplit=1) for line in header.decode('ascii').splitlines())
    count = int(fields['POINTS'])
    if (fields['FIELDS'] != 'x y z' or fields['SIZE'] != '4 4 4' or fields['TYPE'] != 'F F F' or
            fields['COUNT'] != '1 1 1' or fields['HEIGHT'] != '1' or int(fields['WIDTH']) != count or
            not 1 <= count <= 200000 or len(body) != count * 12):
        raise ProtocolError('Invalid binary XYZ PCD layout')
    points = np.frombuffer(body, dtype='<f4').reshape(count, 3)
    if not np.isfinite(points).all():
        raise ProtocolError('Nonfinite XYZ in PCD')
    return points


def read_file(path):
    with path.open('rb') as stream:
        data = stream.read(MAX_FILE + 1)
    if len(data) > MAX_FILE:
        raise ProtocolError(f'Exchange file too large: {path.name}')
    return data


def exchange_file(directory, view, name):
    if not REQUEST_ID.fullmatch(directory.name) or not VIEW.fullmatch(view):
        raise ValueError('Invalid file exchange request ID or view')
    prefix = '' if view == 'front' else f'{view}_'
    return directory / (prefix + name)


def attempt_key(view, stage, attempt):
    return f'{view}.{stage}.attempt{attempt:02d}'


def stage_file(directory, view, stage, name, attempt=None):
    if attempt is not None:
        return directory / f'{attempt_key(view, stage, attempt)}.{name}'
    if name in ('ready.json', 'result.json'):
        name = f'{stage}.{name}'
    return exchange_file(directory, view, name)


class SshConnectionLost(ServerError):
    pass


class SshSession:
    def __init__(self, commands, env, compress):
        self.commands = commands
        self.env = env
        self.directory = TemporaryDirectory(prefix='rwh-bridge-ssh-', dir='/tmp')
        self.socket = str(Path(self.directory.name) / 'control')
        self.master = None
        self.errors = None
        self.lock = Lock()
        self.closed = Event()
        self.master_command = [commands[0], '-MN', '-S', self.socket,
                               '-o', 'ControlPersist=no', '-o', 'ServerAliveInterval=5',
                               '-o', 'ServerAliveCountMax=2',
                               *(['-C'] if compress else []), *commands[1:]]
        # If the master drops after the readiness check, fail the channel rather
        # than letting OpenSSH authenticate a second connection implicitly.
        self.channel = [commands[0], '-S', self.socket, '-o', 'ControlMaster=no',
                        '-o', 'ProxyCommand=false', *commands[1:]]

    def _stop(self):
        if self.master is not None:
            if self.master.poll() is None:
                self.master.terminate()
                try:
                    self.master.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    self.master.kill()
                    self.master.wait()
            self.master = None
        if self.errors is not None:
            self.errors.close()
            self.errors = None
        Path(self.socket).unlink(missing_ok=True)

    def ensure(self, deadline, canceled):
        remaining = lambda: FileClient._remaining(
            deadline, lambda: self.closed.is_set() or canceled())
        while not self.lock.acquire(timeout=min(0.05, remaining())):
            pass
        try:
            remaining()
            if self.master is not None and self.master.poll() is None and Path(self.socket).is_socket():
                return
            self._stop()
            self.errors = TemporaryFile()
            try:
                self.master = subprocess.Popen(
                    self.master_command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                    stderr=self.errors, env=self.env)
                connect_deadline = min(deadline, time.monotonic() + 6)
                while not Path(self.socket).is_socket():
                    if self.master.poll() is not None:
                        self.errors.seek(0)
                        error = self.errors.read().decode(errors='replace').strip()
                        raise SshConnectionLost(f'SSH connection failed: {error}')
                    pause = FileClient._remaining(connect_deadline, lambda: self.closed.is_set() or canceled())
                    time.sleep(min(0.02, pause))
            except BaseException:
                self._stop()
                raise
        finally:
            self.lock.release()

    def close(self):
        self.closed.set()
        with self.lock:
            self._stop()
            self.directory.cleanup()


class Exchange:
    def __init__(self, node, compress_ssh=False):
        settings = {
            'file_transport': 'ssh',
            'file_protocol': 'flat',
            'file_local_root': '/root/wsyoon_data/beyond_demo/com_msgs',
            'file_remote_root': '~/beyond_demo/com_msgs',
            'file_ssh_target': '',
            'file_ssh_port': 0,
            'file_poll_seconds': 0.05,
        }
        for key, value in settings.items():
            node.declare_parameter(key, value)
        self.node = node
        self.compress_ssh = compress_ssh
        self.session = None
        self.session_lock = Lock()
        self.closed = False

    def start(self):
        if self.node.get_parameter('file_transport').value == 'ssh':
            target = self.node.get_parameter('file_ssh_target').value or os.environ.get('RWH_FILE_SSH_TARGET')
            if target:
                Thread(target=self._warm, name='inference-ssh', daemon=True).start()

    def _warm(self):
        try:
            client = self._client()
            if client.session is not None:
                client.session.ensure(time.monotonic() + 6, lambda: False)
                self.node.get_logger().info('File inference SSH connection ready')
        except RequestCanceled:
            pass
        except (OSError, ValueError, ServerError, TimeoutError) as error:
            self.node.get_logger().warning(f'File inference SSH startup failed: {error}')

    def _client(self):
        settings = {key: self.node.get_parameter('file_' + key).value for key in (
            'transport', 'local_root', 'remote_root', 'ssh_target', 'ssh_port', 'poll_seconds', 'protocol')}
        client = FileClient(**settings)
        with self.session_lock:
            if self.closed:
                raise RequestCanceled('File exchange is closed')
            if client.transport == 'ssh':
                if self.session is None or self.session.commands != client.ssh:
                    if self.session is not None:
                        self.session.close()
                    self.session = SshSession(client.ssh, client.ssh_env, self.compress_ssh)
                client.session = self.session
                client.ssh = self.session.channel
            elif self.session is not None:
                self.session.close()
                self.session = None
        return client

    def close(self):
        with self.session_lock:
            self.closed = True
            if self.session is not None:
                self.session.close()
                self.session = None

    def request(self, request_id, view, header):
        def exchange(_endpoint, payload, timeout, canceled):
            return self._client().run(request_id, view, header, payload, timeout, canceled)
        return exchange


class FileClient:
    def __init__(self, transport, local_root, remote_root, ssh_target, ssh_port, poll_seconds, protocol='flat'):
        if protocol not in ('flat', 'stage_bundle'):
            raise ValueError('file_protocol must be flat or stage_bundle')
        self.protocol = protocol
        self.session = None
        if transport not in ('ssh', 'shared'):
            raise ValueError('file_transport must be ssh or shared')
        if not 0.05 <= poll_seconds <= 10:
            raise ValueError('file_poll_seconds must be in [0.05, 10]')
        self.local = Path(local_root).expanduser()
        self.poll_seconds = poll_seconds
        self.transport = transport
        self.remote = PurePosixPath(remote_root)
        if transport == 'ssh':
            ssh_target = ssh_target or os.environ.get('RWH_FILE_SSH_TARGET', '')
            ssh_port = ssh_port or int(os.environ.get('RWH_FILE_SSH_PORT', '22'))
            if (not re.fullmatch(r'[A-Za-z0-9_.@:-]+', ssh_target) or
                    ssh_target.startswith('-') or not 1 <= ssh_port <= 65535):
                raise ValueError('Set file_ssh_target (SSH alias or user@host) and file_ssh_port')
            if not (self.remote.is_absolute() or str(self.remote).startswith('~/')) or '..' in self.remote.parts:
                raise ValueError('file_remote_root must be absolute or start with ~/')
            options = ['-o', 'BatchMode=yes']
            self.ssh_env = None
            if (os.environ.get('RWH_FILE_ASKPASS_CONFIG') and
                    f'{ssh_target}:{ssh_port}' == os.environ.get('RWH_FILE_ASKPASS_TARGET')):
                options = ['-o', 'BatchMode=no', '-o', 'PreferredAuthentications=password',
                           '-o', 'NumberOfPasswordPrompts=1']
                self.ssh_env = {
                    **os.environ,
                    'SSH_ASKPASS': os.environ['RWH_FILE_ASKPASS'],
                    'SSH_ASKPASS_REQUIRE': 'force',
                    'ROS_RUNNER_ASKPASS_CONFIG': os.environ['RWH_FILE_ASKPASS_CONFIG'],
                    'ROS_RUNNER_ASKPASS_TARGET': os.environ['RWH_FILE_ASKPASS_TARGET'],
                }
            self.ssh = ['ssh', '-T', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=5',
                        *options, '-p', str(ssh_port), ssh_target]

    def _remote_file(self, relative):
        path = str(self.remote / relative.as_posix())
        return '"$HOME"/' + shlex.quote(path[2:]) if path.startswith('~/') else shlex.quote(path)

    @staticmethod
    def _remaining(deadline, canceled):
        if canceled():
            raise RequestCanceled('File exchange canceled')
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('File exchange response deadline exceeded')
        return remaining

    def _ssh(self, command, deadline, canceled, content=None, missing_ok=False):
        self._remaining(deadline, canceled)
        if self.session is not None:
            self.session.ensure(deadline, canceled)
        stdin = TemporaryFile() if content is not None else nullcontext(subprocess.DEVNULL)
        with stdin as source:
            if content is not None:
                source.write(content)
                source.seek(0)
            with subprocess.Popen([*self.ssh, command], stdin=source,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=self.ssh_env) as process:
                try:
                    while True:
                        timeout = min(0.2, self._remaining(deadline, canceled))
                        try:
                            out, err = process.communicate(timeout=timeout)
                            break
                        except subprocess.TimeoutExpired:
                            continue
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.communicate()
        if process.returncode == 44 and missing_ok:
            return None
        if process.returncode != 0:
            error_type = SshConnectionLost if process.returncode == 255 else ServerError
            raise error_type(f'SSH exchange failed ({process.returncode}): {err.decode(errors="replace").strip()}')
        if len(out) > MAX_FILE:
            raise ProtocolError('SSH exchange file is too large')
        return out

    def _publish(self, relative, data, deadline, canceled):
        atomic_write(self.local / relative, data)
        if self.transport == 'ssh':
            parent = self._remote_file(relative.parent)
            path = self._remote_file(relative)
            partial = self._remote_file(relative.with_name(f'.{relative.name}.{uuid4().hex}.part'))
            self._ssh(f'umask 077; mkdir -p -- {parent} && cat > {partial} && mv -- {partial} {path}',
                      deadline, canceled, data)

    def _read(self, relative, deadline, canceled, missing_ok=False, wait=False):
        self._remaining(deadline, canceled)
        if self.transport == 'shared':
            try:
                return read_file(self.local / relative)
            except FileNotFoundError:
                if missing_ok:
                    return None
                raise
        path = self._remote_file(relative)
        command = f'if test -f {path}; then head -c {MAX_FILE + 1} -- {path}; else exit 44; fi'
        if wait:
            # Keep polling on the server for a bounded interval per SSH channel.
            wait_window = min(max(2.0, self.poll_seconds), self._remaining(deadline, canceled))
            polls = max(1, int(wait_window / self.poll_seconds))
            command = (
                f'count={polls}; while ! test -f {path} && test "$count" -gt 0; do '
                f'sleep {self.poll_seconds}; count=$((count - 1)); done; {command}')
        try:
            data = self._ssh(command, deadline, canceled, missing_ok=missing_ok)
        except SshConnectionLost:
            if self.session is None:
                raise
            data = self._ssh(command, deadline, canceled, missing_ok=missing_ok)
        if data is not None:
            atomic_write(self.local / relative, data)
        return data

    def _reserve_attempt(self, directory, view, stage, deadline, canceled):
        folder = self.local / directory
        folder.mkdir(parents=True, exist_ok=True)
        for attempt in range(1, 1000000):
            self._remaining(deadline, canceled)
            key = attempt_key(view, stage, attempt)
            if any(folder.glob(key + '.*')):
                continue
            reservation = directory / f'.{key}.reserved'
            try:
                (self.local / reservation).touch(exist_ok=False)
            except FileExistsError:
                continue
            if self.transport == 'ssh':
                parent = self._remote_file(directory)
                path = self._remote_file(reservation)
                ready = self._remote_file(stage_file(directory, view, stage, 'ready.json', attempt))
                result = self._remote_file(stage_file(directory, view, stage, 'result.json', attempt))
                claimed = self._ssh(
                    f'umask 077; mkdir -p -- {parent} || exit 1; '
                    f'if test -e {ready} || test -e {result}; then exit 44; fi; '
                    f'set -C; if ( : > {path} ) 2>/dev/null; then exit 0; fi; '
                    f'if test -e {path}; then exit 44; fi; exit 1',
                    deadline, canceled, missing_ok=True)
                if claimed is None:
                    continue
            return attempt
        raise ProtocolError('No exchange attempt numbers available')

    def run(self, request_id, view, header, payload, timeout, canceled):
        deadline = time.monotonic() + timeout
        if self.transport == 'shared' or self.session is not None:
            return self._run(request_id, view, header, payload, deadline, canceled)

        # All commands for one stage share an authenticated connection. A private
        # socket also keeps simultaneous stages independent.
        with TemporaryDirectory(prefix='rwh-ssh-', dir='/tmp') as temp:
            socket = str(Path(temp) / 'control')
            client = copy(self)
            # Grasp candidate JSON compresses well. SAM mostly transfers PNGs.
            compression = ['-C'] if payload['action'] == 'infer' else []
            client.ssh = [self.ssh[0], *compression, '-S', socket, '-o', 'ControlMaster=auto',
                          '-o', 'ControlPersist=5s', *self.ssh[1:]]
            try:
                return client._run(request_id, view, header, payload, deadline, canceled)
            finally:
                if Path(socket).exists():
                    with suppress(OSError, subprocess.TimeoutExpired):
                        subprocess.run([self.ssh[0], '-S', socket, '-O', 'exit', self.ssh[-1]],
                                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL, timeout=1)

    def _run(self, request_id, view, header, payload, deadline, canceled):
        request_pattern = BUNDLE_REQUEST_ID if self.protocol == 'stage_bundle' else REQUEST_ID
        if not request_pattern.fullmatch(request_id) or not VIEW.fullmatch(view):
            raise ValueError('Invalid file exchange request ID or view')
        directory = Path(request_id)
        meta = dict(version=VERSION, request_id=request_id, view=view, header=header)
        if payload['action'] == 'segment':
            stage = SAM
            image = payload['rgb']
            files = {
                'tx_text.json': json_bytes({'text': payload['text']}),
                'tx_image.png': png_bytes(image),
            }
            meta.update({key: payload[key] for key in ('box', 'selection_point', 'selection_policy')})
        elif payload['action'] == 'infer':
            stage = GRASP
            files = {'tx_object.pcd': pcd_bytes(payload['point_cloud'])}
            meta.update({key: payload[key] for key in (
                'gripper_name', 'num_grasps', 'grasp_threshold', 'topk_num_grasps')})
        else:
            raise ValueError('Unsupported file exchange action')
        attempt = None
        if self.protocol == 'stage_bundle':
            attempt = self._reserve_attempt(directory, view, stage, deadline, canceled)
            meta.update(stage=stage, attempt=attempt)
        ready = stage_file(directory, view, stage, 'ready.json', attempt)
        if (self.local / ready).exists():
            raise ProtocolError(f'Exchange stage already submitted: {ready}')
        for name, data in files.items():
            self._publish(stage_file(directory, view, stage, name, attempt), data, deadline, canceled)
        ready_data = json_bytes(meta)
        try:
            self._publish(ready, ready_data, deadline, canceled)
        except SshConnectionLost:
            # The final rename may have succeeded before the connection dropped.
            # Confirm publication before waiting for the result, without resubmitting.
            if self.session is None or self._read(ready, deadline, canceled, missing_ok=True) != ready_data:
                raise
        receipt = stage_file(directory, view, stage, 'result.json', attempt)
        data = self._read(receipt, deadline, canceled, missing_ok=True, wait=True)
        while data is None:
            if self.transport == 'shared':
                time.sleep(min(self.poll_seconds, self._remaining(deadline, canceled)))
            data = self._read(receipt, deadline, canceled, missing_ok=True, wait=True)
        result = json.loads(data)
        identity_fields = ('version', 'request_id', 'view', 'header')
        if attempt is not None:
            identity_fields += ('stage', 'attempt')
        if (not isinstance(result, dict) or
                any(result.get(key) != meta[key] for key in identity_fields)):
            raise ProtocolError('Response metadata does not match the request')
        if type(result.get('success')) is not bool:
            raise ProtocolError('Invalid exchange result status')
        if not result['success']:
            raise ServerError(str(result.get('error', 'Remote inference failed')))
        if stage == SAM:
            mask = self._read(stage_file(directory, view, stage, 'rx_mask.png', attempt), deadline, canceled)
            labels = read_png(mask, 'L')
            if not np.isin(labels, [0, 255]).all():
                raise ProtocolError('Invalid binary mask PNG')
            return dict(result['model'], mask=labels // 255)
        grasp_file = stage_file(directory, view, stage, 'rx_grasp_data.json', attempt)
        response = json.loads(self._read(grasp_file, deadline, canceled))
        if response.get('header') != header:
            raise ProtocolError('Grasp result frame or timestamp does not match the cloud')
        return response


def frame_header(header):
    return dict(frame_id=header.frame_id, stamp=dict(sec=header.stamp.sec, nanosec=header.stamp.nanosec))

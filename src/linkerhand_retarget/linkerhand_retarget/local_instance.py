"""Exclusive local ownership of resolved control topics in one ROS domain."""

from contextlib import ExitStack, contextmanager
import errno
import hashlib
import os
import select
import signal
import socket
import struct
import time


CONTROL_TOPICS = {
    "left": "/cb_left_hand_control_cmd",
    "right": "/cb_right_hand_control_cmd",
}


def control_topic_key(topics):
    return hashlib.sha256("\0".join(topics).encode()).hexdigest()


def ros_domain_id(context):
    get_domain_id = getattr(context, "get_domain_id", None)
    return get_domain_id() if get_domain_id else int(os.environ.get("ROS_DOMAIN_ID", "0"))


def _pidfd_syscall(number, *args):
    # Foxy ships Python 3.8 without pidfd wrappers. These syscall numbers apply
    # to its supported Linux amd64 and arm64 targets.
    import ctypes
    import platform

    if platform.machine() not in ("x86_64", "aarch64"):
        raise OSError(errno.ENOSYS, "pidfd requires Python 3.9+ on this architecture")
    libc = ctypes.CDLL(None, use_errno=True)
    result = libc.syscall(number, *args)
    if result < 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    return result


@contextmanager
def claim_local_instance(topics, *, domain=None):
    if domain is None:
        domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))

    with ExitStack() as sockets:
        for topic in sorted(set(topics)):
            identity = control_topic_key((topic,))
            address = f"\0linkerhand-retarget-{os.geteuid()}-{domain}-{identity}"
            owner = sockets.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
            deadline = time.monotonic() + 1.0
            while True:
                try:
                    owner.bind(address)
                    break
                except OSError as exc:
                    if exc.errno != errno.EADDRINUSE:
                        raise
                try:
                    stop_previous_instance(address)
                except ConnectionRefusedError:
                    # Another process may be between bind() and listen().
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(0.02)
                else:
                    owner.bind(address)
                    break
            owner.listen()
        yield


def stop_previous_instance(address):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
        peer.settimeout(1.0)
        peer.connect(address)
        credentials = peer.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
        pid, uid, _ = struct.unpack("3i", credentials)
        if uid != os.geteuid() or pid <= 1 or pid == os.getpid():
            raise RuntimeError("无法验证旧 handretarget 进程身份")

        try:
            if hasattr(os, "pidfd_open"):
                pidfd = os.pidfd_open(pid)
            else:
                pidfd = _pidfd_syscall(434, pid, 0)
        except ProcessLookupError:
            return
        try:
            print(f"正在停止旧 handretarget 进程（PID {pid}）", flush=True)
            try:
                if hasattr(signal, "pidfd_send_signal"):
                    signal.pidfd_send_signal(pidfd, signal.SIGTERM)
                else:
                    _pidfd_syscall(424, pidfd, signal.SIGTERM, 0, 0)
            except ProcessLookupError:
                return
            if not select.select([pidfd], [], [], 10.0)[0]:
                raise RuntimeError(f"旧 handretarget 进程（PID {pid}）未在 10 秒内退出")
        finally:
            os.close(pidfd)

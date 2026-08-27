"""Kernel RX timestamps reach Motor.get_state_stamp_ns().

Needs a virtual CAN interface (no hardware):

    sudo modprobe vcan
    sudo ip link add dev vcan0 type vcan
    sudo ip link set up vcan0

Skipped when vcan0 is absent.
"""

import socket
import struct
import time

import pytest

try:
    import openarm_can as oa
except ImportError:  # pragma: no cover - built wheel required
    oa = None


def _vcan_available() -> bool:
    try:
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.bind(("vcan0",))
        s.close()
        return True
    except OSError:
        return False


pytestmark = [
    pytest.mark.skipif(oa is None, reason="openarm_can wheel not built"),
    pytest.mark.skipif(not _vcan_available(), reason="vcan0 not configured"),
]

# A Damiao STATE reply: [id/status, q_hi, q_lo, dq_hi, dq_lo|tau_hi, tau_lo,
# t_mos, t_rotor]. Values are irrelevant here — only the stamp is under test.
_STATE_PAYLOAD = bytes([0x01, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 30, 25])
_RECV_ID = 0x11


def _send_state_frame() -> int:
    """Publish one state frame on vcan0; return realtime-ns just before."""
    tx = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    tx.bind(("vcan0",))
    frame = struct.pack("<IB3x8s", _RECV_ID, len(_STATE_PAYLOAD),
                        _STATE_PAYLOAD)
    before = time.clock_gettime_ns(time.CLOCK_REALTIME)
    tx.send(frame)
    tx.close()
    return before


def test_state_stamp_is_the_kernels_not_userspaces():
    arm = oa.OpenArm("vcan0", False)  # classic CAN on vcan
    arm.init_arm_motors([oa.MotorType.DM4310], [0x01], [_RECV_ID])
    motor = arm.get_arm().get_motors()[0]
    assert motor.get_state_stamp_ns() == 0  # never stamped yet

    before = _send_state_frame()
    time.sleep(0.005)  # let the frame sit in the socket queue: the stamp
    # must record ARRIVAL, not this drain moment
    arm.recv_all(1000)
    after = time.clock_gettime_ns(time.CLOCK_REALTIME)

    stamp = motor.get_state_stamp_ns()
    assert stamp != 0
    # Within the send/recv bracket, and BEFORE the deliberate 5 ms sleep
    # ended — i.e. the kernel's arrival time, not userspace's read time.
    assert before <= stamp <= after
    assert stamp - before < 2_000_000  # arrived within 2 ms of the send


def test_stamps_are_monotone_across_frames():
    arm = oa.OpenArm("vcan0", False)
    arm.init_arm_motors([oa.MotorType.DM4310], [0x01], [_RECV_ID])
    motor = arm.get_arm().get_motors()[0]
    stamps = []
    for _ in range(3):
        _send_state_frame()
        arm.recv_all(1000)
        stamps.append(motor.get_state_stamp_ns())
        time.sleep(0.002)
    assert stamps == sorted(stamps)
    assert len(set(stamps)) == 3  # each frame restamped

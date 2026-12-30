import threading
import time

import pytest

from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config

from tests.conftest import hex_payloads, new_virtual_channel, wait_until
from tests.slaves.piper_can_slave import PiperCanSlave

def _make_piper_arm(fw, channel):
    cfg = create_agx_arm_config(
        robot=ArmModel.PIPER,
        firmeware_version=fw,
        interface="virtual",
        channel=channel,
    )
    return AgxArmFactory.create_arm(cfg)


def _assert_send_only_flow(arm, device):
    arm.connect()
    joints = [0.0] * arm.joint_nums

    arm.set_speed_percent(100)
    arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.J)
    arm.set_installation_pos(arm.OPTIONS.INSTALLATION_POS.HORIZONTAL)
    arm.enable()
    arm.move_j(joints)
    arm.move_js(joints)
    arm.move_mit(1, p_des=0.0, v_des=0.0, kp=10.0, kd=0.8, t_ff=0.0)
    arm.disable()
    arm.disconnect()

    ok = wait_until(lambda: len(device.host_frames) >= 8)
    assert ok, "Timeout waiting for host command frames on virtual CAN"

    host_hex = hex_payloads(device.host_frames)
    assert host_hex
    assert all(len(x) <= 16 for x in host_hex)


@pytest.mark.parametrize("fw", [PiperFW.DEFAULT, PiperFW.V183, PiperFW.V188])
def test_piper_driver_demo_style_api_with_virtual_device(fw):
    channel = new_virtual_channel("ci_piper")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(fw, channel)
        _assert_send_only_flow(arm, device)
    finally:
        device.stop()


def test_piper_driver_extended_motion_and_safety_l2():
    channel = new_virtual_channel("ci_piper_ext")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        pose = [0.1, 0.0, 0.3, 0.0, 0.7853981633974483, 0.0]
        sp = [0.1, 0.0, 0.35, 0.0, 0.7853981633974483, 0.0]
        ep = [0.1, 0.0, 0.4, 0.0, 0.7853981633974483, 0.0]

        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.P)
        arm.move_p(pose)

        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.L)
        arm.move_l(pose)

        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.C)
        arm.move_c(sp, pose, ep)

        arm.electronic_emergency_stop()
        arm.reset()
        arm.disconnect()

        assert wait_until(lambda: len(device.host_frames) >= 10)
    finally:
        device.stop()


def test_piper_only_set_payload_smoke():
    channel = new_virtual_channel("ci_piper_payload")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        n0 = len(device.host_frames)
        assert arm.set_payload(arm.OPTIONS.PAYLOAD.EMPTY)
        assert wait_until(lambda: len(device.host_frames) > n0)
        acks = [f for f in device.device_frames if f.arbitration_id == 0x476]
        assert acks and acks[-1].data[0] == 0x77
        arm.disconnect()
    finally:
        device.stop()


@pytest.mark.parametrize("late_error", [False, True])
def test_delayed_workers_cannot_rejoin_after_reconnect(monkeypatch, late_error):
    channel = new_virtual_channel("ci_piper_reconnect")
    arm = _make_piper_arm(PiperFW.DEFAULT, channel)
    device = PiperCanSlave(channel=channel)
    reading = threading.Event()
    monitoring = threading.Event()
    release = threading.Event()
    ctx = arm._ctx
    callbacks = []

    def delayed_receive():
        reading.set()
        if not release.wait(5):
            raise TimeoutError("test did not release the reader")
        if late_error:
            raise OSError("old bus closed")

    def monitor():
        if not monitoring.is_set():
            monitoring.set()
            release.wait(5)

    device.start()
    try:
        monkeypatch.setattr(ctx.init_comm(), "recv", delayed_receive)
        ctx.register_data_monitor_fun(monitor)
        ctx.register_data_monitor_fun(lambda: callbacks.append(threading.current_thread()))
        arm.connect()
        assert reading.wait(2) and monitoring.wait(2)
        old_reader, old_monitor = ctx._read_th, ctx._monitor_th

        arm.disconnect(join_timeout=0)
        arm.connect()
        release.set()
        old_reader.join(1)
        old_monitor.join(1)
        assert not old_reader.is_alive()
        assert not old_monitor.is_alive()
        assert ctx._read_th.is_alive() and ctx._monitor_th.is_alive()
        assert wait_until(lambda: ctx._monitor_th in callbacks)
        assert old_monitor not in callbacks

        arm.set_speed_percent(100)
        assert wait_until(lambda: arm.get_joint_angles() is not None)
    finally:
        release.set()
        arm.disconnect()
        device.stop()


def test_piper_read_apis_with_virtual_feedback():
    channel = new_virtual_channel("ci_piper_read")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        # 发送一帧即可触发从机主动反馈，随后校验读取类 API。
        arm.set_speed_percent(100)
        assert wait_until(lambda: len(device.device_frames) > 0)

        ja = arm.get_joint_angles()
        fp = arm.get_flange_pose()
        st = arm.get_arm_status()
        ms = arm.get_motor_states(1)
        ds = arm.get_driver_states(1)
        es = arm.get_joint_enable_status(1)
        es_all = arm.get_joints_enable_status_list()

        assert ja is not None and len(ja.msg) == 6
        assert fp is not None and len(fp.msg) == 6
        assert st is not None
        assert ms is not None
        assert ds is not None
        assert isinstance(es, bool)
        assert isinstance(es_all, list) and len(es_all) == 6
        arm.disconnect()
    finally:
        device.stop()


def test_piper_leader_follower_apis_send_expected_frames():
    channel = new_virtual_channel("ci_piper_lf")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        n0 = len(device.host_frames)

        arm.set_leader_mode()
        arm.set_follower_mode()
        arm.move_leader_to_home()
        arm.move_leader_follower_to_home()
        arm.restore_leader_drag_mode()

        assert wait_until(lambda: len(device.host_frames) > n0)
        ids = {f.arbitration_id for f in device.host_frames[n0:]}
        assert 0x470 in ids
        assert 0x191 in ids
        arm.disconnect()
    finally:
        device.stop()


def test_piper_get_firmware_with_realistic_multiframe_hex():
    channel = new_virtual_channel("ci_piper_fw")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        # Piper 固件读取逻辑会参考当前通信 FPS，先触发一轮正常通信。
        arm.set_speed_percent(100)
        assert wait_until(lambda: arm.get_fps() > 0, timeout=1.0)
        fw = arm.get_firmware(timeout=1.0, min_interval=0.0)
        assert fw is not None
        assert fw["hardware_version"] == "H-V1.2-1"
        assert fw["motor_ratio_and_batch"] == "10"
        assert fw["node_type"] == "ARM_MC"
        assert fw["software_version"] == "S-V1.8-8"
        assert fw["production_date"] == "250925"
        assert fw["node_number"] == "15"
        arm.disconnect()
    finally:
        device.stop()


def test_piper_proprietary_apis_l2():
    channel = new_virtual_channel("ci_piper_private")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        arm.set_speed_percent(100)
        assert wait_until(lambda: arm.get_fps() > 0, timeout=1.0)

        # get_* 系列
        assert arm.get_joint_angle_vel_limits(1, timeout=1.0, min_interval=0.0) is not None
        assert arm.get_joint_acc_limits(1, timeout=1.0, min_interval=0.0) is not None
        assert arm.get_flange_vel_acc_limits(timeout=1.0, min_interval=0.0) is not None
        assert arm.get_crash_protection_rating(timeout=1.0, min_interval=0.0) is not None
        assert arm.get_joint_assistance_rating(timeout=1.0, min_interval=0.0) is not None

        # set_* 系列
        assert arm.calibrate_joint(1, timeout=1.0)
        assert arm.clear_joint_error(1, timeout=1.0)
        assert arm.set_joint_angle_vel_limits(1, timeout=1.0)
        assert arm.set_joint_acc_limits(1, timeout=1.0)
        assert arm.set_flange_vel_acc_limits(timeout=1.0)
        assert arm.set_crash_protection_rating(1, 0, timeout=1.0)
        assert arm.set_joint_assistance_rating(1, 3, timeout=1.0)
        assert arm.set_flange_vel_acc_limits_to_default(timeout=1.0)
        assert arm.set_joint_angle_vel_acc_limits_to_default(timeout=1.0)
        assert arm.set_links_vel_acc_period_feedback(enable=True, timeout=1.0)

        ids = {f.arbitration_id for f in device.device_frames}
        assert {0x473, 0x47C, 0x478, 0x47B, 0x488, 0x476}.issubset(ids)
        arm.disconnect()
    finally:
        device.stop()


def test_piper_driver_virtual_can_cpv_move_get_set_and_scaling():
    channel = new_virtual_channel("ci_piper_cpv")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.CPV)
        assert wait_until(
            lambda: any(
                f.arbitration_id == 0x151 and len(f.data) >= 2 and f.data[1] == 0x05
                for f in device.host_frames
            ),
            timeout=1.0,
        )

        pos = 0.12345
        arm.move_cpv_pos(1, pos)
        got_pos = arm.get_cpv_pos(1, timeout=1.0, min_interval=0.0)
        assert got_pos is not None
        assert abs(got_pos - pos) < 1e-4

        vel = -0.02
        arm.move_cpv_vel(6, vel)
        got_sp = arm.get_cpv_vel(6, timeout=1.0, min_interval=0.0)
        assert got_sp is not None
        assert abs(got_sp - vel) < 1e-6

        start = len(device.host_frames)
        assert arm.set_cpv_acc(3, 1.25, timeout=1.0)
        set_frames = [
            f for f in device.host_frames[start:]
            if f.arbitration_id == 0x183 and bytes(f.data[1:3]) == b"ac"
        ]
        assert any(f.data[0] == 0x77 for f in set_frames)
        assert not any(f.data[0] == 0x72 for f in set_frames)
        acc = arm.get_cpv_acc(3, timeout=1.0, min_interval=0.0)
        assert acc is not None and abs(acc - 1.25) < 1e-6

        cpv_ids = {f.arbitration_id for f in device.device_frames if 0x181 <= f.arbitration_id <= 0x186}
        assert cpv_ids, "expected CPV TX/RX on 0x181–0x186"
        arm.disconnect()
    finally:
        device.stop()


def test_piper_driver_virtual_can_cpv_invalid_joint_and_timeout():
    channel = new_virtual_channel("ci_piper_cpv_err")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.CPV)

        with pytest.raises(ValueError):
            arm.get_cpv_pos(7, timeout=0.1, min_interval=0.0)

        device._cpv_reply_enabled = False
        assert arm.get_cpv_pos(1, timeout=0.05, min_interval=0.0) is None
        arm.disconnect()
    finally:
        device.stop()


def test_piper_driver_virtual_can_mode_ctrl_duplicate_throttle():
    channel = new_virtual_channel("ci_piper_mode_throttle")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()

        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.CPV)
        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.CPV)
        assert wait_until(
            lambda: any(f.arbitration_id == 0x151 for f in device.host_frames),
            timeout=1.0,
        )
        host_151 = [f for f in device.host_frames if f.arbitration_id == 0x151]
        assert len(host_151) == 1

        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.J)
        assert wait_until(
            lambda: len([f for f in device.host_frames if f.arbitration_id == 0x151]) >= 2,
            timeout=1.0,
        )
        host_151 = [f for f in device.host_frames if f.arbitration_id == 0x151]
        assert len(host_151) == 2
        assert len(host_151[-1].data) >= 2 and host_151[-1].data[1] == 0x01

        time.sleep(0.11)  # > 0x151 default repeat interval (100ms)
        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.J)
        assert wait_until(
            lambda: len([f for f in device.host_frames if f.arbitration_id == 0x151]) >= 3,
            timeout=1.0,
        )
        host_151 = [f for f in device.host_frames if f.arbitration_id == 0x151]
        assert len(host_151) == 3
        arm.disconnect()
    finally:
        device.stop()


def test_piper_driver_virtual_can_cpv_host_tx_ids_cover_joints():
    channel = new_virtual_channel("ci_piper_cpv_ids")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        arm.set_motion_mode(arm.OPTIONS.MOTION_MODE.CPV)
        n0 = len(device.host_frames)
        for ji in range(1, 7):
            arm.get_cpv_pp(ji, timeout=1.0, min_interval=0.0)
        ids = {
            f.arbitration_id
            for f in device.host_frames[n0:]
            if 0x181 <= f.arbitration_id <= 0x186
        }
        assert ids == {0x181, 0x182, 0x183, 0x184, 0x185, 0x186}
        arm.disconnect()
    finally:
        device.stop()


def test_piper_driver_virtual_can_cpv_each_public_api_once():
    channel = new_virtual_channel("ci_piper_cpv_all")
    device = PiperCanSlave(channel=channel)
    device.start()
    try:
        arm = _make_piper_arm(PiperFW.DEFAULT, channel)
        arm.connect()
        arm.set_motion_mode("cpv")
        to = 1.0
        mi = 0.0

        arm.move_cpv_pos(1, 0.02)
        assert arm.get_cpv_pos(1, timeout=to, min_interval=mi) is not None

        arm.move_cpv_vel(2, -0.03)
        assert arm.get_cpv_vel(2, timeout=to, min_interval=mi) is not None

        assert arm.set_cpv_acc(3, 1.05, timeout=to)
        assert arm.get_cpv_acc(3, timeout=to, min_interval=mi) is not None

        assert arm.set_cpv_dcc(4, 1.06, timeout=to)
        assert arm.get_cpv_dcc(4, timeout=to, min_interval=mi) is not None

        assert arm.set_cpv_cv(5, 0.42, timeout=to)
        assert arm.get_cpv_cv(5, timeout=to, min_interval=mi) is not None

        assert arm.set_cpv_pp(6, 1.15, timeout=to)
        assert arm.get_cpv_pp(6, timeout=to, min_interval=mi) is not None

        assert arm.set_cpv_kp(1, 0.88, timeout=to)
        assert arm.get_cpv_kp(1, timeout=to, min_interval=mi) is not None

        assert arm.set_cpv_ki(2, 0.21, timeout=to)
        assert arm.get_cpv_ki(2, timeout=to, min_interval=mi) is not None

        arm.disconnect()
    finally:
        device.stop()

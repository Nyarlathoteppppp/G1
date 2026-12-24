"""Camera file, time stamps, exposure and the camera process. The hardware is replaced by simple models."""
import threading
import time
import types
from dataclasses import replace

import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.runtime import contract
from realtime.runtime.camera import CameraProcess, describe
from realtime.runtime.links import Link, ask
from realtime.sensors.camera import V4L2, ExposureControl, FrameClock, RawFrame, fit_radtan
from realtime.sensors.camera_file import format_camera, load_camera, named_camera, parse_camera, save_camera
from realtime.sensors.types import CameraModel
from realtime.synchronization.clock import ClockEstimator


# ---- file ------------------------------------------------------------------------------------------------------
def test_camera_file_keeps_every_value(tmp_path):
    cam = named_camera("forward", (1280, 800))
    cam = CameraModel("front", 1280, 800, cam.K + [[0.3, 0, 1.2], [0, -0.4, 2.2], [0, 0, 0]], np.array([-0.055, 0.065, 1e-4, -2e-4, -0.021]), "radtan",
                      cam.T_imu_cam @ make(g1.rpy(0.01, -0.02, 0.03), [0.01, 0.02, -0.01]), -0.0123, 0.016)
    save_camera(tmp_path / "c.toml", cam, {"driver": "v4l2", "device": '/dev/"x"', "exposure": [0.0002, 0.005], "publish": 10, "on": True}, "two\nlines")
    back, source = load_camera(tmp_path / "c.toml")
    assert (back.name, back.width, back.height, back.model) == ("front", 1280, 800, "radtan")
    for a, b in ((back.K, cam.K), (back.D, cam.D), (back.T_imu_cam, cam.T_imu_cam)):
        np.testing.assert_allclose(a, b, atol=2e-9)
    assert (back.time_offset, back.readout_time) == (-0.0123, 0.016)
    assert source == {"driver": "v4l2", "device": '/dev/"x"', "exposure": [0.0002, 0.005], "publish": 10, "on": True}
    assert named_camera(str(tmp_path / "c.toml")).name == "front"


BASE = """
size = [640, 480]
intrinsics = [340.0, 340.0, 319.5, 239.5]
[pose]
frame = "torso"
axes = "body"
xyz = [0.075, 0.0, 0.40]
rpy = [0.0, 0.2617993878, 0.0]
"""


def test_the_table_of_the_depth_pictures_stays_in_the_file(tmp_path):
    source = {"driver": "realsense", "fps": 30, "color": False, "depth": {"size": [848, 480], "fps": 15}}
    save_camera(tmp_path / "c.toml", named_camera("factory", (640, 480)), source)
    assert load_camera(tmp_path / "c.toml")[1] == source


def test_a_pose_from_the_drawing_equals_the_built_in_camera():
    np.testing.assert_allclose(parse_camera(BASE)[0].T_imu_cam, g1.forward_camera(640, 480).T_imu_cam, atol=1e-9)
    lidar = parse_camera(BASE.replace('"torso"', '"lidar"').replace("0.075, 0.0, 0.40", "0, 0, 0").replace("0.2617993878", "0.0").replace('"body"', '"optical"'))[0]
    np.testing.assert_allclose(lidar.T_imu_cam, inv(g1.T_LIDAR_IMU), atol=1e-12)


@pytest.mark.parametrize("old, new, message", [
    ("size", "sizes", "unknown keys"), ("rpy", "rpz", "unknown keys"), ("340.0, 340.0", "3.40, 3.40", "do not fit"), ("319.5", "919.5", "do not fit"),
    ("rpy = [0.0, 0.2617993878, 0.0]", "quat_xyzw = [0, 0, 0, 2]", "not a rotation"), ("rpy = [0.0, 0.2617993878, 0.0]", "", "either rpy or quat_xyzw"),
    ("[pose]", 'time_offset = -12.0\n[pose]', "not in seconds"), ("[pose]", 'model = "fisheye"\n[pose]', "model must be"),
    ("[pose]", 'model = "radtan"\ndistortion = [0.1]\n[pose]', "4 or 5"), ("0.075, 0.0, 0.40", "0.075, nan, 0.40", "finite")])
def test_mistakes_in_the_file_are_reported(tmp_path, old, new, message):
    assert old in BASE
    (tmp_path / "c.toml").write_text(BASE.replace(old, new, 1))
    with pytest.raises(ValueError, match=message):
        load_camera(tmp_path / "c.toml")


# ---- lens ------------------------------------------------------------------------------------------------------
def test_inverse_distortion_is_converted():
    import cv2

    K, D = np.array([[640.0, 0, 641], [0, 638.0, 402], [0, 0, 1]]), np.array([-0.055, 0.065, 0.0004, -0.0003, -0.021])
    v, u = np.mgrid[0:799:12j, 0:1279:16j]
    pixels = np.stack([u.ravel(), v.ravel()], 1)
    rays = np.c_[cv2.undistortPoints(pixels[:, None], K, D, criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-12)).reshape(-1, 2), np.ones(len(pixels))]
    got, error = fit_radtan(pixels, rays, K)
    np.testing.assert_allclose(got, D, atol=1e-6)
    assert error < 1e-3


# ---- time ------------------------------------------------------------------------------------------------------
def arrivals(n: int, rng, transport: float, fps: float = 30.0):
    """True middle of the exposure of the first row, and an arrival with the delays of a busy computer."""
    t = 100.0 + np.arange(n) / fps
    late = transport + rng.exponential(0.002, n) + (rng.random(n) < 0.05) * rng.uniform(0, 0.06, n)
    return t, t + 0.0025 + late


def test_stamps_follow_the_clock_of_the_camera_and_not_the_arrival():
    rng = np.random.default_rng(0)
    t, a = arrivals(1200, rng, 0.012)
    device = (t - 90.0) * (1 + 40e-6) + 5000.0                      # its own zero, 40 ppm fast
    absolute = t + rng.normal(0, 0.0006, len(t))                    # the SDK: right on average, not smooth
    clock = FrameClock(30.0, readout=0.016)
    got = np.array([clock(RawFrame(None, a[i], i, device[i], "device", 0.005, absolute=absolute[i])) for i in range(len(t))])
    error = got - (t + 0.008)
    assert clock.source == "device" and 0.010 < clock.late < 0.018
    assert np.abs(error[100:]).max() < 0.0010 and np.diff(error[100:]).std() < 0.0001
    assert np.std(a - t) > 0.005                                    # what the arrival would have given


def test_a_clock_that_is_set_back_a_little_is_followed():
    """It looks like a longer transport at first, too short a step to start anew. After two windows nothing older may count."""
    for step in (-0.3, 0.3):
        clock, rng, error = ClockEstimator(window=5.0), np.random.default_rng(0), {}
        for t in np.arange(0.0, 40.0, 0.1):
            error[round(t, 1)] = clock.update(t + (step if t >= 15 else 0.0), t + 0.004 + rng.exponential(0.004)) - t
        e = np.array([v for t, v in error.items() if 5 < t < 15 or t > 25.2])
        assert clock.resets == 0 and 0.003 < e.min() and e.max() < 0.01


def test_without_the_sdk_time_a_constant_transport_remains():
    rng = np.random.default_rng(1)
    t, a = arrivals(1200, rng, 0.012)
    clock = FrameClock(30.0)
    error = np.array([clock(RawFrame(None, a[i], i, t[i] - 77.0, "device")) for i in range(len(t))]) - t
    assert 0.012 < error[-300:].mean() < 0.017 and np.ptp(error[-300:]) < 0.0008


def test_without_metadata_the_frame_count_smooths_the_arrival():
    rng = np.random.default_rng(2)
    t, a = arrivals(1500, rng, 0.012, fps=29.97)
    keep = rng.random(len(t)) > 0.1                                 # lost frames
    clock = FrameClock(30.0)
    error = np.array([clock(RawFrame(None, a[i], i, exposure=0.005)) - t[i] for i in range(len(t)) if keep[i]])
    assert clock.source == "arrival"
    assert np.ptp(error[600:]) < 0.004 < np.ptp((a - t)[600:]) / 5


# ---- exposure --------------------------------------------------------------------------------------------------
def scene(light: float, exposure: float, gain: float) -> np.ndarray:
    x = np.linspace(0.2, 1.0, 640 * 480).reshape(480, 640) * light * exposure / 0.005 * gain / 16
    return np.repeat((255 * np.clip(x, 0, 1) ** (1 / 2.2)).astype(np.uint8)[..., None], 3, 2)


@pytest.mark.parametrize("light, exposure, gain", [(0.25, (0.004, 0.005), (16, 20)), (0.04, (0.005, 0.005), (60, 128)), (6.0, (0.0002, 0.0004), (16, 16)), (0.0005, (0.005, 0.005), (128, 128))])
def test_exposure_settles_within_the_limits(light, exposure, gain):
    c, changes = ExposureControl(), 0
    for k in range(300):
        changed = c.update(scene(light, c.exposure, c.gain), k / 30)
        changes += changed and k > 200
    assert exposure[0] <= c.exposure <= exposure[1] and gain[0] <= c.gain <= gain[1]
    assert changes == 0                                             # no hunting
    if light > 0.001:
        assert abs(c.measure(scene(light, c.exposure, c.gain)) / c.target - 1) < 0.2


# ---- process ---------------------------------------------------------------------------------------------------
class Fake:
    """30 Hz camera that is unplugged after `life` frames."""
    fps = 30.0

    def __init__(self, cam, life=10**9, shape=None):
        self.shape, self.life, self.n, self.settings, self.closed = shape or (cam.height, cam.width, 3), life, 0, [], False

    def set_exposure(self, exposure, gain):
        self.settings.append((exposure, gain))

    def read(self, timeout):
        self.n += 1
        if self.n > self.life:
            raise RuntimeError("unplugged")
        time.sleep(1 / self.fps)
        t = time.monotonic()
        return RawFrame(np.full(self.shape, 107, np.uint8), t, self.n, t - 0.01, "device", 0.005, absolute=t - 0.01)

    def close(self):
        self.closed = True


def test_camera_process_publishes_stamped_images_and_opens_the_camera_again():
    prefix, cam = f"cam{time.monotonic_ns()}_", named_camera("forward", (64, 48))
    cameras, tries = [], []

    def opener(model, source):
        tries.append(time.monotonic())
        if len(tries) in (1, 3):
            raise OSError("not there")
        cameras.append(Fake(model, 12 if not cameras else 10**9))
        return cameras[-1]

    p, link, stop, seen = CameraProcess(cam, {"publish": 15}, 0, prefix, opener), Link(contract.IMAGE.format(0), prefix=prefix, check=0.02), threading.Event(), []
    worker = threading.Thread(target=p.run, args=(stop,))
    worker.start()
    try:
        end = time.monotonic() + 8
        while time.monotonic() < end and len(seen) < 25:
            m = link.read()
            if m is not None:
                seen.append(m[0])
            time.sleep(0.002)
        status = ask("camera_0", {"do": "status"}, prefix=prefix)
    finally:
        stop.set(), worker.join(), p.close(), link.close()
    assert len(seen) == 25 and len(cameras) == 2 and cameras[0].closed and len(tries) == 4
    assert all(abs(h["arrival"] - h["t"] - 0.01) < 0.004 and h["camera"] == "forward" and h["exposure"] == 0.005 and h["brightness"] == 0 for h in seen)
    gaps = np.diff([h["t"] for h in seen])
    assert np.median(gaps) == pytest.approx(2 / 30, abs=0.01)       # every second frame
    assert status["ok"] and status["open"] and status["stamps"] == "device" and status["events"]["opened"] == 2
    assert tries[3] - tries[2] > 0.4                                # does not hammer at a missing camera


class FakeDepth:
    """Looks from 1.2 m height straight down at a floor with a 10 cm high step, 15 Hz, dead after `life` pictures."""
    fps, scale, K = 15.0, 0.001, np.array([[425.0, 0, 423.5], [0, 425.0, 239.5], [0, 0, 1]])
    T_cam_depth = make(rot("z", np.pi / 2), [0.0, 0.015, 0.002])

    def __init__(self, life=10**9, fault="silent"):
        self.n, self.life, self.fault = 0, life, fault

    def read(self, timeout):
        self.n += 1
        if self.n > self.life:
            if self.fault == "unforeseen":
                raise ValueError("an error that no driver should raise")
            time.sleep(timeout)
            return None
        time.sleep(1 / self.fps)
        t, z = time.monotonic(), np.full((480, 848), 1200, np.uint16)
        z[:, 424:] = 1100
        return RawFrame(z, t, self.n, t - 0.02, "device", 0.004, absolute=t - 0.02)


def watch(p, kind, seconds, until=lambda seen: False):
    link, stop, seen = Link(kind, prefix=p.prefix, check=0.02), threading.Event(), []
    worker = threading.Thread(target=p.run, args=(stop,))
    worker.start()
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until(seen):
            m = link.read()
            if m is not None:
                seen.append(m)
            time.sleep(0.002)
        return seen, ask("camera_0", {"do": "status"}, prefix=p.prefix)
    finally:
        stop.set(), worker.join(), link.close()


def test_depth_pictures_are_published_as_points_of_the_imu_frame():
    cam = replace(named_camera("factory", (64, 48)), T_imu_cam=make(rot("y", 0.7), [0.1, -0.02, 0.3]))

    def opener(model, source):
        c = Fake(model)
        c.depth = FakeDepth()
        return c

    p = CameraProcess(cam, {"depth": {"fps": 15}}, 0, f"cam{time.monotonic_ns()}_", opener)
    try:
        seen, status = watch(p, contract.NEAR, 5, lambda s: len(s) >= 6)
        images = p.slot.age()
    finally:
        p.close()
    assert len(seen) == 6 and images < 1 and status["open"] and status["depth"]["stamps"] == "device"
    X = cam.T_imu_cam @ FakeDepth.T_cam_depth                       # of the lens that sees depth, not of the colour lens
    for head, points in seen:
        assert head["arrival"] - head["t"] == pytest.approx(0.02, abs=0.004) and points.dtype == np.float32
        np.testing.assert_allclose(head["lens"], X[:3, 3], atol=1e-6)
        z = transform(inv(X), points.astype(float))[:, 2]
        assert len(z) > 6000 and set(np.round(z, 3)) == {1.1, 1.2}
    assert np.median(np.diff([h["t"] for h, _ in seen])) == pytest.approx(1 / 15, abs=0.01)


@pytest.mark.parametrize("fault", ["silent", "unforeseen"])
def test_a_camera_may_be_used_for_depth_alone(fault):
    cam, cameras = named_camera("factory", (64, 48)), []

    def opener(model, source):
        cameras.append(Fake(model))
        cameras[-1].read = lambda timeout: pytest.fail("there is no colour stream")
        cameras[-1].depth = FakeDepth(4 if len(cameras) == 1 else 10**9, fault)
        return cameras[-1]

    p = CameraProcess(cam, {"color": False, "depth": {"fps": 15}}, 0, f"cam{time.monotonic_ns()}_", opener)
    try:
        seen, status = watch(p, contract.NEAR, 8, lambda s: len(s) >= 7)
        with pytest.raises(FileNotFoundError):
            contract.slot(contract.IMAGE.format(0), prefix=p.prefix)
    finally:
        p.close()
    assert len(seen) == 7 and len(cameras) == 2 and cameras[0].closed          # it stood still after four pictures and was opened again
    assert status["events"]["opened"] == 2 and status["depth"]["image_age"] < 1


def test_an_image_of_another_size_is_never_published():
    cam, prefix = named_camera("forward", (64, 48)), f"cam{time.monotonic_ns()}_"
    p = CameraProcess(cam, {}, 0, prefix, lambda c, s: Fake(c, shape=(24, 32, 3)))
    try:
        assert not any(p.step() for _ in range(3))
        assert "instead of" in p.problem and p.slot.read() is None
    finally:
        p.close()


def test_v4l2_uses_the_kernel_stamp_and_refuses_another_resolution():
    import cv2

    class Capture:
        def __init__(self, size):
            self.values, self.size = {}, size

        def isOpened(self): return True
        def release(self): pass
        def grab(self): return True
        def retrieve(self): return True, np.zeros((48, 64, 3), np.uint8)
        def set(self, key, value): self.values[key] = value
        def get(self, key):
            return {cv2.CAP_PROP_FRAME_WIDTH: self.size[0], cv2.CAP_PROP_FRAME_HEIGHT: self.size[1], cv2.CAP_PROP_POS_MSEC: (time.monotonic() - 0.02) * 1e3}[key]

    cam = named_camera("forward", (64, 48))
    c = V4L2(cam, {}, Capture((64, 48)))
    c.set_exposure(0.004, 20)
    f = c.read(0.1)
    assert f.clock == "host" and f.arrival - f.stamp == pytest.approx(0.022, abs=0.003) and c.capture.values[cv2.CAP_PROP_EXPOSURE] == 40
    with pytest.raises(OSError, match="instead of"):
        V4L2(cam, {}, Capture((32, 24)))


# ---- RealSense SDK, with its software device ------------------------------------------------------------------
def test_realsense_driver_with_a_software_device(tmp_path):
    rs = pytest.importorskip("pyrealsense2")
    device = rs.software_device()
    device.register_info(rs.camera_info.serial_number, "0815")
    device.register_info(rs.camera_info.name, "Software D455")
    sensor = device.add_sensor("RGB Camera")
    s = rs.video_stream()
    s.type, s.index, s.uid, s.width, s.height, s.fps, s.bpp, s.fmt = rs.stream.color, 0, 0, 640, 480, 30, 3, rs.format.bgr8
    i = rs.intrinsics()
    i.width, i.height, i.fx, i.fy, i.ppx, i.ppy, i.model, i.coeffs = 640, 480, 385.0, 384.5, 321.0, 241.5, rs.distortion.inverse_brown_conrady, [-0.055, 0.065, 0.0004, -0.0003, -0.021]
    s.intrinsics = i
    profile = sensor.add_video_stream(s)
    sensor.add_option(rs.option.exposure, rs.option_range(), True)
    def no_depth():
        raise RuntimeError("Could not find requested sensor type!")

    owner = types.SimpleNamespace(first_color_sensor=lambda: sensor, first_depth_sensor=no_depth, get_info=device.get_info, supports=device.supports)      # it does not find sensors by kind

    from realtime.sensors.camera import RealSense

    c = RealSense(named_camera("forward", (640, 480)), {"fps": 30}, owner)
    try:
        K, D, error = c.intrinsics()
        assert (K[0, 0], K[1, 1], K[0, 2], K[1, 2]) == pytest.approx((385.0, 384.5, 321.0, 241.5)) and error < 0.1
        u = rs.rs2_deproject_pixel_to_point(profile.as_video_stream_profile().get_intrinsics(), [40.0, 30.0], 1.0)
        import cv2

        np.testing.assert_allclose(cv2.projectPoints(np.array([u]), np.zeros(3), np.zeros(3), K, D)[0].ravel(), [40, 30], atol=0.1)
        image = np.arange(640 * 480 * 3, dtype=np.uint32).reshape(480, 640, 3).astype(np.uint8)
        now, wall = time.monotonic(), time.time()
        f = rs.software_video_frame()
        f.pixels, f.stride, f.bpp, f.frame_number, f.profile = image, 640 * 3, 3, 7, profile.as_video_stream_profile()
        f.timestamp, f.domain = (wall - 0.010) * 1e3, rs.timestamp_domain.global_time
        sensor.set_metadata(rs.frame_metadata_value.frame_timestamp, 5_000_000)
        sensor.set_metadata(rs.frame_metadata_value.sensor_timestamp, 5_000_000 - 2_500)
        sensor.on_video_frame(f)
        got = c.read(1.0)
        assert got is not None and got.number == 7 and got.clock == "device" and np.array_equal(got.image, image)
        assert got.stamp == pytest.approx(4.9975) and got.exposure == pytest.approx(0.005) and got.absolute == pytest.approx(now - 0.0125, abs=0.002)
        assert c.read(0.02) is None
    finally:
        c.close()
    with pytest.raises(OSError, match="no depth stream"):
        RealSense(named_camera("forward", (640, 480)), {"fps": 30, "depth": {}}, owner)
    text = describe(str(tmp_path / "front.toml"), size=(640, 480), device=owner)
    cam, source = load_camera(tmp_path / "front.toml")
    assert "depth" not in source
    assert "Software D455" in text and source["serial"] == "0815" and cam.model == "radtan" and cam.K[0, 0] == pytest.approx(385.0)
    with pytest.raises(SystemExit, match="exists"):
        describe(str(tmp_path / "front.toml"), device=owner)


def test_realsense_depth_with_a_software_device(tmp_path):
    rs = pytest.importorskip("pyrealsense2")
    device = rs.software_device()
    device.register_info(rs.camera_info.serial_number, "0816")
    device.register_info(rs.camera_info.name, "Software D435I")
    color, stereo = device.add_sensor("RGB Camera"), device.add_sensor("Stereo Module")

    def stream(sensor, kind, uid, size, fps, bpp, fmt, f):
        s, i = rs.video_stream(), rs.intrinsics()
        i.width, i.height, i.fx, i.fy, i.ppx, i.ppy, i.model, i.coeffs = *size, f, f, size[0] / 2 - 0.5, size[1] / 2 - 0.5, rs.distortion.none, [0.0] * 5
        s.type, s.index, s.uid, s.width, s.height, s.fps, s.bpp, s.fmt, s.intrinsics = kind, 0, uid, *size, fps, bpp, fmt, i
        return sensor.add_video_stream(s)

    seen = stream(color, rs.stream.color, 0, (640, 480), 30, 3, rs.format.bgr8, 385.0)
    stream(stereo, rs.stream.depth, 1, (640, 360), 30, 2, rs.format.z16, 320.0)
    depth = stream(stereo, rs.stream.depth, 2, (848, 480), 15, 2, rs.format.z16, 426.0)
    stereo.add_read_only_option(rs.option.depth_units, 0.001)
    x = rs.extrinsics()
    R = rot("x", 0.01)[:3, :3]
    x.rotation, x.translation = R.T.ravel().tolist(), [0.015, 0.0002, -0.0001]            # the SDK stores columns
    depth.register_extrinsics_to(seen, x)
    owner = types.SimpleNamespace(first_color_sensor=lambda: color, first_depth_sensor=lambda: stereo, get_info=device.get_info, supports=device.supports)

    from realtime.sensors.camera import RealSense

    c = RealSense(named_camera("factory", (640, 480)), {"fps": 30, "color": False, "depth": {"size": [848, 480], "fps": 15}}, owner)
    try:
        d = c.depth
        assert (d.fps, d.scale) == (15.0, pytest.approx(0.001)) and (d.K[0, 0], d.K[0, 2], d.K[1, 2]) == (426.0, 423.5, 239.5)
        np.testing.assert_allclose(d.T_cam_depth, make(R, [0.015, 0.0002, -0.0001]), atol=1e-6)
        z = np.arange(848 * 480, dtype=np.uint32).reshape(480, 848).astype(np.uint16)
        f = rs.software_video_frame()
        f.pixels, f.stride, f.bpp, f.frame_number, f.profile, f.depth_units = z, 848 * 2, 2, 3, depth.as_video_stream_profile(), 0.001
        f.timestamp, f.domain = time.time() * 1e3, rs.timestamp_domain.global_time
        stereo.set_metadata(rs.frame_metadata_value.frame_timestamp, 7_000_000)
        stereo.set_metadata(rs.frame_metadata_value.sensor_timestamp, 7_000_000 - 4_000)
        stereo.on_video_frame(f)
        got = d.read(1.0)
        assert got.number == 3 and got.image.dtype == np.uint16 and np.array_equal(got.image, z) and got.stamp == pytest.approx(6.996)
        assert d.read(0.02) is None
    finally:
        c.close()
    describe(str(tmp_path / "head.toml"), size=(640, 480), mount="factory", device=owner)
    assert load_camera(tmp_path / "head.toml")[1]["depth"] == {"size": [848, 480], "fps": 15}
    describe(str(tmp_path / "front.toml"), size=(640, 480), mount="forward", device=owner)
    assert "depth" not in load_camera(tmp_path / "front.toml")[1]          # it looks over the place before the feet


def test_a_second_depth_camera_is_refused_at_the_start(tmp_path):
    from realtime.runtime.app import one_depth_camera

    names = []
    for name in ("head", "front"):
        names.append(str(tmp_path / f"{name}.toml"))
        save_camera(names[-1], named_camera("forward"), {"driver": "realsense", "depth": {"fps": 15}} if name == "head" else {"driver": "realsense"})
    one_depth_camera([*names, "forward"])
    save_camera(names[1], named_camera("forward"), {"driver": "realsense", "depth": {"fps": 15}})
    with pytest.raises(SystemExit, match="front.toml.*head.toml|head.toml.*front.toml"):
        one_depth_camera(names)

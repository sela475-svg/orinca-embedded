"""
카메라 프레임 소스 (LiveKit publish 용 RGBA 프레임 공급).

livekit_agent.py / livekit_publisher.py 가 공용으로 쓴다.

CAM_SRC:
  test       numpy 합성 패턴. 카메라/GStreamer 불필요 → 파이프라인 검증용
  libcamera  Pi CSI 카메라(ov5647 등). gst-launch 서브프로세스로 RGBA 수신 (권장)
  v4l2       USB 웹캠. cv2.VideoCapture(dev, CAP_V4L2). opencv 필요
  gst        GStreamer 파이프라인을 opencv 로. GStreamer 지원 opencv 필요
"""

import logging
import os
import shlex
import subprocess
import time

import numpy as np

log = logging.getLogger("pi.camera")


class FrameSource:
    """read() -> (ok, rgba_ndarray[H,W,4] uint8 | None). blocking 이면 스레드에서 호출."""
    blocking = False

    def read(self):
        raise NotImplementedError

    def release(self):
        pass


class TestSource(FrameSource):
    """카메라 없이 움직이는 패턴 생성 (검증용)."""
    blocking = False

    def __init__(self, w, h):
        self.w, self.h, self.i = w, h, 0
        self.gx = np.linspace(0, 255, w, dtype=np.uint8)[None, :]
        self.gy = np.linspace(0, 255, h, dtype=np.uint8)[:, None]

    def read(self):
        i = self.i
        self.i += 1
        rgba = np.empty((self.h, self.w, 4), dtype=np.uint8)
        rgba[..., 0] = (i * 3) % 256
        rgba[..., 1] = np.broadcast_to(self.gx, (self.h, self.w))
        rgba[..., 2] = np.broadcast_to(self.gy, (self.h, self.w))
        rgba[..., 3] = 255
        x = (i * 8) % self.w
        lo, hi = max(0, x - 4), min(self.w, x + 4)
        rgba[:, lo:hi, :3] = 255
        return True, rgba


class GstSource(FrameSource):
    """
    gst-launch 서브프로세스 stdout 에서 RGBA 프레임을 읽는다 (opencv 불필요).
    Pi CSI 카메라(ov5647) 는 format=NV12 를 명시해야 ISP 처리 스트림이 나온다.
    """
    blocking = True

    def __init__(self, w, h, fps, pipeline=None):
        self.w, self.h = w, h
        self.frame_size = w * h * 4
        pipeline = pipeline or os.environ.get("CAM_PIPELINE") or (
            f"libcamerasrc ! video/x-raw,width={w},height={h},framerate={fps}/1,format=NV12 ! "
            f"videoconvert ! video/x-raw,format=RGBA ! fdsink fd=1")
        log.info("GStreamer 파이프라인: %s", pipeline)
        args = ["gst-launch-1.0", "-q"] + shlex.split(pipeline)
        self.proc = subprocess.Popen(
            args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        time.sleep(0.3)
        if self.proc.poll() is not None:
            err = self.proc.stderr.read().decode("utf-8", "replace")[-400:]
            raise RuntimeError(f"gst-launch 시작 실패: {err.strip()}")

    def read(self):
        buf = bytearray()
        while len(buf) < self.frame_size:
            chunk = self.proc.stdout.read(self.frame_size - len(buf))
            if not chunk:
                return False, None
            buf += chunk
        rgba = np.frombuffer(bytes(buf), dtype=np.uint8).reshape(self.h, self.w, 4)
        return True, rgba

    def release(self):
        try:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        except Exception:
            pass


def _cv_has_gstreamer(cv2) -> bool:
    for line in cv2.getBuildInformation().splitlines():
        if "GStreamer" in line:
            return "YES" in line
    return False


class CvSource(FrameSource):
    """OpenCV VideoCapture 기반 (v4l2=USB웹캠, gst=파이프라인)."""
    blocking = True

    def __init__(self, mode, w, h, fps, device):
        import cv2
        self.cv2 = cv2
        self.w, self.h = w, h
        if mode == "v4l2":
            self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
        else:  # gst
            if not _cv_has_gstreamer(cv2):
                raise RuntimeError(
                    "이 opencv 는 GStreamer 미지원. CAM_SRC=libcamera 를 쓰거나 "
                    "`sudo apt install python3-opencv` 후 시스템 python 으로 실행하세요.")
            pipeline = os.environ.get("CAM_PIPELINE") or (
                f"libcamerasrc ! video/x-raw,width={w},height={h},framerate={fps}/1,format=NV12 ! "
                f"videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1")
            log.info("GStreamer(opencv) 파이프라인: %s", pipeline)
            self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            raise RuntimeError(f"카메라 열기 실패 (mode={mode}, device={device})")

    def read(self):
        ok, bgr = self.cap.read()
        if not ok or bgr is None:
            return False, None
        rgba = self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGBA)
        if rgba.shape[1] != self.w or rgba.shape[0] != self.h:
            rgba = self.cv2.resize(rgba, (self.w, self.h))
        return True, rgba

    def release(self):
        try:
            self.cap.release()
        except Exception:
            pass


def open_source(cam_src: str, w: int, h: int, fps: int, device: str = "/dev/video0") -> FrameSource:
    cam_src = (cam_src or "test").lower()
    if cam_src == "test":
        log.info("프레임 소스: TEST 패턴 (카메라 불필요)")
        return TestSource(w, h)
    if cam_src == "libcamera":
        log.info("프레임 소스: libcamera (GStreamer 서브프로세스)")
        return GstSource(w, h, fps)
    log.info("프레임 소스: %s (device=%s)", cam_src, device)
    return CvSource(cam_src, w, h, fps, device)

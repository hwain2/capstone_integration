"""
Jetson Orin Nano + Raspberry Pi Camera Module 3 (IMX708) 영상 받기

  Arducam 드라이버를 설치하면 카메라는 NVIDIA Argus(nvarguscamerasrc) 로만 열림
  → OpenCV 에 GStreamer 파이프라인 문자열을 넘겨서 연다 (JetPack 의 OpenCV 는 GStreamer 지원)

  센서 모드 선택이 중요:
    2304x1296 @ 최대 55fps : 2x2 비닝, 전체 화각(66°) 유지  ← 우리가 쓰는 모드
    1536x864  @ 최대 90fps : 가운데 잘라낸(crop) 모드 → 화각이 좁아짐. 하방 카메라엔 쓰지 말 것
    4608x2592 @ 14fps      : 정지 사진용
  → 2304x1296 으로 받아서 GPU(nvvidconv)에서 1152x648 흑백으로 줄여 CPU 부하를 낮춤
     (태그 검출·VO 모두 흑백이면 충분. Arducam ISP 의 색 틀어짐(자홍색)도 흑백이면 무관)

단독 실행 (설치 후 동작 확인):
  python3 camera_jetson.py              # 5초간 fps 측정 + 사진 저장 + 초점 선명도 점수
"""
import threading
import time

import cv2


class LatestFrame:
    """
    영상 소스를 별도 스레드로 계속 읽고 '가장 최신 프레임'만 넘겨줌 (짐벌 RTSP 용)
      YOLO 가 영상 속도보다 느리면 cv2.VideoCapture 버퍼에 프레임이 밀려 점점 과거 화면을 보게 됨
      → 밀린 프레임은 버리고, 도착 시각(t_arrival)을 같이 알려줘서 지연 보정이 맞게 함
    """

    def __init__(self, cap):
        self.cap = cv2.VideoCapture(cap) if isinstance(cap, str) else cap
        self.frame, self.t_new, self.t_arrival, self.stop = None, 0.0, None, False
        self.cv = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while not self.stop:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.05); continue
            with self.cv:
                self.frame, self.t_new = f, time.time()
                self.cv.notify_all()

    def read(self, timeout=1.0):
        with self.cv:
            last = self.t_arrival or 0.0
            if not self.cv.wait_for(lambda: self.t_new > last, timeout):
                return False, None
            self.t_arrival = self.t_new
            return True, self.frame

    def release(self):
        self.stop = True; self.cap.release()


def gst_pipeline(sensor_id=0, cap_w=2304, cap_h=1296, fps=30, out_w=1152, out_h=648, gray=True):
    fmt = "GRAY8" if gray else "BGRx"
    tail = "appsink drop=1 max-buffers=1 sync=false" if gray else \
        "videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1 sync=false"
    return (f"nvarguscamerasrc sensor-id={sensor_id} ! "
            f"video/x-raw(memory:NVMM),width={cap_w},height={cap_h},framerate={fps}/1 ! "
            f"nvvidconv ! video/x-raw,width={out_w},height={out_h},format={fmt} ! {tail}")


USB_CAM_DEV = "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_1080P_Low_Light_UC684-video-index0"


def usb_pipeline(device=USB_CAM_DEV, width=1280, height=720, fps=30, gray=True, cap_w=1920, cap_h=1080):
    """
    USB(UVC) 카메라 (Arducam 1080P Low Light UC684, /dev/video0) 용 GStreamer 파이프라인
      MJPEG cap_w x cap_h @fps 로 받아 jpegdec(CPU) 로 풀고, 흑백 width x height 로 줄여 넘김
      2026-12-03 실측: 1280x720 을 카메라에서 바로 받으면 세션마다 화질이 달라짐 (선명도 470~1700, 태그 인식 0~95%)
        → 1920x1080(센서 원본)으로 받아 직접 축소하면 일정 (선명도 ~950, 인식 97~100%). 화각은 같음 (캘리브레이션 그대로)
      YUYV 원본은 10 fps 이하라 MJPEG 사용. nvjpegdec 는 jpegdec 보다 느려서(16 fps) 안 씀
      device 는 by-id 경로 → USB 순서가 바뀌어도 같은 카메라를 엶
    """
    fmt = "GRAY8" if gray else "BGR"
    return (f"v4l2src device={device} ! image/jpeg,width={cap_w},height={cap_h},framerate={fps}/1 ! "
            f"jpegdec ! videoconvert ! video/x-raw,format={fmt} ! videoscale ! video/x-raw,width={width},height={height} ! "
            f"appsink drop=1 max-buffers=1 sync=false")

def open_camera(source, warmup_frames=10):
    """
    source 가 정수/파일 경로면 일반 VideoCapture, GStreamer 파이프라인('!' 포함)이면 GStreamer 로 연다
    """
    if isinstance(source, str) and "!" in source:      # GStreamer 파이프라인 (CSI nvarguscamerasrc / USB v4l2src)
        if "v4l2src" in source:
            # USB Arducam UC684: 잠깐(5 s)이라도 쉬었다 처음 열면 항상 흐린 영상(선명도 ~150)으로 열리고 태그 인식 0% 가 자주 나옴.
            # 닫자마자 다시 열면 항상 선명(~230, 인식 85~100%) (2026-12-03 실측 5/5회) → 한 번 열어 몇 프레임 읽고 닫은 뒤 다시 연다
            warm = cv2.VideoCapture(source, cv2.CAP_GSTREAMER)
            for _ in range(warmup_frames):
                warm.read()
            warm.release()
        cap = cv2.VideoCapture(source, cv2.CAP_GSTREAMER)
    else:
        cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise RuntimeError(f"카메라를 열 수 없음: {source}\n"
                           "  - Jetson 이면: OpenCV 가 GStreamer 지원으로 빌드됐는지 "
                           "(python3 -c \"import cv2;print(cv2.getBuildInformation())\" | grep GStreamer)\n"
                           "  - gst-launch-1.0 로 파이프라인만 먼저 확인해 볼 것 (CAMERA_SETUP.md 6단계)")
    return cap


def sharpness(gray):
    """초점 선명도 점수 (라플라시안 분산). 같은 장면에서 클수록 선명"""
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


if __name__ == "__main__":
    pipe = usb_pipeline()
    print("파이프라인:", pipe)
    cap = open_camera(pipe)
    n, t0, last = 0, time.time(), None
    while time.time() - t0 < 5:
        ok, f = cap.read()
        if ok:
            n += 1; last = f
    cap.release()
    if last is None:
        raise SystemExit("프레임을 하나도 못 받음")
    g = last if last.ndim == 2 else cv2.cvtColor(last, cv2.COLOR_BGR2GRAY)
    cv2.imwrite("cam_test.png", g)
    print(f"수신 {n / 5:.1f} fps, 해상도 {g.shape[1]}x{g.shape[0]}, 선명도 점수 {sharpness(g):.0f} → cam_test.png 저장")

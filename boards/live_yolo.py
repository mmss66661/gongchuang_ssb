"""Local webcam and teammate YOLO preview. This process does not access serial ports."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from urllib.parse import urlsplit

import cv2
from vision_server import Detector, MODEL


PAGE = Path(__file__).with_name('live_yolo.html')


class Preview:
    def __init__(self, index, threshold):
        self.index = index
        self.threshold = threshold
        self.detector = Detector(MODEL)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.enabled = threading.Event()
        self.enabled.set()
        self.jpeg = None
        self.info = {'state': 'opening', 'frame': 0}
        self.thread = threading.Thread(target=self.run, name='camera-yolo', daemon=True)

    def state(self, name, detail=''):
        with self.lock:
            self.info.update(state=name, detail=detail)

    def open_camera(self):
        backend = cv2.CAP_DSHOW if sys.platform == 'win32' else cv2.CAP_V4L2
        capture = cv2.VideoCapture(self.index, backend)
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        capture.set(cv2.CAP_PROP_FPS, 30)
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        return capture

    def run(self):
        while not self.stop.is_set():
            if not self.enabled.wait(.15):
                self.state('paused')
                continue
            capture = None
            previous = None
            try:
                self.state('opening')
                capture = self.open_camera()
                if not capture.isOpened():
                    raise RuntimeError('摄像头无法打开，检查是否被其他程序占用。')
                while self.enabled.is_set() and not self.stop.is_set():
                    ok, frame = capture.read()
                    if not ok or frame is None:
                        raise RuntimeError('未读到摄像头画面。')
                    if frame.shape[:2] != (720, 1280):
                        raise RuntimeError(f'实际分辨率为 {frame.shape[1]}×{frame.shape[0]}，需要 1280×720。')
                    small = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
                    result = self.detector.infer(small, 'arm', self.threshold)
                    for detection in result['boxes']:
                        x, y, w, h = (round(v) for v in detection['box'])
                        caption = f"{detection['label']} {detection['score']:.0%}"
                        cv2.rectangle(small, (x, y), (x + w, y + h), (110, 245, 105), 2)
                        cv2.putText(small, caption, (x, max(y - 6, 15)),
                                    cv2.FONT_HERSHEY_SIMPLEX, .48, (40, 175, 70), 1, cv2.LINE_AA)
                    encoded, jpeg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 91])
                    if not encoded:
                        continue
                    now = time.monotonic()
                    rate = round(1 / max(now - previous, .001), 1) if previous is not None else None
                    previous = now
                    with self.lock:
                        self.jpeg = jpeg.tobytes()
                        self.info = dict(state='live', detail='', frame=self.info['frame'] + 1,
                                         capture='1280×720', infer_ms=result['ms'], fps=rate,
                                         detections=result['boxes'])
            except (RuntimeError, cv2.error) as error:
                self.enabled.clear()
                self.state('error', str(error))
                # Retain the error until the user explicitly opens the camera again.
                if capture is not None:
                    capture.release()
                    capture = None
                while not self.stop.is_set() and not self.enabled.wait(.15):
                    pass
            finally:
                if capture is not None:
                    capture.release()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def local(self):
        port = self.server.server_port
        host = self.headers.get('Host', '')
        if host in {f'127.0.0.1:{port}', f'localhost:{port}'} and (
            self.headers.get('Origin', f'http://{host}') == f'http://{host}'
        ):
            return True
        self.send_error(403)
        return False

    def reply(self, data, kind='application/json'):
        if isinstance(data, dict):
            data = json.dumps(data, ensure_ascii=False).encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not self.local():
            return
        path = urlsplit(self.path).path
        if path == '/':
            return self.reply(PAGE.read_bytes(), 'text/html; charset=utf-8')
        preview = self.server.preview
        with preview.lock:
            info, jpeg = dict(preview.info), preview.jpeg
        if path == '/status':
            return self.reply(info)
        if path == '/frame.jpg' and jpeg is not None:
            return self.reply(jpeg, 'image/jpeg')
        self.send_error(404)

    def do_POST(self):
        if not self.local():
            return
        path = urlsplit(self.path).path
        preview = self.server.preview
        if path == '/pause':
            preview.enabled.clear()
        elif path == '/resume':
            preview.enabled.set()
        else:
            return self.send_error(404)
        return self.reply({'ok': True})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--port', type=int, default=18766)
    parser.add_argument('--confidence', type=float, default=.25)
    args = parser.parse_args()
    if not .05 <= args.confidence <= .95:
        parser.error('--confidence 必须在 0.05 和 0.95 之间')
    preview = Preview(args.camera, args.confidence)
    with ThreadingHTTPServer(('127.0.0.1', args.port), Handler) as server:
        server.preview = preview
        preview.thread.start()
        print(f'http://127.0.0.1:{args.port}/', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            preview.stop.set()
            preview.enabled.set()
            preview.thread.join(timeout=3)


if __name__ == '__main__':
    main()

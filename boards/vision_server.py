"""Local-only inference for frames rendered by the vehicle simulator. No serial or camera access."""
import argparse
import hashlib
import json
import mimetypes
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

import cv2
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parent
MODEL = ROOT.parent / '.local-vision' / 'yolov8n_merged.onnx'
LABELS = ('black', 'blue', 'green', 'lightblue', 'red', 'yellow', 'ring_1', 'ring_2', 'ring_3')
PAGES = {'整车运动仿真.html', '整车解算台.html'}
CAD = {'GC_Rear.step', 'GC_Wheel76.step', 'Rear_preview.png', 'Wheel_preview.png'}
ASSETS = {'three.min.js', 'assembly.js', 'motion.js', 'viewer.js', 'rear.js', 'wheel76.js',
          'field.js', 'arena.js', 'qr452.js'}

class Detector:
    def __init__(self, path):
        self.digest = hashlib.sha256(path.read_bytes()).hexdigest()
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = 3
        opt.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), opt, providers=['CPUExecutionProvider'])
        meta = self.session.get_inputs()[0]
        if meta.shape != [1,3,640,640] or self.session.get_outputs()[0].shape != [1,13,8400]:
            raise ValueError('Expected YOLOv8 640x640 / nine classes')
        self.name = meta.name
        self.qr = cv2.QRCodeDetector()
        self.guard = threading.Lock()

    def infer(self, bgr, camera, threshold):
        h, w = bgr.shape[:2]
        # Both simulated streams are 640 pixels wide. Keep the native pixels, with centered padding.
        if (w,h) != (640,360 if camera=='arm' else 480):
            raise ValueError('unexpected camera frame size')
        begin = time.perf_counter()
        with self.guard:
            if camera == 'qr':
                text, _, _ = self.qr.detectAndDecode(bgr)
                result = dict(qr=text, boxes=[], backend='OpenCV QR')
            else:
                dy = (640-h)//2
                padded = cv2.copyMakeBorder(bgr,dy,dy,0,0,cv2.BORDER_CONSTANT,value=(114,114,114))
                blob = cv2.dnn.blobFromImage(padded,1/255.,(640,640),swapRB=True)
                raw = self.session.run(None, {self.name:blob})[0]
                result = dict(boxes=decode(raw,dy,w,h,threshold), backend='ONNX Runtime CPU')
        result['ms'] = round((time.perf_counter()-begin)*1000,1)
        return result

def decode(raw,dy,w,h,threshold):
    rows = raw[0].T
    labels = np.argmax(rows[:,4:],axis=1)
    score = rows[np.arange(len(rows)),4+labels]
    out = []
    for i,name in enumerate(LABELS):
        pick = (labels==i) & (score>=threshold)
        if not pick.any():
            continue
        cx,cy,bw,bh = rows[pick,:4].T
        x0 = np.clip(cx-bw*.5,0,w)
        y0 = np.clip(cy-dy-bh*.5,0,h)
        x1 = np.clip(cx+bw*.5,0,w)
        y1 = np.clip(cy-dy+bh*.5,0,h)
        ok = (x1>x0)&(y1>y0)
        if not ok.any():
            continue
        boxes = np.column_stack([x0,y0,x1-x0,y1-y0])[ok].tolist()
        conf = score[pick][ok].tolist()
        for j in np.asarray(cv2.dnn.NMSBoxes(boxes,conf,threshold,.45),dtype=int).flatten():
            out.append(dict(label=name,score=round(conf[j],4),box=[round(x,1) for x in boxes[j]]))
    return sorted(out,key=lambda b:-b['score'])[:40]

class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def local(self):
        hosts = {f'{name}:{self.server.server_port}' for name in ('127.0.0.1','localhost')}
        if self.headers.get('Host') not in hosts or self.headers.get('Origin','http://'+self.headers['Host']) != 'http://'+self.headers['Host']:
            self.send_error(403)
            return False
        return True

    def reply(self, data, mime='application/json'):
        if not isinstance(data,bytes):
            data = json.dumps(data,allow_nan=False).encode()
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not self.local(): return
        route = unquote(urlsplit(self.path).path)
        if route == '/api/model':
            return self.reply(dict(model=MODEL.name,sha256=self.server.detector.digest,labels=LABELS))
        path = route[1:] if route!='/' else '整车运动仿真.html'
        if path not in PAGES and path not in {'sim/'+f for f in ASSETS} and path not in {'rear/'+f for f in CAD}:
            return self.send_error(404)
        file = ROOT/path
        if not file.is_file(): return self.send_error(404)
        mime = 'text/javascript; charset=utf-8' if file.suffix=='.js' else mimetypes.guess_type(path)[0]
        self.reply(file.read_bytes(),mime or 'application/octet-stream')

    def do_POST(self):
        if not self.local(): return
        if self.path!='/api/frame':return self.send_error(404)
        try:
            camera = self.headers.get('X-Scene-Camera')
            threshold = float(self.headers.get('X-Confidence','.25'))
            if camera not in ('arm','qr') or not .05<=threshold<=.95:raise ValueError()
            h = 360 if camera=='arm' else 480
            size = 640*h*4
            if self.headers.get('Content-Type')!='application/octet-stream' or int(self.headers.get('Content-Length','0'))!=size:
                raise ValueError()
            self.connection.settimeout(4)
            rgba = np.frombuffer(self.rfile.read(size),dtype=np.uint8).reshape(h,640,4)
            frame = cv2.cvtColor(rgba,cv2.COLOR_RGBA2BGR)
            self.reply(self.server.detector.infer(frame,camera,threshold))
        except (ValueError,cv2.error):
            self.send_error(400,'Invalid frame')
        except (ConnectionError,TimeoutError):
            return

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=18765)
    parser.add_argument('--open',action='store_true')
    args=parser.parse_args()
    detector=Detector(MODEL)
    with ThreadingHTTPServer(('127.0.0.1',args.port),Handler) as server:
        server.detector=detector
        print(f'http://127.0.0.1:{server.server_port}/#field  {detector.digest}',flush=True)
        if args.open:
            webbrowser.open(f'http://127.0.0.1:{server.server_port}/#field')
        server.serve_forever()

if __name__=='__main__':
    main()

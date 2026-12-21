"""No cameras or robot needed. Run with .local-vision/Scripts/python tests/vision_test.py"""
from pathlib import Path
import sys
import json
import numpy as np
import cv2
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'boards'))
from vision_server import Detector, MODEL, ROOT, decode

raw=np.zeros((1,13,8400),np.float32)
raw[0,:4,:3]=np.array([[100,101,100],[200,200,200],[50,50,50],[36,36,36]])
raw[0,4,:2]=[.95,.85]
raw[0,6,2]=.77
boxes=decode(raw,140,640,360,.25)
assert len(boxes)==2 and boxes[0]['label']=='black' and boxes[1]['label']=='green'
assert boxes[0]['box']==[75.,42.,50.,36.]
det=Detector(MODEL)
assert det.digest=='d058aedc8ae68a4f82a39afe49f708e0987a5e46d4502ac7c203d391b6fc81e8'
blank=np.full((360,640,3),114,np.uint8)
assert not det.infer(blank,'arm',.25)['boxes']
target=np.full((480,640,3),255,np.uint8)
data=json.loads((ROOT/'sim'/'qr452.js').read_text().split('=',1)[1].strip().rstrip(';'))
assert len(data)==20
# 80 mm at the nominal 229 mm stand-off projects to about 145 px on the side camera.
for code,rows in data.items():
    assert len(rows)==29 and all(len(r)==29 and set(r)<=set('01') for r in rows)
    qr=np.array([[0 if c=='1' else 255 for c in row] for row in rows],np.uint8)
    target[89:234,247:392]=cv2.resize(qr,(145,145),interpolation=cv2.INTER_NEAREST)[:,:,None]
    assert det.infer(target,'qr',.25)['qr']==code,code
print('PASS model SHA-256, ONNX CPU, letterbox, per-class NMS and 20 QR codes')

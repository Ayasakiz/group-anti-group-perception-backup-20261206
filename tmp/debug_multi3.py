import json, sys
from pathlib import Path
import cv2, numpy as np

ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
sys.path.insert(0, str(ROOT / "src/assoc_tracker_dual/scripts")); sys.path.insert(0, "/tmp")
from assoc_tracker_core import Detection
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker
from multi_assoc_tracker_cpp import MultiAssocTracker as Cpp

video = ROOT / "vds/18.mp4"; detjson = ROOT / "output/autotrack/detections/18.json"
det_frames = json.loads(detjson.read_text())["frames"]
params = MultiAssocParams()
py = MultiAssocTracker(params); cpp = Cpp(vars(params))
cap = cv2.VideoCapture(str(video))
W = int(cap.get(3)); H = int(cap.get(4))

def dump(t):
    return sorted((int(x.id), int(x.state), x.has_box,
                   None if not x.has_box else tuple(round(float(v),2) for v in x.current_box_xywh()))
                  for x in t.tracks)

for f in range(90):
    ok, img = cap.read()
    if not ok: break
    dets = [Detection(xmin=d[0],ymin=d[1],xmax=d[2],ymax=d[3],confidence=d[4],cls=int(d[5])) for d in det_frames[f]]
    py.step(img, dets, image_center=(W/2,H/2)); cpp.step(img, dets, image_center=(W/2,H/2))
    a, b = dump(py), dump(cpp)
    if a != b:
        print(f"--- frame {f}: dets={len(dets)} py_tracks={len(a)} cpp_tracks={len(b)}")
        print("  py :", a)
        print("  cpp:", b)
        break
    if f % 20 == 0:
        print(f"frame {f}: tracks={len(a)} dets={len(dets)}")

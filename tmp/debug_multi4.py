import json, sys
from pathlib import Path
import cv2, numpy as np

ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
sys.path.insert(0, str(ROOT / "src/assoc_tracker_dual/scripts")); sys.path.insert(0, "/tmp")
from assoc_tracker_core import Detection
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker
from multi_assoc_tracker_cpp import MultiAssocTracker as Cpp

det_frames = json.loads((ROOT/"output/autotrack/detections/18.json").read_text())["frames"]
params = MultiAssocParams()
py = MultiAssocTracker(params); cpp = Cpp(vars(params))
cap = cv2.VideoCapture(str(ROOT/"vds/18.mp4")); W=int(cap.get(3)); H=int(cap.get(4))

def py_cands():
    return sorted((tuple(round(float(v),2) for v in c.box), c.idle_frames,
                   sum(1 for h in c.hit_history if h), int(c.cls))
                  for c in py.candidates)

def cpp_cands():
    return sorted((tuple(round(float(v),2) for v in c["box"]), c["idle"], c["hits"], c["cls"])
                  for c in cpp._debug_candidates())

for f in range(75):
    ok, img = cap.read()
    if not ok: break
    dets = [Detection(xmin=d[0],ymin=d[1],xmax=d[2],ymax=d[3],confidence=d[4],cls=int(d[5])) for d in det_frames[f]]
    py.step(img, dets, image_center=(W/2,H/2)); cpp.step(img, dets, image_center=(W/2,H/2))
    a, b = py_cands(), cpp_cands()
    if a != b:
        print(f"--- frame {f}: dets={len(dets)} py={len(a)} cpp={len(b)}")
        for x in a: print("  py ", x)
        for x in b: print("  cpp", x)
        break
    if f % 10 == 0:
        print(f"frame {f}: candidates={len(a)} dets={len(dets)}")

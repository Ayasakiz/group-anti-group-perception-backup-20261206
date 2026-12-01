import json, sys
from pathlib import Path
import cv2
ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
sys.path.insert(0, str(ROOT / "src/assoc_tracker_dual/scripts")); sys.path.insert(0, "/tmp")
from assoc_tracker_core import Detection
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker
from multi_assoc_tracker_cpp import MultiAssocTracker as Cpp
det_frames = json.loads((ROOT/"output/autotrack/detections/18.json").read_text())["frames"]
params = MultiAssocParams()
py = MultiAssocTracker(params); cpp = Cpp(vars(params))
cap = cv2.VideoCapture(str(ROOT/"vds/18.mp4")); W=int(cap.get(3)); H=int(cap.get(4))
for f in range(68):
    ok, img = cap.read()
    dets = [Detection(xmin=d[0],ymin=d[1],xmax=d[2],ymax=d[3],confidence=d[4],cls=int(d[5])) for d in det_frames[f]]
    py.step(img, dets, image_center=(W/2,H/2)); cpp.step(img, dets, image_center=(W/2,H/2))
    if f in (65,66,67):
        A = sorted((tuple(round(float(v),1) for v in c.box), sum(1 for h in c.hit_history if h), c.idle_frames) for c in py.candidates)
        B = sorted((tuple(round(float(v),1) for v in c["box"]), c["hits"], c["idle"]) for c in cpp._debug_candidates())
        print(f"== frame {f}: dets={len(dets)} py_tracks={len(py.tracks)} cpp_tracks={len(cpp.tracks)}")
        print("  only py :", [x for x in A if x not in B])
        print("  only cpp:", [x for x in B if x not in A])

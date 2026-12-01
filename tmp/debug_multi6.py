import json, sys
from pathlib import Path
import cv2
ROOT = Path("/mnt/d/1Projects/group-anti-group-perception")
sys.path.insert(0, str(ROOT / "src/assoc_tracker_dual/scripts")); sys.path.insert(0, "/tmp")
from assoc_tracker_core import Detection
from multi_assoc_tracker_core import MultiAssocParams, MultiAssocTracker
from multi_assoc_tracker_cpp import MultiAssocTracker as Cpp

det_frames = json.loads((ROOT/"output/autotrack/detections/18.json").read_text())["frames"]
cap = cv2.VideoCapture(str(ROOT/"vds/18.mp4")); W=int(cap.get(3)); H=int(cap.get(4))

for label, tweak in (("hist_on", {}), ("hist_off", {"w_hist": 0.0, "gate_hist_dist": 1.0})):
    params = MultiAssocParams()
    for k, v in tweak.items(): setattr(params, k, v)
    py = MultiAssocTracker(params); cpp = Cpp(vars(params))
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    first = None
    for f in range(100):
        ok, img = cap.read()
        if not ok: break
        dets = [Detection(xmin=d[0],ymin=d[1],xmax=d[2],ymax=d[3],confidence=d[4],cls=int(d[5])) for d in det_frames[f]]
        py.step(img, dets, image_center=(W/2,H/2)); cpp.step(img, dets, image_center=(W/2,H/2))
        a = sorted((int(t.id), int(t.state), tuple(round(float(v),2) for v in t.current_box_xywh())) for t in py.tracks if t.has_box)
        b = sorted((int(t.id), int(t.state), tuple(round(float(v),2) for v in t.current_box_xywh())) for t in cpp.tracks if t.has_box)
        if a != b and first is None:
            first = f
    print(f"{label}: first divergence at frame {first}")

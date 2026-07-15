from pathlib import Path
import sys
from ultralytics import YOLO


def main():
    model = YOLO("/home/ubuntu/catkin_ws/src/yolov10_ros/weights/yolov10s.pt")

    engine_path = model.export(
        format="engine",
        imgsz=(704, 1280),
        int8=True,
        dynamic=True,
        data=Path("/home/ubuntu/yolov5/Anti-UAV-SUM-datsets_sampled_1500/uav.yaml"),
        fraction=0.5,
        simplify=True,
    )

    print(engine_path)


if __name__ == "__main__":
    main()

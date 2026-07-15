BASE=/data1/code/xy/datasets/wurenyuan/测试视频

find "$BASE" -name "*.mp4" ! -name "*_detected.mp4" | while read v; do
  echo "Processing $v"
  python predict.py \
  --weights /data1/code/xy/tph-yolov5/runs/train/tphv5l_lizheng_copyPaste/weights/best.pt \
  --source "$v" \
  --imgsz 1920 \
  --conf-thres 0.2 \
  --iou-thres 0.45 \
  --conf-win 5 \
  --conf-avg-thres 0.2 \
  --iou-track 0.1 \
  --no-show \
  --device 0
done
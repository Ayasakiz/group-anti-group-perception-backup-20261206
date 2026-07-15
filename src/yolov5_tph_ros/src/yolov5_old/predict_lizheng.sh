BASE=/home/datang/xy/datasets/lizheng_nolabel

find "$BASE" -name "*.mp4" ! -name "*_detected.mp4" | while read v; do
  echo "Processing $v"
  python predict.py \
  --weights /home/datang/xy/tph-yolov5/runs/train/tphv5l_lizheng3/weights/best.pt \
  --source "$v" \
  --imgsz 1920 \
  --conf-win 5 \
  --conf-avg-thres 0.3 \
  --iou-track 0.5 \
  --no-show \
  --device 2
done
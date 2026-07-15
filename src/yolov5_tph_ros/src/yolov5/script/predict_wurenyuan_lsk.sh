BASE=/data1/code/xy/datasets/wurenyuan/测试视频

find "$BASE" \( \
  -name "吊运1.mov" -o \
  -name "p600往返2.mov" -o \
  -name "放舱完整.mov" \
\) | while read v; do
    echo "Processing $v"
    python predict.py \
      --weights /data1/code/xy/tph-yolov5/runs/train/tphv5l_lizheng_lsk/weights/best.pt \
      --source "$v" \
      --imgsz 1920 \
      --conf-thres 0.15 \
      --iou-thres 0.45 \
      --conf-win 5 \
      --conf-avg-thres 0.15 \
      --iou-track 0.1 \
      --no-show \
      --device 2 \
      --output /data1/code/xy/datasets/wurenyuan/测试视频/detected_lsk
done
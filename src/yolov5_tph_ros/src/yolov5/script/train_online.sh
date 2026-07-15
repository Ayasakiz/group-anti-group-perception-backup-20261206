python extract_objects.py --data data/lizheng.yaml --save-dir extracted_objects
python train_online.py \
    --video-path path/to/video.mp4 \
    --object-dir extracted_objects \
    --weights yolov5s.pt \
    --freeze "0,1,10" \
    --epochs 5
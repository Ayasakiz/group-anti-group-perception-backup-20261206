export WANDB_MODE=disabled

python train.py \
  --img 640 \
  --adam \
  --batch 20 \
  --epochs 200 \
  --patience 40 \
  --data data/baji_merged.yaml \
  --weights yolov5l.pt \
  --hy data/hyps/hyp.VisDrone.yaml \
  --cfg models/yolov5l-tph-plus.yaml \
  --name tphv5l_baji_mul \
  --device '3,4' 
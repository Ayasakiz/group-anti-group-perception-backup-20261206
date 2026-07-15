export WANDB_MODE=disabled
export CUDA_VISIBLE_DEVICES=2,3
python train.py \
  --img 1080 \
  --adam \
  --batch 16 \
  --epochs 200 \
  --patience 50 \
  --freeze 0 \
  --data data/lizheng.yaml \
  --weights yolov5l.pt \
  --hy data/hyps/hyp.VisDrone.yaml \
  --cfg models/yolov5l-tph-wtconv.yaml \
  --name tphv5l_lizheng_wtconv \
  --device '2,3'
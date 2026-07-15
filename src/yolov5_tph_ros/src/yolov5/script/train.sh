export WANDB_MODE=disabled
export CUDA_VISIBLE_DEVICES=2,3
python train.py \
  --img 1080 \
  --adam \
  --batch 24 \
  --epochs 250 \
  --patience 50 \
  --freeze 0 \
  --data data/lizheng.yaml \
  --weights yolov5l.pt \
  --hy data/hyps/hyp.VisDrone.yaml \
  --cfg models/yolov5l-tph-plus.yaml \
  --name tphv5l_lizheng_copyPaste \
  --device '2,3'
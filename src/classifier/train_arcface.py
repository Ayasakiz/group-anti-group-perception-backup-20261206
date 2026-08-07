"""
度量学习增强的开放集识别训练脚本。

Loss = CrossEntropyLoss + alpha * CompactnessLoss [+ ArcFace margin]

用法:
    python train_arcface.py --data-dir data_baji --img-size 64 --epochs 50 --batch-size 128
    python train_arcface.py --data-dir data_baji --use-arcface --arc-m 0.50
"""

import argparse
import shutil
import random
import time
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.optim import AdamW
from torch.optim.lr_scheduler import CosineAnnealingLR
from torch.utils.data import DataLoader
from torchvision import datasets, transforms

from model_arcface import RobustInterceptorNet, compactness_loss, repulsion_loss


def set_seed(seed: int) -> None:
    random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)


def accuracy_from_logits(logits: torch.Tensor, labels: torch.Tensor) -> float:
    preds = logits.argmax(dim=1)
    correct = (preds == labels).sum().item()
    total = labels.size(0)
    return correct / max(total, 1)


def run_one_epoch(
    model, loader, ce_criterion, optimizer, device,
    use_arcface: bool, compact_weight: float, repulsion_weight: float,
    repulsion_margin: float, positive_label: int,
):
    model.train()
    total_loss = 0.0
    total_correct = 0
    total_samples = 0

    for images, labels in loader:
        images = images.to(device, non_blocking=True)
        labels = labels.to(device, non_blocking=True)

        optimizer.zero_grad(set_to_none=True)

        logits, norm_feat = model(images)

        # 1. 分类 Loss
        if use_arcface:
            arc_logits = model.arcface_logits(norm_feat, labels)
            loss = ce_criterion(arc_logits, labels)
        else:
            loss = ce_criterion(logits, labels)

        # 2. Compactness Loss（正样本内聚惩罚）
        if compact_weight > 0:
            loss_compact = compactness_loss(norm_feat, labels, positive_label)
            loss = loss + compact_weight * loss_compact

        # 3. Repulsion Loss（负样本远离正样本中心）
        if repulsion_weight > 0:
            loss_repel = repulsion_loss(norm_feat, labels, positive_label, repulsion_margin)
            loss = loss + repulsion_weight * loss_repel

        loss.backward()
        optimizer.step()

        batch_size = labels.size(0)
        total_loss += loss.item() * batch_size
        # 准确率用 logits（非 arcface logits）计算
        total_correct += (logits.argmax(dim=1) == labels).sum().item()
        total_samples += batch_size

    return total_loss / max(total_samples, 1), total_correct / max(total_samples, 1)


@torch.no_grad()
def evaluate(model, loader, ce_criterion, device):
    model.eval()
    total_loss = 0.0
    total_correct = 0
    total_samples = 0

    for images, labels in loader:
        images = images.to(device, non_blocking=True)
        labels = labels.to(device, non_blocking=True)

        logits, norm_feat = model(images)
        loss = ce_criterion(logits, labels)

        batch_size = labels.size(0)
        total_loss += loss.item() * batch_size
        total_correct += (logits.argmax(dim=1) == labels).sum().item()
        total_samples += batch_size

    return total_loss / max(total_samples, 1), total_correct / max(total_samples, 1)


@torch.no_grad()
def test_evaluate_detailed(model, loader, ce_criterion, device, class_names):
    model.eval()
    total_loss = 0.0
    total_correct = 0
    total_samples = 0
    all_preds = []
    all_labels = []

    for images, labels in loader:
        images = images.to(device, non_blocking=True)
        labels = labels.to(device, non_blocking=True)

        logits, norm_feat = model(images)
        loss = ce_criterion(logits, labels)

        batch_size = labels.size(0)
        total_loss += loss.item() * batch_size
        preds = logits.argmax(dim=1)
        total_correct += (preds == labels).sum().item()
        total_samples += batch_size

        all_preds.extend(preds.cpu().tolist())
        all_labels.extend(labels.cpu().tolist())

    all_preds = torch.tensor(all_preds)
    all_labels = torch.tensor(all_labels)

    num_classes = len(class_names)

    cm = torch.zeros(num_classes, num_classes, dtype=torch.int64)
    for t, p in zip(all_labels, all_preds):
        cm[t.long(), p.long()] += 1

    tp = cm.diag().float()
    fp = cm.sum(dim=0).float() - tp
    fn = cm.sum(dim=1).float() - tp
    support = cm.sum(dim=1)

    precision = tp / (tp + fp + 1e-8)
    recall = tp / (tp + fn + 1e-8)
    f1 = 2 * precision * recall / (precision + recall + 1e-8)

    overall_acc = total_correct / max(total_samples, 1)

    print('=' * 60)
    print('TEST SET EVALUATION')
    print('=' * 60)
    print(f'Overall accuracy: {overall_acc:.4f}  ({total_correct}/{total_samples})')
    print(f'Test Loss:         {total_loss / max(total_samples, 1):.4f}')
    print()
    print('Per-class metrics:')
    print(f'{"Class":<16s} {"Precision":>10s} {"Recall":>10s} {"F1":>10s} {"Support":>10s}')
    print('-' * 56)
    for i, name in enumerate(class_names):
        print(f'{name:<16s} {precision[i]:>10.4f} {recall[i]:>10.4f} {f1[i]:>10.4f} {support[i]:>10d}')
    print()

    print('Confusion matrix:')
    header = ' ' * 16 + ''.join(f'{name:>10s}' for name in class_names)
    print(header)
    for i, name in enumerate(class_names):
        row_str = ''.join(f'{cm[i][j]:>10d}' for j in range(num_classes))
        print(f'{name:<16s}{row_str}')
    print()

    return overall_acc


def main():
    parser = argparse.ArgumentParser(
        description='Train open-set recognition model with Compactness Loss + optional ArcFace.'
    )
    # --- 数据 ---
    parser.add_argument('--data-dir', type=str, default='data_baji',
                        help='Dataset root with train/ val/ test/ subdirs (ImageFolder format).')
    parser.add_argument('--img-size', type=int, default=64,
                        help='Input image size (default: 64).')

    # --- 训练 ---
    parser.add_argument('--epochs', type=int, default=50)
    parser.add_argument('--batch-size', type=int, default=128)
    parser.add_argument('--num-workers', type=int, default=4)
    parser.add_argument('--lr', type=float, default=1e-4)
    parser.add_argument('--weight-decay', type=float, default=1e-4)
    parser.add_argument('--pretrained', action='store_true', default=True,
                        help='Use ImageNet pretrained weights (default: True).')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--device', type=str,
                        default='cuda' if torch.cuda.is_available() else 'cpu')
    parser.add_argument('--out-dir', type=str, default='outputs_arcface')

    # --- 模型 ---
    parser.add_argument('--embed-dim', type=int, default=128,
                        help='Embedding dimension (default: 128).')
    parser.add_argument('--dropout', type=float, default=0.2,
                        help='Dropout rate in embedding head (default: 0.2).')

    # --- ArcFace ---
    parser.add_argument('--use-arcface', action='store_true',
                        help='Enable ArcFace margin (default: off).')
    parser.add_argument('--arc-s', type=float, default=30.0,
                        help='ArcFace scale factor (default: 30.0).')
    parser.add_argument('--arc-m', type=float, default=0.50,
                        help='ArcFace margin in radians (default: 0.50).')

    # --- Compactness Loss ---
    parser.add_argument('--compact-weight', type=float, default=1.0,
                        help='Weight of compactness loss (default: 1.0). '
                             'Set to 0 to disable.')
    parser.add_argument('--positive-label', type=int, default=1,
                        help='Positive class label index for compactness loss (default: 1).')

    # --- Repulsion Loss ---
    parser.add_argument('--repulsion-weight', type=float, default=0.1,
                        help='Weight of repulsion loss, pushing negatives away from '
                             'positive center (default: 0.1). Set to 0 to disable.')
    parser.add_argument('--repulsion-margin', type=float, default=-0.1,
                        help='Margin for repulsion loss: cos(neg, pos_center) above '
                             'this value is penalized (default: -0.1).')

    args = parser.parse_args()

    set_seed(args.seed)

    # ========== 数据准备 ==========
    data_dir = Path(args.data_dir)
    train_dir = data_dir / 'train'
    val_dir = data_dir / 'val'
    test_dir = data_dir / 'test'

    if not train_dir.exists():
        raise FileNotFoundError(
            f'Expected train/ under --data-dir. Current: {data_dir.resolve()}'
        )

    mean = [0.485, 0.456, 0.406]
    std = [0.229, 0.224, 0.225]

    train_tf = transforms.Compose([
        transforms.Resize((args.img_size, args.img_size)),
        transforms.RandomHorizontalFlip(p=0.5),
        transforms.RandomRotation(degrees=10),
        transforms.ColorJitter(brightness=0.2, contrast=0.2, saturation=0.2, hue=0.02),
        transforms.ToTensor(),
        transforms.Normalize(mean, std),
    ])

    eval_tf = transforms.Compose([
        transforms.Resize((args.img_size, args.img_size)),
        transforms.ToTensor(),
        transforms.Normalize(mean, std),
    ])

    train_ds = datasets.ImageFolder(train_dir, transform=train_tf)
    val_ds = None
    try:
        tmp_val_ds = datasets.ImageFolder(val_dir, transform=eval_tf)
        if len(tmp_val_ds) > 0:
            val_ds = tmp_val_ds
    except FileNotFoundError:
        val_ds = None

    test_ds = None
    try:
        tmp_test_ds = datasets.ImageFolder(test_dir, transform=eval_tf)
        if len(tmp_test_ds) > 0:
            test_ds = tmp_test_ds
    except FileNotFoundError:
        test_ds = None

    if len(train_ds.classes) != 2:
        raise ValueError(
            f'Binary task expects exactly 2 classes, got {len(train_ds.classes)}: {train_ds.classes}'
        )

    if val_ds is not None and train_ds.class_to_idx != val_ds.class_to_idx:
        raise ValueError(
            f'Class folder names/order mismatch between train and val. '
            f'train={train_ds.class_to_idx}, val={val_ds.class_to_idx}'
        )
    if test_ds is not None and train_ds.class_to_idx != test_ds.class_to_idx:
        raise ValueError(
            f'Class folder names/order mismatch between train and test. '
            f'train={train_ds.class_to_idx}, test={test_ds.class_to_idx}'
        )

    train_loader = DataLoader(
        train_ds, batch_size=args.batch_size, shuffle=True,
        num_workers=args.num_workers, pin_memory=True,
    )
    val_loader = None
    if val_ds is not None:
        val_loader = DataLoader(
            val_ds, batch_size=args.batch_size, shuffle=False,
            num_workers=args.num_workers, pin_memory=True,
        )
    test_loader = None
    if test_ds is not None:
        test_loader = DataLoader(
            test_ds, batch_size=args.batch_size, shuffle=False,
            num_workers=args.num_workers, pin_memory=True,
        )

    # ========== 模型初始化 ==========
    device = torch.device(args.device)
    model = RobustInterceptorNet(
        embed_dim=args.embed_dim,
        num_classes=2,
        use_arcface=args.use_arcface,
        arc_s=args.arc_s,
        arc_m=args.arc_m,
        dropout=args.dropout,
    ).to(device)

    ce_criterion = nn.CrossEntropyLoss()
    optimizer = AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    scheduler = CosineAnnealingLR(optimizer, T_max=max(args.epochs, 1))

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    best_path = out_dir / 'best_arcface.pt'
    last_path = out_dir / 'last_arcface.pt'

    # ========== 训练循环 ==========
    best_val_acc = 0.0
    patience = 5
    patience_counter = 0
    start_time = time.time()

    print(f'Classes: {train_ds.classes}')
    print(f'class_to_idx: {train_ds.class_to_idx}')
    val_size = len(val_ds) if val_ds is not None else 0
    test_size = len(test_ds) if test_ds is not None else 0
    print(f'Train/Val/Test sizes: {len(train_ds)}/{val_size}/{test_size}')
    print(f'Device: {device}')
    print(f'Use ArcFace: {args.use_arcface}')
    print(f'Compactness weight: {args.compact_weight}')
    print(f'Repulsion weight: {args.repulsion_weight}')
    print(f'Repulsion margin: {args.repulsion_margin}')
    print(f'Embed dim: {args.embed_dim}')
    if val_loader is None:
        print('Val set is empty or invalid, skip validation during training.')
    if test_loader is None:
        print('Test set is empty or invalid, skip final test evaluation.')

    for epoch in range(1, args.epochs + 1):
        train_loss, train_acc = run_one_epoch(
            model, train_loader, ce_criterion, optimizer, device,
            use_arcface=args.use_arcface,
            compact_weight=args.compact_weight,
            repulsion_weight=args.repulsion_weight,
            repulsion_margin=args.repulsion_margin,
            positive_label=args.positive_label,
        )

        if val_loader is not None:
            val_loss, val_acc = evaluate(model, val_loader, ce_criterion, device)
        scheduler.step()

        if val_loader is not None:
            print(
                f'Epoch [{epoch}/{args.epochs}] '
                f'train_loss={train_loss:.4f} train_acc={train_acc:.4f} '
                f'val_loss={val_loss:.4f} val_acc={val_acc:.4f}'
            )
        else:
            print(
                f'Epoch [{epoch}/{args.epochs}] '
                f'train_loss={train_loss:.4f} train_acc={train_acc:.4f}'
            )

        ckpt = {
            'epoch': epoch,
            'model_state_dict': model.state_dict(),
            'optimizer_state_dict': optimizer.state_dict(),
            'class_to_idx': train_ds.class_to_idx,
            'args': vars(args),
            'model_type': 'arcface',
            'embed_dim': args.embed_dim,
            'use_arcface': args.use_arcface,
        }
        torch.save(ckpt, last_path)

        if val_loader is not None and val_acc >= best_val_acc:
            best_val_acc = val_acc
            patience_counter = 0
            torch.save(ckpt, best_path)
            print(f'Saved best checkpoint to: {best_path}')
        elif val_loader is not None:
            patience_counter += 1
            if patience_counter >= patience:
                print(f'Early stopping at epoch {epoch} (no improvement for {patience} epochs)')
                break

    if val_loader is None:
        shutil.copyfile(last_path, best_path)
        print(f'Saved best checkpoint to: {best_path} (copied from last, no validation)')

    if best_path.exists():
        best = torch.load(best_path, map_location=device)
        model.load_state_dict(best['model_state_dict'])

    elapsed = time.time() - start_time

    print('-' * 60)
    if val_loader is not None:
        print(f'Best val_acc: {best_val_acc:.4f}')
    else:
        print('Best val_acc: skipped (no valid val images found)')
    if test_loader is not None:
        test_evaluate_detailed(model, test_loader, ce_criterion, device, train_ds.classes)
    else:
        print('Test metrics: skipped (no valid test images found)')
    print(f'Total time: {elapsed / 60.0:.2f} min')
    print(f'Best model: {best_path}')
    print(f'Last model: {last_path}')


if __name__ == '__main__':
    main()

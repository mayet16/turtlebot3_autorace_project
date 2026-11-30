"""P2.3: train the lane U-Net on the cropped AutoRace set, keep the best validation epoch.

Usage (PyTorch environment, from the workspace):
  PYTHONPATH=src/autorace_dl python3 -m autorace_dl.train [--epochs 100] [--encoder resnet18]
Data: datasets/autorace_seg_crop (prepare_dataset.py --crop 0.5), splits train / val; the test
split is not touched here (scored once, P2.3b).
Loss: cross-entropy with class weights (1 / sqrt(pixel share), background = 1), label 255 ignored,
plus Dice loss of the two line classes. Adam, encoder learning rate 10x lower than the decoder
(pretrained vs new), cosine decay. Validation each epoch: class map upsampled to the label size
(800 x 300) and scored with metrics.py (IoU, Dice, precision, recall, pixel accuracy).
Output (default results/part2_train/<encoder>_<date-time>, not in git): best.pt, last.pt,
history.csv, curves.png, config.txt.
"""
import argparse
import csv
from datetime import datetime
import os
from pathlib import Path
import time

from autorace_dl.data import batches, IGNORE, load_split
from autorace_dl.metrics import add, counts, scores
from autorace_dl.model import LaneUNet, NUM_CLASSES
import numpy as np
import torch
import torch.nn.functional as F

WS = os.path.expanduser('~/autorace_ws')


def class_weights(masks):
    """Weight per class: 1 / sqrt(pixel share), scaled so that background = 1."""
    valid = masks[masks != IGNORE]
    share = np.bincount(valid.ravel(), minlength=NUM_CLASSES) / valid.size
    w = 1.0 / np.sqrt(np.maximum(share, 1e-6))
    return torch.tensor(w / w[0], dtype=torch.float32), share


def dice_loss(logits, target):
    """1 - mean soft Dice of the line classes (1, 2); ignored pixels left out."""
    prob = logits.softmax(dim=1)
    valid = (target != IGNORE).unsqueeze(1).float()
    onehot = F.one_hot(target.clamp(max=NUM_CLASSES - 1), NUM_CLASSES).permute(0, 3, 1, 2).float()
    prob, onehot = prob[:, 1:] * valid, onehot[:, 1:] * valid
    inter = (prob * onehot).sum(dim=(0, 2, 3))
    total = prob.sum(dim=(0, 2, 3)) + onehot.sum(dim=(0, 2, 3))
    return 1.0 - ((2 * inter + 1.0) / (total + 1.0)).mean()


def loss_fn(logits, target, weights):
    """Weighted cross-entropy + Dice loss."""
    ce = F.cross_entropy(logits, target, weight=weights, ignore_index=IGNORE)
    return ce + dice_loss(logits, target)


def validate(model, images, masks, full, weights, batch_size):
    """Mean loss at the network size and scores at the label size."""
    model.eval()
    total, losses, k = {}, [], 0
    with torch.no_grad():
        for x, y in batches(images, masks, batch_size):
            logits = model(torch.from_numpy(x))
            losses.append(loss_fn(logits, torch.from_numpy(y), weights).item() * len(x))
            label = full[k:k + len(x)]
            h, w = label[0].shape
            up = F.interpolate(logits, size=(h, w), mode='bilinear', align_corners=False)
            pred = up.argmax(dim=1).numpy().astype(np.uint8)
            for p, t in zip(pred, label):
                add(total, counts(p, t))
            k += len(x)
    return sum(losses) / len(images), scores(total)


def plot(history, path):
    """Training curves: losses and validation scores per epoch."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ep = [h['epoch'] for h in history]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].plot(ep, [h['train_loss'] for h in history], label='train')
    ax[0].plot(ep, [h['val_loss'] for h in history], label='validation')
    ax[0].set_xlabel('epoch')
    ax[0].set_ylabel('loss (weighted CE + Dice)')
    ax[0].legend()
    ax[0].grid(alpha=0.3)
    for key, name in (('val_mean_iou', 'mean IoU'), ('val_white_iou', 'white IoU'),
                      ('val_yellow_iou', 'yellow IoU'), ('val_mean_dice', 'mean Dice')):
        ax[1].plot(ep, [h[key] for h in history], label=name)
    ax[1].set_xlabel('epoch')
    ax[1].set_ylabel('validation score')
    ax[1].set_ylim(0, 1)
    ax[1].legend()
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument('--data', default=os.path.join(WS, 'datasets', 'autorace_seg_crop'))
    a.add_argument('--out', default=None)
    a.add_argument('--encoder', default='resnet18', choices=['resnet18', 'resnet34'])
    a.add_argument('--no-pretrained', action='store_true')
    a.add_argument('--epochs', type=int, default=100)
    a.add_argument('--batch', type=int, default=8)
    a.add_argument('--lr', type=float, default=1e-3, help='decoder learning rate')
    a.add_argument('--enc-lr', type=float, default=1e-4, help='encoder learning rate')
    a.add_argument('--width', type=int, default=320)
    a.add_argument('--height', type=int, default=128)
    a.add_argument('--threads', type=int, default=16)
    a.add_argument('--seed', type=int, default=0)
    args = a.parse_args()

    torch.set_num_threads(args.threads)
    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    out = Path(args.out or os.path.join(WS, 'results', 'part2_train', f'{args.encoder}_{stamp}'))
    out.mkdir(parents=True, exist_ok=True)

    size = (args.width, args.height)
    tr_img, tr_msk, _, _ = load_split(args.data, 'train', size)
    va_img, va_msk, va_full, _ = load_split(args.data, 'val', size)
    weights, share = class_weights(tr_msk)
    model = LaneUNet(args.encoder, pretrained=not args.no_pretrained)
    n_params = sum(p.numel() for p in model.parameters())
    opt = torch.optim.Adam([{'params': model.encoder_parameters(), 'lr': args.enc_lr},
                            {'params': model.decoder_parameters(), 'lr': args.lr}])
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs)
    config = (f'{vars(args)}\ntrain {len(tr_img)} val {len(va_img)} input {size}\n'
              f'pixel share bg/white/yellow {np.round(share, 4).tolist()}\n'
              f'class weights {np.round(weights.numpy(), 3).tolist()}\n'
              f'parameters {n_params / 1e6:.2f} M\n')
    (out / 'config.txt').write_text(config)
    print(config, flush=True)

    history, best = [], -1.0
    for epoch in range(1, args.epochs + 1):
        t0 = time.time()
        model.train()
        losses = []
        for x, y in batches(tr_img, tr_msk, args.batch, rng, train=True):
            loss = loss_fn(model(torch.from_numpy(x)), torch.from_numpy(y), weights)
            opt.zero_grad()
            loss.backward()
            opt.step()
            losses.append(loss.item() * len(x))
        sched.step()
        val_loss, s = validate(model, va_img, va_msk, va_full, weights, args.batch)
        row = {'epoch': epoch, 'train_loss': sum(losses) / len(tr_img), 'val_loss': val_loss,
               **{f'val_{k}': v for k, v in s.items()}, 'seconds': time.time() - t0}
        history.append(row)
        kept = ''
        if s['mean_iou'] > best:
            best = s['mean_iou']
            torch.save({'model': model.state_dict(), 'encoder': args.encoder, 'size': size,
                        'epoch': epoch, 'val': s}, out / 'best.pt')
            kept = '  * best'
        print(f'epoch {epoch:3d}  loss {row["train_loss"]:.3f} / val {val_loss:.3f}  '
              f'val IoU white {s["white_iou"]:.3f} yellow {s["yellow_iou"]:.3f} '
              f'mean {s["mean_iou"]:.3f}  Dice {s["mean_dice"]:.3f}  '
              f'{row["seconds"]:.0f} s{kept}', flush=True)
        with open(out / 'history.csv', 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            writer.writeheader()
            writer.writerows(history)
        if epoch % 5 == 0 or epoch == args.epochs:
            plot(history, out / 'curves.png')
    torch.save({'model': model.state_dict(), 'encoder': args.encoder, 'size': size,
                'epoch': args.epochs}, out / 'last.pt')
    b = max(history, key=lambda h: h['val_mean_iou'])
    print(f'best epoch {b["epoch"]}: val mean IoU {b["val_mean_iou"]:.3f} '
          f'(white {b["val_white_iou"]:.3f}, yellow {b["val_yellow_iou"]:.3f}), '
          f'mean Dice {b["val_mean_dice"]:.3f}; written to {out}')


if __name__ == '__main__':
    main()

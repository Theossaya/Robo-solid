"""Shared pieces of the Stage 6 corrosion segmentation (D-086): dataset, model, partial-label loss, metrics.

Classes predicted: 0 background, 1 mild, 2 moderate, 3 severe. Mask code 4 ("corrosion, severity unknown") supervises
"any corrosion" (1+2+3) without choosing a severity; 255 is ignored (see prepare_masks.py).
"""
import json
import random
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import Dataset

CLASSES = ["background", "mild", "moderate", "severe"]
N_CLS = 4
UNKNOWN_SEV, IGNORE = 4, 255
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
DATA = Path.home() / "perception_data" / "prepared"


def preprocess(bgr, size):
    """BGR uint8 image -> normalised CHW float32 tensor at size x size (the exported model expects exactly this)."""
    rgb = cv2.cvtColor(cv2.resize(bgr, (size, size), interpolation=cv2.INTER_LINEAR), cv2.COLOR_BGR2RGB)
    x = (rgb.astype(np.float32) / 255.0 - MEAN) / STD
    return torch.from_numpy(x.transpose(2, 0, 1).copy())


class CorrosionSeg(Dataset):
    def __init__(self, split, size, augment=False, datasets=("subsea", "inpipe")):
        man = json.loads((DATA / "manifest.json").read_text())["images"]
        self.items = [m for m in man if m["split"] == split and m["dataset"] in datasets]
        self.split, self.size, self.augment = split, size, augment

    def __len__(self):
        return len(self.items)

    def load(self, i):
        m = self.items[i]
        img = cv2.imread(str(DATA / self.split / "images" / f"{m['stem']}.jpg"))
        mask = cv2.imread(str(DATA / self.split / "masks" / f"{m['stem']}.png"), cv2.IMREAD_GRAYSCALE)
        return img, mask, m

    def __getitem__(self, i):
        img, mask, m = self.load(i)
        if self.augment:
            if random.random() < 0.5:
                img, mask = img[:, ::-1], mask[:, ::-1]
            if random.random() < 0.5:
                img, mask = img[::-1], mask[::-1]
            k = random.randint(0, 3)
            img, mask = np.rot90(img, k), np.rot90(mask, k)
            # random scale crop (0.6-1.0 of the side)
            h, w = mask.shape
            s = random.uniform(0.6, 1.0)
            ch, cw = int(h * s), int(w * s)
            y0, x0 = random.randint(0, h - ch), random.randint(0, w - cw)
            img, mask = img[y0:y0 + ch, x0:x0 + cw], mask[y0:y0 + ch, x0:x0 + cw]
            # brightness / contrast / blur
            img = np.clip(img.astype(np.float32) * random.uniform(0.75, 1.25) + random.uniform(-25, 25), 0, 255).astype(np.uint8)
            if random.random() < 0.2:
                img = cv2.GaussianBlur(np.ascontiguousarray(img), (5, 5), 0)
        img, mask = np.ascontiguousarray(img), np.ascontiguousarray(mask)
        x = preprocess(img, self.size)
        y = torch.from_numpy(cv2.resize(mask, (self.size, self.size), interpolation=cv2.INTER_NEAREST).astype(np.int64))
        return x, y


def build_model(pretrained=True):
    from torchvision.models.segmentation import (DeepLabV3_MobileNet_V3_Large_Weights,
                                                 deeplabv3_mobilenet_v3_large)
    w = DeepLabV3_MobileNet_V3_Large_Weights.COCO_WITH_VOC_LABELS_V1 if pretrained else None
    model = deeplabv3_mobilenet_v3_large(weights=w, aux_loss=True)
    model.classifier[4] = torch.nn.Conv2d(model.classifier[4].in_channels, N_CLS, 1)
    model.aux_classifier[4] = torch.nn.Conv2d(model.aux_classifier[4].in_channels, N_CLS, 1)
    return model


def partial_ce(logits, target, class_w):
    """Weighted CE on known classes; code 4 pixels: -log P(mild or moderate or severe); 255 ignored."""
    logp = F.log_softmax(logits, dim=1)
    known = target < N_CLS
    loss_known = F.nll_loss(logp, torch.where(known, target, torch.zeros_like(target)), weight=class_w, reduction="none")
    any_corr = torch.logsumexp(logp[:, 1:], dim=1)
    unk = target == UNKNOWN_SEV
    w_unk = class_w[1:].mean()
    num = (loss_known * known).sum() + (-any_corr * unk).sum() * w_unk
    den = (class_w[target.clamp(max=N_CLS - 1)] * known).sum() + unk.sum() * w_unk
    return num / den.clamp(min=1.0)


class Metrics:
    """Corrosion-vs-background IoU (all labelled pixels) and severity IoU per class (pixels with a known class)."""

    def __init__(self):
        self.any_i = self.any_u = 0
        self.conf = np.zeros((N_CLS, N_CLS), np.int64)

    def update(self, pred, target):
        pred, target = pred.reshape(-1), target.reshape(-1)
        lab = target != IGNORE
        gt_any = (target >= 1) & (target <= UNKNOWN_SEV)
        pr_any = pred >= 1
        self.any_i += int((gt_any & pr_any & lab).sum())
        self.any_u += int(((gt_any | pr_any) & lab).sum())
        k = target < N_CLS
        self.conf += np.bincount(target[k] * N_CLS + pred[k], minlength=N_CLS * N_CLS).reshape(N_CLS, N_CLS)

    def result(self):
        c = self.conf
        iou = [float(c[i, i] / max(c[i, :].sum() + c[:, i].sum() - c[i, i], 1)) for i in range(N_CLS)]
        return {"corrosion_iou": round(self.any_i / max(self.any_u, 1), 4),
                "class_iou": {CLASSES[i]: round(iou[i], 4) for i in range(N_CLS)},
                "severity_miou": round(float(np.mean(iou[1:])), 4),
                "pixel_acc_known": round(float(np.trace(c) / max(c.sum(), 1)), 4),
                "confusion": c.tolist()}

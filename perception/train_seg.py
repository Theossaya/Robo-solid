"""Train the Stage 6 corrosion severity segmenter on CPU (D-086).

Usage: train_seg.py [--epochs 40] [--size 384] [--batch 8]
Writes ~/perception_models/deeplab_mbv3_corrosion.pth (best on the validation split) and
results/stage6/train_log.json. The test split is never touched here.
"""
import argparse
import json
import os
import time
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader

from seg_common import N_CLS, CorrosionSeg, Metrics, build_model, partial_ce

REPO = Path(__file__).resolve().parents[1]
MODELS = Path.home() / "perception_models"


def class_weights():
    """Inverse square-root pixel frequency of classes 0-3 on the train split, background = 1, capped at 10."""
    man = json.loads((Path.home() / "perception_data" / "prepared" / "manifest.json").read_text())["images"]
    cnt = np.zeros(N_CLS)
    for m in man:
        if m["split"] == "train":
            for k, v in m["pixels"].items():
                if int(k) < N_CLS:
                    cnt[int(k)] += v
    w = 1 / np.sqrt(cnt / cnt.sum())
    w = np.minimum(w / w[0], 10.0)
    return torch.tensor(w, dtype=torch.float32)


def evaluate(model, loader):
    model.eval()
    m = Metrics()
    with torch.no_grad():
        for x, y in loader:
            m.update(model(x)["out"].argmax(1).numpy(), y.numpy())
    return m.result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--size", type=int, default=384)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--lr", type=float, default=3e-4)
    a = ap.parse_args()
    torch.manual_seed(42)
    np.random.seed(42)
    torch.set_num_threads(os.cpu_count())
    MODELS.mkdir(exist_ok=True)
    (REPO / "results/stage6").mkdir(parents=True, exist_ok=True)
    tr = DataLoader(CorrosionSeg("train", a.size, augment=True), batch_size=a.batch, shuffle=True, num_workers=2,
                    drop_last=True)
    va = DataLoader(CorrosionSeg("valid", a.size), batch_size=a.batch, num_workers=2)
    model = build_model(pretrained=True)
    cw = class_weights()
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=a.lr, total_steps=a.epochs * len(tr), pct_start=0.1)
    log = {"args": vars(a), "class_weights": cw.tolist(), "epochs": []}
    best = -1.0
    for ep in range(1, a.epochs + 1):
        model.train()
        t0, losses = time.time(), []
        for x, y in tr:
            out = model(x)
            loss = partial_ce(out["out"], y, cw) + 0.4 * partial_ce(out["aux"], y, cw)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            losses.append(float(loss))
        r = evaluate(model, va)
        # selection score: corrosion IoU and severity mIoU equally weighted (both are reported separately)
        score = 0.5 * r["corrosion_iou"] + 0.5 * r["severity_miou"]
        rec = {"epoch": ep, "loss": round(float(np.mean(losses)), 4), "val": {k: v for k, v in r.items() if k != "confusion"},
               "score": round(score, 4), "sec": round(time.time() - t0, 1)}
        if score > best:
            best = score
            torch.save({"state_dict": model.state_dict(), "size": a.size, "classes": N_CLS, "epoch": ep, "val": r},
                       MODELS / "deeplab_mbv3_corrosion.pth")
            rec["saved"] = True
        log["epochs"].append(rec)
        print(f"epoch {ep}/{a.epochs} loss {rec['loss']} val corrosion IoU {r['corrosion_iou']} severity mIoU "
              f"{r['severity_miou']} ({rec['sec']} s){' *' if rec.get('saved') else ''}", flush=True)
        (REPO / "results/stage6/train_log.json").write_text(json.dumps(log, indent=1), newline="\n")
    print("TRAIN DONE best score", round(best, 4), flush=True)


if __name__ == "__main__":
    main()

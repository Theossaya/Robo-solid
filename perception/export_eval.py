"""Export the trained segmenter and evaluate it on the held-out real test images (Stage 6 gate, D-086).

1. ONNX (opset 17, fixed 1x3xSxS input, logits output) and OpenVINO IR (FP32) from the best checkpoint.
2. Parity: PyTorch vs OpenVINO logits on the test images (max abs diff, argmax agreement).
3. Accuracy of the OpenVINO model (the one deployed) on the test split, overall and per dataset.
4. Per-image latency on this CPU: PyTorch and OpenVINO (preprocess excluded / included), median and p95.
Writes ~/perception_models/{corrosion_seg.onnx, corrosion_seg.xml/.bin}, results/stage6/eval_test.json and
results/stage6/test_predictions.png (a few test images with predicted masks).
"""
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np
import openvino as ov
import torch

from seg_common import CLASSES, CorrosionSeg, Metrics, build_model, preprocess

REPO = Path(__file__).resolve().parents[1]
MODELS = Path.home() / "perception_models"
COL = np.array([(0, 0, 0), (0, 255, 255), (0, 140, 255), (0, 0, 255)], np.uint8)   # BGR: bg, mild, moderate, severe


class LogitsOnly(torch.nn.Module):
    def __init__(self, m):
        super().__init__()
        self.m = m

    def forward(self, x):
        return self.m(x)["out"]


def pct(a, q):
    return round(float(np.percentile(a, q)) * 1000, 1)


def main():
    torch.set_num_threads(os.cpu_count())
    ck = torch.load(MODELS / "deeplab_mbv3_corrosion.pth", map_location="cpu")
    size = ck["size"]
    model = build_model(pretrained=False)
    model.load_state_dict(ck["state_dict"])
    model.eval()
    net = LogitsOnly(model).eval()
    x0 = torch.zeros(1, 3, size, size)
    onnx_path = MODELS / "corrosion_seg.onnx"
    torch.onnx.export(net, x0, str(onnx_path), opset_version=17, input_names=["image"], output_names=["logits"],
                      dynamo=False)
    ov_model = ov.convert_model(str(onnx_path))
    ov.save_model(ov_model, str(MODELS / "corrosion_seg.xml"), compress_to_fp16=False)
    core = ov.Core()
    comp = core.compile_model(str(MODELS / "corrosion_seg.xml"), "CPU")
    req = comp.create_infer_request()

    test = CorrosionSeg("test", size)
    m_all, m_ds = Metrics(), {"subsea": Metrics(), "inpipe": Metrics()}
    max_diff, agree, n_pix = 0.0, 0, 0
    t_pt, t_ov, t_ov_full = [], [], []
    tiles = []
    for i in range(len(test)):
        img, mask, meta = test.load(i)
        t0 = time.perf_counter()
        x = preprocess(img, size).unsqueeze(0)
        t1 = time.perf_counter()
        lo = req.infer({0: x.numpy()})[comp.output(0)]
        t2 = time.perf_counter()
        with torch.no_grad():
            t3 = time.perf_counter()
            lp = net(x).numpy()
            t4 = time.perf_counter()
        t_ov.append(t2 - t1), t_ov_full.append(t2 - t0), t_pt.append(t4 - t3)
        max_diff = max(max_diff, float(np.abs(lo - lp).max()))
        po, pp = lo.argmax(1)[0], lp.argmax(1)[0]
        agree += int((po == pp).sum())
        n_pix += po.size
        y = cv2.resize(mask, (size, size), interpolation=cv2.INTER_NEAREST)
        m_all.update(po, y)
        m_ds[meta["dataset"]].update(po, y)
        if len(tiles) < 6 and i % max(1, len(test) // 6) == 0:
            im = cv2.resize(img, (size, size))
            ov_im = im.copy()
            ov_im[po > 0] = COL[po[po > 0]]
            tiles.append(np.hstack([im, cv2.addWeighted(im, 0.5, ov_im, 0.5, 0)]))
    out = {"model": "DeepLabV3-MobileNetV3-Large (torchvision), 4 classes " + str(CLASSES),
           "checkpoint_epoch": ck["epoch"], "input_size": size, "test_images": len(test),
           "test_images_by_dataset": {k: sum(1 for t in test.items if t["dataset"] == k) for k in m_ds},
           "note": "Held-out test splits of the two CC BY 4.0 Roboflow sets (real photographs). Severity IoU is only "
                   "defined where severity labels exist (subsea set); in-pipe pixels count only for corrosion IoU.",
           "openvino": ov.__version__, "device": "CPU (" + core.get_property("CPU", "FULL_DEVICE_NAME") + ")",
           "accuracy_openvino": {"all": m_all.result(), **{k: v.result() for k, v in m_ds.items()}},
           "parity_pytorch_vs_openvino": {"max_abs_logit_diff": round(max_diff, 6),
                                          "argmax_agreement": round(agree / n_pix, 6)},
           "latency_ms": {"openvino_infer": {"median": pct(t_ov, 50), "p95": pct(t_ov, 95)},
                          "openvino_incl_preprocess": {"median": pct(t_ov_full, 50), "p95": pct(t_ov_full, 95)},
                          "pytorch_infer": {"median": pct(t_pt, 50), "p95": pct(t_pt, 95)}},
           "files": {k: round((MODELS / k).stat().st_size / 1e6, 2) for k in
                     ("deeplab_mbv3_corrosion.pth", "corrosion_seg.onnx", "corrosion_seg.xml", "corrosion_seg.bin")}}
    d = REPO / "results/stage6"
    d.mkdir(parents=True, exist_ok=True)
    (d / "eval_test.json").write_text(json.dumps(out, indent=2), newline="\n")
    cv2.imwrite(str(d / "test_predictions.png"), np.vstack([cv2.resize(t, (2 * 256, 256)) for t in tiles]))
    a = out["accuracy_openvino"]["all"]
    print(f"EVAL corrosion IoU {a['corrosion_iou']} severity mIoU {a['severity_miou']} class IoU {a['class_iou']}")
    print(f"EVAL parity {out['parity_pytorch_vs_openvino']} latency {out['latency_ms']}")
    print("EVAL DONE", flush=True)


if __name__ == "__main__":
    main()

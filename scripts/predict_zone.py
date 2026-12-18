#!/usr/bin/env python3
"""Run inference with the trained ParkPilot (CV-FP) MobileNetV3-Small 9-zone classifier."""

import argparse
import json
from pathlib import Path

import torch
from PIL import Image
from torchvision import transforms

REPO_ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = REPO_ROOT / "models"


def load_bundle(models_dir: Path = MODELS_DIR):
    meta = json.loads((models_dir / "model_metadata.json").read_text())
    model = torch.jit.load(str(models_dir / "parkpilot_zone_mobilenetv3.torchscript.pt"), map_location="cpu")
    model.eval()
    _, h, w = meta["input_size"]
    tf = transforms.Compose([
        transforms.Resize((h, w)),
        transforms.ToTensor(),
        transforms.Normalize(mean=meta["normalize"]["mean"], std=meta["normalize"]["std"]),
    ])
    return model, tf, meta


@torch.no_grad()
def predict_image(img_path: Path, model, tf, meta, conf_threshold: float | None = None) -> dict:
    thr = conf_threshold if conf_threshold is not None else meta["recommended_confidence_threshold"]
    with Image.open(img_path) as im:
        tensor = tf(im.convert("RGB")).unsqueeze(0)
    logits = model(tensor)
    probs = torch.softmax(logits, dim=1)[0]
    conf, idx = probs.max(dim=0)
    conf_val = float(conf.item())
    zone = meta["classes"][int(idx.item())]

    if conf_val < thr:
        action = {"fsm_stage": "LOST_TARGET", "v": 0.0, "w": 0.0, "safe_halt": True}
    else:
        hint = meta["zone_control_hints"][zone]
        action = {**hint, "safe_halt": False}

    top3_vals, top3_idx = torch.topk(probs, k=3)
    top3 = [
        {"zone": meta["classes"][int(i)], "confidence": round(float(v), 4)}
        for v, i in zip(top3_vals, top3_idx)
    ]

    return {
        "image": str(img_path),
        "predicted_zone": zone,
        "confidence": round(conf_val, 4),
        "threshold": thr,
        "action": action,
        "top3": top3,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Predict ParkPilot 9-zone parking state from image(s).")
    parser.add_argument("paths", nargs="+", help="Image file(s) or directory to evaluate")
    parser.add_argument("--threshold", type=float, default=None, help="Low-confidence safe-halt threshold")
    args = parser.parse_args()

    model, tf, meta = load_bundle()
    targets: list[Path] = []
    for p in args.paths:
        path = Path(p)
        if path.is_dir():
            targets.extend(sorted(f for f in path.iterdir() if f.suffix.lower() in {".jpg", ".jpeg", ".png", ".webp"}))
        else:
            targets.append(path)

    for fp in targets:
        res = predict_image(fp, model, tf, meta, conf_threshold=args.threshold)
        print(json.dumps(res))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Train a lightweight MobileNetV3-Small 9-zone parking classifier for ParkPilot (CV-FP).

Aligned with CV-FP specifications:
- Offline mobile-friendly backbone (MobileNetV3-Small, ~1.5M params, 20+ FPS target)
- 9 spatial classes: {far, moderate, near} x {left, mid, right}
- Label-preserving horizontal flip (swaps *_left <-> *_right) + lighting/blur/occlusion
  augmentations for unseen-environment generalization (Grading Criterion #5)
- Exports PyTorch checkpoint, TorchScript bundle, metadata JSON, confusion matrix,
  training curves, unseen-condition stress test, and latency benchmark.
"""

import argparse
import json
import os
import random
import time
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib-cvfp")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
import torch.nn as nn
from PIL import Image
from torch.utils.data import DataLoader, Dataset
from torchvision import models, transforms
from torchvision.transforms import functional as TF

REPO_ROOT = Path(__file__).resolve().parent.parent
SPLIT_DIR = REPO_ROOT / "datasets" / "split"
MODELS_DIR = REPO_ROOT / "models"

CANONICAL_CLASSES = [
    "far_left",
    "far_mid",
    "far_right",
    "moderate_left",
    "moderate_mid",
    "moderate_right",
    "near_left",
    "near_mid",
    "near_right",
]
CLASS_TO_IDX = {c: i for i, c in enumerate(CANONICAL_CLASSES)}

# Horizontal flip label swap map: left <-> right, mid unchanged
HFLIP_SWAP = {}
for c, idx in CLASS_TO_IDX.items():
    dist, pos = c.split("_")
    swapped_pos = {"left": "right", "right": "left", "mid": "mid"}[pos]
    HFLIP_SWAP[idx] = CLASS_TO_IDX[f"{dist}_{swapped_pos}"]

# ParkPilot FSM control hints aligned with Balanced profile (approach=0.55, creep=0.30)
ZONE_CONTROL_HINTS = {
    "far_left":       {"distance_band": "far",      "lateral": "left",  "fsm_stage": "APPROACH_ARUCO", "v": 0.42, "w":  0.32},
    "far_mid":        {"distance_band": "far",      "lateral": "mid",   "fsm_stage": "APPROACH_ARUCO", "v": 0.55, "w":  0.00},
    "far_right":      {"distance_band": "far",      "lateral": "right", "fsm_stage": "APPROACH_ARUCO", "v": 0.42, "w": -0.32},
    "moderate_left":  {"distance_band": "moderate", "lateral": "left",  "fsm_stage": "ALIGN_TAPE",     "v": 0.28, "w":  0.24},
    "moderate_mid":   {"distance_band": "moderate", "lateral": "mid",   "fsm_stage": "ALIGN_TAPE",     "v": 0.34, "w":  0.00},
    "moderate_right": {"distance_band": "moderate", "lateral": "right", "fsm_stage": "ALIGN_TAPE",     "v": 0.28, "w": -0.24},
    "near_left":      {"distance_band": "near",     "lateral": "left",  "fsm_stage": "FINAL_PARK",     "v": 0.16, "w":  0.18},
    "near_mid":       {"distance_band": "near",     "lateral": "mid",   "fsm_stage": "PARKED",         "v": 0.00, "w":  0.00},
    "near_right":     {"distance_band": "near",     "lateral": "right", "fsm_stage": "FINAL_PARK",     "v": 0.16, "w": -0.18},
}

IMAGENET_MEAN = [0.485, 0.456, 0.406]
IMAGENET_STD = [0.229, 0.224, 0.225]


def seed_everything(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


class ParkingZoneDataset(Dataset):
    def __init__(self, split_root: Path, img_size: int = 160, is_train: bool = False, hflip_prob: float = 0.5, stress_mode: str | None = None):
        self.samples: list[tuple[Path, int]] = []
        for cls in CANONICAL_CLASSES:
            cls_dir = split_root / cls
            if not cls_dir.is_dir():
                raise FileNotFoundError(f"Missing class directory: {cls_dir}")
            idx = CLASS_TO_IDX[cls]
            for fp in sorted(cls_dir.iterdir()):
                if fp.suffix.lower() in {".jpg", ".jpeg", ".png", ".webp"}:
                    self.samples.append((fp, idx))

        self.is_train = is_train
        self.hflip_prob = hflip_prob
        self.stress_mode = stress_mode

        if is_train:
            self.transform = transforms.Compose([
                transforms.Resize((img_size, img_size)),
                transforms.ColorJitter(brightness=0.35, contrast=0.35, saturation=0.30, hue=0.04),
                transforms.RandomAffine(degrees=8, translate=(0.04, 0.06), scale=(0.92, 1.08)),
                transforms.ToTensor(),
                transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD),
                transforms.RandomErasing(p=0.15, scale=(0.02, 0.10), ratio=(0.3, 3.3)),
            ])
        elif stress_mode == "dark_lighting":
            self.transform = transforms.Compose([
                transforms.Resize((img_size, img_size)),
                transforms.Lambda(lambda im: TF.adjust_brightness(TF.adjust_contrast(im, 0.85), 0.60)),
                transforms.ToTensor(),
                transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD),
            ])
        elif stress_mode == "bright_glare":
            self.transform = transforms.Compose([
                transforms.Resize((img_size, img_size)),
                transforms.Lambda(lambda im: TF.adjust_brightness(TF.adjust_contrast(im, 1.20), 1.40)),
                transforms.ToTensor(),
                transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD),
            ])
        elif stress_mode == "motion_blur":
            self.transform = transforms.Compose([
                transforms.Resize((img_size, img_size)),
                transforms.GaussianBlur(kernel_size=5, sigma=1.5),
                transforms.ToTensor(),
                transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD),
            ])
        else:
            self.transform = transforms.Compose([
                transforms.Resize((img_size, img_size)),
                transforms.ToTensor(),
                transforms.Normalize(mean=IMAGENET_MEAN, std=IMAGENET_STD),
            ])

    def __len__(self) -> int:
        return len(self.samples)

    def __getitem__(self, idx: int):
        fp, label = self.samples[idx]
        with Image.open(fp) as im:
            im = im.convert("RGB")
            if self.is_train and random.random() < self.hflip_prob:
                im = TF.hflip(im)
                label = HFLIP_SWAP[label]
            tensor = self.transform(im)
        return tensor, label


def build_model(num_classes: int = 9, pretrained: bool = True) -> nn.Module:
    weights = models.MobileNet_V3_Small_Weights.DEFAULT if pretrained else None
    model = models.mobilenet_v3_small(weights=weights)
    in_features = model.classifier[-1].in_features
    model.classifier[-1] = nn.Linear(in_features, num_classes)
    return model


@torch.no_grad()
def evaluate(model: nn.Module, loader: DataLoader, criterion: nn.Module, device: torch.device):
    model.eval()
    total_loss = 0.0
    total_n = 0
    all_preds = []
    all_labels = []
    all_confs = []

    for x, y in loader:
        x = x.to(device)
        y = y.to(device)
        logits = model(x)
        loss = criterion(logits, y)
        probs = torch.softmax(logits, dim=1)
        confs, preds = probs.max(dim=1)

        bs = y.size(0)
        total_loss += loss.item() * bs
        total_n += bs
        all_preds.append(preds.cpu().numpy())
        all_labels.append(y.cpu().numpy())
        all_confs.append(confs.cpu().numpy())

    y_pred = np.concatenate(all_preds)
    y_true = np.concatenate(all_labels)
    confs = np.concatenate(all_confs)

    num_classes = len(CANONICAL_CLASSES)
    cm = np.zeros((num_classes, num_classes), dtype=np.int64)
    for t, p in zip(y_true, y_pred):
        cm[t, p] += 1

    per_class = {}
    f1s = []
    precs = []
    recs = []
    for i, cls in enumerate(CANONICAL_CLASSES):
        tp = int(cm[i, i])
        fp = int(cm[:, i].sum() - tp)
        fn = int(cm[i, :].sum() - tp)
        support = int(cm[i, :].sum())
        prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
        rec = tp / (tp + fn) if (tp + fn) > 0 else 0.0
        f1 = (2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
        per_class[cls] = {
            "precision": round(prec, 4),
            "recall": round(rec, 4),
            "f1": round(f1, 4),
            "support": support,
        }
        precs.append(prec)
        recs.append(rec)
        f1s.append(f1)

    acc = float((y_pred == y_true).mean())
    correct_mask = y_pred == y_true
    mean_conf_correct = float(confs[correct_mask].mean()) if correct_mask.any() else 0.0
    mean_conf_wrong = float(confs[~correct_mask].mean()) if (~correct_mask).any() else 0.0

    # Evaluate confidence gating (Stage 5 low-confidence threshold analysis)
    conf_thresholds = {}
    for thr in (0.50, 0.65, 0.75, 0.85):
        accepted = confs >= thr
        cov = float(accepted.mean())
        acc_acc = float((y_pred[accepted] == y_true[accepted]).mean()) if accepted.any() else 0.0
        conf_thresholds[f"{thr:.2f}"] = {
            "coverage": round(cov, 4),
            "accepted_accuracy": round(acc_acc, 4),
        }

    return {
        "loss": round(total_loss / max(total_n, 1), 4),
        "accuracy": round(acc, 4),
        "macro_precision": round(float(np.mean(precs)), 4),
        "macro_recall": round(float(np.mean(recs)), 4),
        "macro_f1": round(float(np.mean(f1s)), 4),
        "mean_conf_correct": round(mean_conf_correct, 4),
        "mean_conf_wrong": round(mean_conf_wrong, 4),
        "confidence_gating": conf_thresholds,
        "per_class": per_class,
        "confusion_matrix": cm.tolist(),
    }


def benchmark_latency(model: nn.Module, device: torch.device, img_size: int = 160, runs: int = 80) -> dict:
    model.eval()
    dummy = torch.randn(1, 3, img_size, img_size, device=device)
    with torch.no_grad():
        for _ in range(15):
            _ = model(dummy)
        times_ms = []
        for _ in range(runs):
            t0 = time.perf_counter()
            _ = model(dummy)
            times_ms.append((time.perf_counter() - t0) * 1000.0)
    arr = np.array(times_ms)
    mean_ms = float(arr.mean())
    return {
        "mean_ms": round(mean_ms, 2),
        "p50_ms": round(float(np.percentile(arr, 50)), 2),
        "p95_ms": round(float(np.percentile(arr, 95)), 2),
        "fps": round(1000.0 / max(mean_ms, 1e-6), 1),
    }


def plot_training_curves(history: list[dict], out_path: Path) -> None:
    epochs = [h["epoch"] for h in history]
    tr_loss = [h["train_loss"] for h in history]
    va_loss = [h["val_loss"] for h in history]
    tr_acc = [h["train_acc"] * 100 for h in history]
    va_acc = [h["val_acc"] * 100 for h in history]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2), dpi=150)
    ax1.plot(epochs, tr_loss, marker="o", label="Train Loss", color="#db2777")
    ax1.plot(epochs, va_loss, marker="s", label="Val Loss", color="#4f46e5")
    ax1.set_title("Loss Curve")
    ax1.set_xlabel("Epoch")
    ax1.set_ylabel("Cross-Entropy Loss")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    ax2.plot(epochs, tr_acc, marker="o", label="Train Acc", color="#db2777")
    ax2.plot(epochs, va_acc, marker="s", label="Val Acc", color="#059669")
    ax2.set_title("Accuracy Curve")
    ax2.set_xlabel("Epoch")
    ax2.set_ylabel("Accuracy (%)")
    ax2.set_ylim(0, 102)
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    fig.suptitle("ParkPilot (CV-FP) — MobileNetV3-Small 9-Zone Training", fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_confusion_matrix(cm: np.ndarray, out_path: Path) -> None:
    row_sums = cm.sum(axis=1, keepdims=True)
    cm_norm = np.divide(cm, np.maximum(row_sums, 1))

    fig, ax = plt.subplots(figsize=(9, 7.5), dpi=150)
    im = ax.imshow(cm_norm, cmap="RdPu", vmin=0.0, vmax=1.0)
    fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04, label="Recall")

    ax.set_xticks(range(len(CANONICAL_CLASSES)))
    ax.set_yticks(range(len(CANONICAL_CLASSES)))
    ax.set_xticklabels(CANONICAL_CLASSES, rotation=35, ha="right", fontsize=9)
    ax.set_yticklabels(CANONICAL_CLASSES, fontsize=9)
    ax.set_xlabel("Predicted Zone")
    ax.set_ylabel("True Zone")
    ax.set_title("Test Set Confusion Matrix (Counts & Row-Normalized Recall)", fontweight="bold")

    for i in range(len(CANONICAL_CLASSES)):
        for j in range(len(CANONICAL_CLASSES)):
            val = cm[i, j]
            pct = cm_norm[i, j] * 100
            color = "white" if cm_norm[i, j] > 0.55 else "#3b0a26"
            ax.text(j, i, f"{val}\n({pct:.0f}%)", ha="center", va="center", color=color, fontsize=7.5)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--epochs", type=int, default=7)
    parser.add_argument("--warmup-epochs", type=int, default=1)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--img-size", type=int, default=160)
    parser.add_argument("--lr", type=float, default=1.5e-3)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--num-workers", type=int, default=0)
    parser.add_argument("--threads", type=int, default=6)
    args = parser.parse_args()

    seed_everything(args.seed)
    MODELS_DIR.mkdir(parents=True, exist_ok=True)

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    torch.set_num_threads(args.threads)
    print(f"Device: {device} | CPU threads: {torch.get_num_threads()} | img_size: {args.img_size}", flush=True)

    train_ds = ParkingZoneDataset(SPLIT_DIR / "train", img_size=args.img_size, is_train=True, hflip_prob=0.5)
    val_ds = ParkingZoneDataset(SPLIT_DIR / "val", img_size=args.img_size, is_train=False)
    test_ds = ParkingZoneDataset(SPLIT_DIR / "test", img_size=args.img_size, is_train=False)
    print(f"Dataset sizes — train: {len(train_ds)}, val: {len(val_ds)}, test: {len(test_ds)}", flush=True)

    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, num_workers=args.num_workers)
    val_loader = DataLoader(val_ds, batch_size=args.batch_size, shuffle=False, num_workers=args.num_workers)
    test_loader = DataLoader(test_ds, batch_size=args.batch_size, shuffle=False, num_workers=args.num_workers)

    model = build_model(num_classes=len(CANONICAL_CLASSES), pretrained=True).to(device)
    total_params = sum(p.numel() for p in model.parameters())
    print(f"Model: MobileNetV3-Small ({total_params:,} parameters)")

    criterion = nn.CrossEntropyLoss(label_smoothing=0.05)

    # Phase 1: Warmup classifier head only
    for p in model.features.parameters():
        p.requires_grad = False
    optimizer = torch.optim.AdamW(filter(lambda p: p.requires_grad, model.parameters()), lr=args.lr * 2.0, weight_decay=1e-4)

    history = []
    best_val_f1 = -1.0
    best_epoch = 0
    ckpt_path = MODELS_DIR / "parkpilot_zone_mobilenetv3.pt"
    t_start = time.perf_counter()

    scheduler = None
    for epoch in range(1, args.epochs + 1):
        if epoch == args.warmup_epochs + 1:
            print(f"--- Unfreezing upper MobileNetV3-Small blocks (features[5:]) at epoch {epoch} ---", flush=True)
            for p in model.features[5:].parameters():
                p.requires_grad = True
            optimizer = torch.optim.AdamW([
                {"params": model.features[5:].parameters(), "lr": args.lr * 0.45},
                {"params": model.classifier.parameters(), "lr": args.lr},
            ], weight_decay=1e-4)
            scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
                optimizer, T_max=max(1, args.epochs - args.warmup_epochs), eta_min=1e-5
            )

        ep_t0 = time.perf_counter()
        model.train()
        running_loss = 0.0
        running_correct = 0
        running_n = 0

        for x, y in train_loader:
            x = x.to(device)
            y = y.to(device)
            optimizer.zero_grad(set_to_none=True)
            logits = model(x)
            loss = criterion(logits, y)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            optimizer.step()

            bs = y.size(0)
            running_loss += loss.item() * bs
            running_correct += int((logits.argmax(dim=1) == y).sum().item())
            running_n += bs

        if scheduler is not None:
            scheduler.step()

        train_loss = running_loss / max(running_n, 1)
        train_acc = running_correct / max(running_n, 1)
        val_metrics = evaluate(model, val_loader, criterion, device)
        ep_sec = time.perf_counter() - ep_t0

        row = {
            "epoch": epoch,
            "phase": "warmup" if epoch <= args.warmup_epochs else "finetune",
            "train_loss": round(train_loss, 4),
            "train_acc": round(train_acc, 4),
            "val_loss": val_metrics["loss"],
            "val_acc": val_metrics["accuracy"],
            "val_macro_f1": val_metrics["macro_f1"],
            "seconds": round(ep_sec, 1),
        }
        history.append(row)
        print(
            f"Epoch {epoch:2d}/{args.epochs} [{row['phase']:8s}] "
            f"train_loss={train_loss:.4f} train_acc={train_acc*100:5.2f}% | "
            f"val_loss={val_metrics['loss']:.4f} val_acc={val_metrics['accuracy']*100:5.2f}% "
            f"val_f1={val_metrics['macro_f1']*100:5.2f}% ({ep_sec:.1f}s)",
            flush=True,
        )

        if val_metrics["macro_f1"] > best_val_f1:
            best_val_f1 = val_metrics["macro_f1"]
            best_epoch = epoch
            torch.save({
                "model_arch": "mobilenet_v3_small",
                "classes": CANONICAL_CLASSES,
                "class_to_idx": CLASS_TO_IDX,
                "input_size": args.img_size,
                "mean": IMAGENET_MEAN,
                "std": IMAGENET_STD,
                "best_epoch": best_epoch,
                "val_macro_f1": best_val_f1,
                "state_dict": model.state_dict(),
            }, ckpt_path)

    total_train_sec = time.perf_counter() - t_start
    print(f"\nTraining complete in {total_train_sec:.1f}s. Best epoch={best_epoch} (val_macro_f1={best_val_f1:.4f}).")

    # Reload best weights for test evaluation, stress tests, latency benchmark, and TorchScript export
    best_ckpt = torch.load(ckpt_path, map_location=device, weights_only=True)
    model.load_state_dict(best_ckpt["state_dict"])
    model.eval()

    test_metrics = evaluate(model, test_loader, criterion, device)
    print(
        f"Test Set (clean, n={len(test_ds)}): "
        f"acc={test_metrics['accuracy']*100:.2f}%, macro_f1={test_metrics['macro_f1']*100:.2f}%"
    )

    # Criterion #5 unseen-condition stress tests
    stress_results = {}
    for mode in ("dark_lighting", "bright_glare", "motion_blur"):
        s_ds = ParkingZoneDataset(SPLIT_DIR / "test", img_size=args.img_size, is_train=False, stress_mode=mode)
        s_loader = DataLoader(s_ds, batch_size=args.batch_size, shuffle=False, num_workers=args.num_workers)
        s_res = evaluate(model, s_loader, criterion, device)
        stress_results[mode] = {
            "accuracy": s_res["accuracy"],
            "macro_f1": s_res["macro_f1"],
            "loss": s_res["loss"],
        }
        print(f"Stress Test [{mode:13s}]: acc={s_res['accuracy']*100:.2f}%, macro_f1={s_res['macro_f1']*100:.2f}%", flush=True)

    latency = benchmark_latency(model, device, img_size=args.img_size)
    print(f"CPU Single-Frame Latency: {latency['mean_ms']} ms (p95={latency['p95_ms']} ms, {latency['fps']} FPS)", flush=True)

    # Export TorchScript for standalone deployment
    ts_path = MODELS_DIR / "parkpilot_zone_mobilenetv3.torchscript.pt"
    traced = torch.jit.trace(model, torch.randn(1, 3, args.img_size, args.img_size, device=device))
    traced.save(str(ts_path))

    # Plots
    plot_training_curves(history, MODELS_DIR / "training_curves.png")
    plot_confusion_matrix(np.array(test_metrics["confusion_matrix"]), MODELS_DIR / "confusion_matrix.png")

    # Save metadata & metrics
    metadata = {
        "project": "ParkPilot (CV-FP)",
        "model_arch": "mobilenet_v3_small",
        "num_parameters": total_params,
        "checkpoint_size_mb": round(ckpt_path.stat().st_size / (1024 * 1024), 2),
        "torchscript_size_mb": round(ts_path.stat().st_size / (1024 * 1024), 2),
        "input_size": [3, args.img_size, args.img_size],
        "normalize": {"mean": IMAGENET_MEAN, "std": IMAGENET_STD},
        "classes": CANONICAL_CLASSES,
        "class_to_idx": CLASS_TO_IDX,
        "recommended_confidence_threshold": 0.65,
        "zone_control_hints": ZONE_CONTROL_HINTS,
    }
    (MODELS_DIR / "model_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")

    full_metrics = {
        "training_seconds": round(total_train_sec, 1),
        "best_epoch": best_epoch,
        "dataset_splits": {"train": len(train_ds), "val": len(val_ds), "test": len(test_ds)},
        "hyperparameters": vars(args),
        "history": history,
        "test_clean": test_metrics,
        "test_stress": stress_results,
        "latency_cpu_fp32": latency,
    }
    (MODELS_DIR / "metrics.json").write_text(json.dumps(full_metrics, indent=2) + "\n")
    print(f"Saved model artifacts to {MODELS_DIR}")


if __name__ == "__main__":
    main()

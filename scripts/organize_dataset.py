#!/usr/bin/env python3
"""Organize and merge the 18 CV-FP dataset zip archives into 9 canonical classes
and create stratified train/val/test splits (70% / 15% / 15%).
"""

import json
import os
import random
import re
import shutil
import zipfile
from collections import defaultdict
from pathlib import Path
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parent.parent
DATASETS_DIR = REPO_ROOT / "datasets"
MERGED_DIR = DATASETS_DIR / "merged"
SPLIT_DIR = DATASETS_DIR / "split"
MANIFEST_PATH = DATASETS_DIR / "dataset_manifest.json"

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

# Handle typos and spacing variants in the raw zip filenames
DIST_ALIASES = {
    "far": "far",
    "moderate": "moderate",
    "modearet": "moderate",
    "near": "near",
}
POS_ALIASES = {
    "left": "left",
    "mid": "mid",
    "right": "right",
}

SPLIT_RATIOS = {"train": 0.70, "val": 0.15, "test": 0.15}
SEED = 42


def classify_zip_name(filename: str) -> str:
    stem = Path(filename).stem.lower()
    stem = re.sub(r"\(\d+\)", "", stem)
    stem = stem.replace("-samples", "").replace("_samples", "")
    tokens = [t for t in re.split(r"[\s_\-]+", stem) if t]
    if len(tokens) < 2:
        raise ValueError(f"Cannot parse class from zip filename: {filename}")
    dist = DIST_ALIASES.get(tokens[0])
    pos = POS_ALIASES.get(tokens[1])
    if not dist or not pos:
        raise ValueError(f"Unrecognized distance/position in {filename}: {tokens}")
    cls = f"{dist}_{pos}"
    if cls not in CANONICAL_CLASSES:
        raise ValueError(f"Parsed class {cls} not in canonical classes")
    return cls


def link_or_copy(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        dst.unlink()
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def main() -> None:
    zip_files = sorted(DATASETS_DIR.glob("*.zip"))
    if not zip_files:
        raise FileNotFoundError(f"No .zip files found in {DATASETS_DIR}")

    grouped_zips: dict[str, list[Path]] = defaultdict(list)
    for zp in zip_files:
        cls = classify_zip_name(zp.name)
        grouped_zips[cls].append(zp)

    missing = set(CANONICAL_CLASSES) - set(grouped_zips.keys())
    if missing:
        raise RuntimeError(f"Missing expected classes: {sorted(missing)}")

    # Clean previous organized outputs
    if MERGED_DIR.exists():
        shutil.rmtree(MERGED_DIR)
    if SPLIT_DIR.exists():
        shutil.rmtree(SPLIT_DIR)

    rng = random.Random(SEED)
    manifest = {
        "seed": SEED,
        "split_ratios": SPLIT_RATIOS,
        "classes": CANONICAL_CLASSES,
        "class_to_idx": {c: i for i, c in enumerate(CANONICAL_CLASSES)},
        "totals": {"valid": 0, "corrupt": 0, "train": 0, "val": 0, "test": 0},
        "per_class": {},
    }

    print(f"Found {len(zip_files)} zip archives across {len(grouped_zips)} categories.")

    for cls in CANONICAL_CLASSES:
        cls_merged_dir = MERGED_DIR / cls
        cls_merged_dir.mkdir(parents=True, exist_ok=True)

        cls_info = {
            "sources": [],
            "total": 0,
            "corrupt": 0,
            "splits": {"train": 0, "val": 0, "test": 0},
        }

        for src_idx, zp in enumerate(sorted(grouped_zips[cls]), start=1):
            src_files: list[Path] = []
            corrupt_count = 0
            with zipfile.ZipFile(zp, "r") as zf:
                members = [
                    m for m in zf.namelist()
                    if not m.endswith("/") and m.lower().endswith((".jpg", ".jpeg", ".png", ".webp"))
                ]
                members.sort()
                for m in members:
                    raw_name = Path(m).name
                    out_name = f"s{src_idx}_{raw_name}"
                    out_path = cls_merged_dir / out_name
                    data = zf.read(m)
                    # Verify image integrity
                    try:
                        out_path.write_bytes(data)
                        with Image.open(out_path) as im:
                            im.verify()
                        src_files.append(out_path)
                    except Exception:
                        corrupt_count += 1
                        if out_path.exists():
                            out_path.unlink()

            # Stratified split within each source archive so all environments are represented
            rng.shuffle(src_files)
            n = len(src_files)
            n_train = int(round(n * SPLIT_RATIOS["train"]))
            n_val = int(round(n * SPLIT_RATIOS["val"]))
            train_files = src_files[:n_train]
            val_files = src_files[n_train : n_train + n_val]
            test_files = src_files[n_train + n_val :]

            for split_name, flist in (("train", train_files), ("val", val_files), ("test", test_files)):
                for fp in flist:
                    link_or_copy(fp, SPLIT_DIR / split_name / cls / fp.name)
                cls_info["splits"][split_name] += len(flist)
                manifest["totals"][split_name] += len(flist)

            cls_info["sources"].append({
                "zip": zp.name,
                "prefix": f"s{src_idx}",
                "valid": len(src_files),
                "corrupt": corrupt_count,
            })
            cls_info["total"] += len(src_files)
            cls_info["corrupt"] += corrupt_count
            manifest["totals"]["valid"] += len(src_files)
            manifest["totals"]["corrupt"] += corrupt_count

        manifest["per_class"][cls] = cls_info
        s = cls_info["splits"]
        print(
            f"  {cls:15s}: total={cls_info['total']:4d} "
            f"(train={s['train']:3d}, val={s['val']:3d}, test={s['test']:3d}) "
            f"from {[x['zip'] for x in cls_info['sources']]}"
        )

    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2) + "\n")
    t = manifest["totals"]
    print(
        f"\nDone! Total valid images: {t['valid']} (corrupt: {t['corrupt']}) | "
        f"train={t['train']}, val={t['val']}, test={t['test']}"
    )
    print(f"Merged dir : {MERGED_DIR}")
    print(f"Split dir  : {SPLIT_DIR}")
    print(f"Manifest   : {MANIFEST_PATH}")


if __name__ == "__main__":
    main()

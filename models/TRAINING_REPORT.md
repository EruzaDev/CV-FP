# ParkPilot (CV-FP) — 9-Zone Parking Classifier Training Report

## 1. Dataset Organization & Merging

All 18 raw sample archives in `datasets/` (2 recording environments per category, including filename typo/spacing variants such as `modearet right -samples.zip`) were merged into **9 canonical spatial classes** using [`scripts/organize_dataset.py`](../scripts/organize_dataset.py).

- **Total valid images:** `9,289` (`0` corrupt images)
- **Stratified split:** `70%` train (`6,501`) / `15%` validation (`1,393`) / `15%` test (`1,395`), stratified within each `(class, source_zip)` pair so both recording environments are balanced across all splits (`seed = 42`).
- **Organized directories:**
  - `datasets/merged/<class>/` — merged images with source prefixes (`s1_`, `s2_`)
  - `datasets/split/{train,val,test}/<class>/` — stratified splits
  - `datasets/dataset_manifest.json` — full per-class and per-archive counts

| Class | Total | Train | Val | Test |
| --- | ---: | ---: | ---: | ---: |
| `far_left` | 1,039 | 727 | 156 | 156 |
| `far_mid` | 1,016 | 711 | 152 | 153 |
| `far_right` | 1,023 | 716 | 153 | 154 |
| `moderate_left` | 1,046 | 732 | 157 | 157 |
| `moderate_mid` | 1,045 | 732 | 157 | 156 |
| `moderate_right` | 1,046 | 732 | 157 | 157 |
| `near_left` | 1,015 | 710 | 152 | 153 |
| `near_mid` | 1,047 | 733 | 157 | 157 |
| `near_right` | 1,012 | 708 | 152 | 152 |
| **Total** | **9,289** | **6,501** | **1,393** | **1,395** |

---

## 2. Model & Training Specification (Aligned with CV-FP)

Trained via [`scripts/train_zone_classifier.py`](../scripts/train_zone_classifier.py) to meet ParkPilot's **offline mobile 20+ FPS** and **unseen-situation generalization** (Grading Criterion #5) requirements:

- **Backbone:** `MobileNetV3-Small` (ImageNet pretrained, `1,527,081` parameters, `5.95 MB` checkpoint / `6.23 MB` TorchScript)
- **Input Resolution:** `160 × 160` RGB (ImageNet normalized)
- **Training Schedule:** 7 epochs (`1` classifier warmup + `6` upper-block fine-tuning on `features[5:]` + classifier), `AdamW`, `CosineAnnealingLR`, label smoothing `0.05`, batch size `32`
- **Label-Safe Augmentations (Unseen Generalization):**
  - Label-preserving horizontal flip (`p = 0.5`): swaps `*_left ↔ *_right` while keeping `*_mid` unchanged
  - `ColorJitter(brightness=0.35, contrast=0.35, saturation=0.30, hue=0.04)`
  - `RandomAffine(degrees=8, translate=(0.04, 0.06), scale=(0.92, 1.08))`
  - `RandomErasing(p=0.15, scale=(0.02, 0.10))`

---

## 3. Evaluation Results

### 3.1 Held-Out Test Set (`n = 1,395`)

| Metric | Value |
| --- | ---: |
| **Test Accuracy** | **99.71%** (1,391 / 1,395) |
| **Macro Precision** | **99.72%** |
| **Macro Recall** | **99.71%** |
| **Macro F1** | **99.71%** |
| **Mean Confidence (Correct / Wrong)** | `0.9600` / `0.6523` |
| **CPU Inference Latency (FP32, single frame)** | **4.97 ms** (`p95 = 6.36 ms`, **201.3 FPS**) |

All 4 misclassifications across the entire 1,395-image test set were adjacent distance-band confusions (`near_left` → `moderate_left`), with **0% left/right directional errors**.

### 3.2 Confidence Gating (Lab 7 Stage 5 Low-Confidence Safe-Halt)

| Confidence Threshold | Coverage | Accepted Accuracy |
| :---: | :---: | :---: |
| `0.50` | 99.93% | 99.78% |
| **`0.65` (Recommended)** | **99.64%** | **99.86%** |
| `0.75` | 99.28% | 99.93% |
| `0.85` | 98.35% | 99.93% |

### 3.3 Unseen-Condition Stress Tests (Grading Criterion #5)

| Stress Condition | Test Accuracy | Macro F1 |
| --- | :---: | :---: |
| Clean Test Set | 99.71% | 99.71% |
| Dark Lighting (`0.60×` brightness, `0.85×` contrast) | **99.86%** | **99.86%** |
| Bright Glare (`1.40×` brightness, `1.20×` contrast) | **99.50%** | **99.50%** |
| Motion Blur (`5×5` Gaussian blur, `σ = 1.5`) | **97.63%** | **97.62%** |

---

## 4. Visual Artifacts & Usage

- Training curves: `models/training_curves.png`
- Test confusion matrix: `models/confusion_matrix.png`
- PyTorch checkpoint: `models/parkpilot_zone_mobilenetv3.pt`
- TorchScript export: `models/parkpilot_zone_mobilenetv3.torchscript.pt`
- Metadata & ParkPilot FSM `(v, w)` control mapping: `models/model_metadata.json`

### Running Inference
```bash
python3 scripts/predict_zone.py path/to/frame.jpg
```

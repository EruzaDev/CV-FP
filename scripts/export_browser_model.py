#!/usr/bin/env python3
"""Export the trained MobileNetV3-Small 9-zone classifier with fused Conv+BN layers
into a compact browser-ready bundle (JSON graph + Float16 binary weights) for offline
WebView / Capacitor Android inference inside `app/models/`.
"""

import json
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
from torchvision import models

REPO_ROOT = Path(__file__).resolve().parent.parent
CKPT_PATH = REPO_ROOT / "models" / "parkpilot_zone_mobilenetv3.pt"
META_PATH = REPO_ROOT / "models" / "model_metadata.json"
OUT_DIR = REPO_ROOT / "app" / "models"


def fuse_conv_bn(conv: nn.Conv2d, bn: nn.BatchNorm2d) -> tuple[np.ndarray, np.ndarray]:
    w = conv.weight.detach().float()
    b = conv.bias.detach().float() if conv.bias is not None else torch.zeros(conv.out_channels)
    mean = bn.running_mean.detach().float()
    var = bn.running_var.detach().float()
    gamma = bn.weight.detach().float()
    beta = bn.bias.detach().float()
    eps = bn.eps

    scale = gamma / torch.sqrt(var + eps)
    w_fused = w * scale.reshape(-1, 1, 1, 1)
    b_fused = (b - mean) * scale + beta
    return w_fused.cpu().numpy().astype(np.float32), b_fused.cpu().numpy().astype(np.float32)


class BinaryPacker:
    def __init__(self) -> None:
        self.chunks: list[bytes] = []
        self.offset = 0

    def add_fp16(self, arr: np.ndarray) -> dict:
        fp16 = np.ascontiguousarray(arr.astype(np.float16))
        raw = fp16.tobytes()
        entry = {
            "offset": self.offset,
            "length": int(fp16.size),
            "shape": list(arr.shape),
            "dtype": "float16",
        }
        self.chunks.append(raw)
        self.offset += len(raw)
        return entry

    def to_bytes(self) -> bytes:
        return b"".join(self.chunks)


def act_name(module: nn.Module | None) -> str:
    if module is None:
        return "none"
    if isinstance(module, nn.Hardswish):
        return "hardswish"
    if isinstance(module, nn.Hardsigmoid):
        return "hardsigmoid"
    if isinstance(module, nn.ReLU):
        return "relu"
    raise ValueError(f"Unsupported activation: {type(module)}")


def export_conv_bn_act(seq: nn.Sequential, packer: BinaryPacker) -> dict:
    conv = seq[0]
    bn = seq[1]
    act = seq[2] if len(seq) > 2 else None
    w, b = fuse_conv_bn(conv, bn)
    return {
        "type": "conv2d",
        "in_c": conv.in_channels,
        "out_c": conv.out_channels,
        "k": conv.kernel_size[0],
        "stride": conv.stride[0],
        "pad": conv.padding[0],
        "groups": conv.groups,
        "act": act_name(act),
        "weight": packer.add_fp16(w),
        "bias": packer.add_fp16(b),
    }


def export_se(se_mod: nn.Module, packer: BinaryPacker) -> dict:
    fc1: nn.Conv2d = se_mod.fc1
    fc2: nn.Conv2d = se_mod.fc2
    return {
        "type": "se",
        "in_c": fc1.in_channels,
        "squeeze_c": fc1.out_channels,
        "fc1_w": packer.add_fp16(fc1.weight.detach().cpu().numpy().reshape(fc1.out_channels, fc1.in_channels)),
        "fc1_b": packer.add_fp16(fc1.bias.detach().cpu().numpy()),
        "fc2_w": packer.add_fp16(fc2.weight.detach().cpu().numpy().reshape(fc2.out_channels, fc2.in_channels)),
        "fc2_b": packer.add_fp16(fc2.bias.detach().cpu().numpy()),
    }


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    ckpt = torch.load(CKPT_PATH, map_location="cpu", weights_only=True)
    meta = json.loads(META_PATH.read_text())

    model = models.mobilenet_v3_small(weights=None)
    model.classifier[-1] = nn.Linear(model.classifier[-1].in_features, len(ckpt["classes"]))
    model.load_state_dict(ckpt["state_dict"])
    model.eval()

    packer = BinaryPacker()
    layers: list[dict] = []

    # features[0]: initial Conv2dNormActivation
    layers.append(export_conv_bn_act(model.features[0], packer))

    # features[1..11]: InvertedResidual blocks
    for i in range(1, len(model.features) - 1):
        blk = model.features[i]
        sublayers = []
        for mod in blk.block:
            if isinstance(mod, nn.Sequential):
                sublayers.append(export_conv_bn_act(mod, packer))
            elif hasattr(mod, "fc1") and hasattr(mod, "fc2"):
                sublayers.append(export_se(mod, packer))
            else:
                raise ValueError(f"Unexpected submodule in features[{i}]: {type(mod)}")
        layers.append({
            "type": "inverted_residual",
            "use_res_connect": bool(blk.use_res_connect),
            "sublayers": sublayers,
        })

    # features[-1]: final Conv2dNormActivation
    layers.append(export_conv_bn_act(model.features[-1], packer))

    # Global average pool
    layers.append({"type": "global_avg_pool"})

    # Classifier: Linear -> Hardswish -> Dropout (identity in eval) -> Linear
    for mod in model.classifier:
        if isinstance(mod, nn.Linear):
            layers.append({
                "type": "linear",
                "in_f": mod.in_features,
                "out_f": mod.out_features,
                "weight": packer.add_fp16(mod.weight.detach().cpu().numpy()),
                "bias": packer.add_fp16(mod.bias.detach().cpu().numpy()),
            })
        elif isinstance(mod, (nn.Hardswish, nn.ReLU)):
            layers.append({"type": "act", "act": act_name(mod)})

    bin_bytes = packer.to_bytes()
    bin_path = OUT_DIR / "mobilenetv3_zone.bin"
    json_path = OUT_DIR / "mobilenetv3_zone.json"

    bin_path.write_bytes(bin_bytes)
    manifest = {
        "model_arch": "mobilenet_v3_small_fused",
        "weights_file": "mobilenetv3_zone.bin",
        "weights_bytes": len(bin_bytes),
        "input_size": ckpt["input_size"],
        "mean": ckpt["mean"],
        "std": ckpt["std"],
        "classes": ckpt["classes"],
        "recommended_confidence_threshold": meta["recommended_confidence_threshold"],
        "zone_control_hints": meta["zone_control_hints"],
        "layers": layers,
    }
    json_path.write_text(json.dumps(manifest, separators=(",", ":")))

    print(f"Exported {len(layers)} graph blocks to {json_path.name}")
    print(f"Weights binary: {bin_path.name} ({len(bin_bytes) / (1024 * 1024):.2f} MB)")


if __name__ == "__main__":
    main()

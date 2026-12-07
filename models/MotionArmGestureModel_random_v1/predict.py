"""Offline single-ROI prediction. stdout contains exactly one JSON object."""
import argparse
import hashlib
import json
from pathlib import Path

import torch
from PIL import Image
from model import build_model, build_preprocess, CLASS_TO_INDEX, CLASS_NAMES


def load_model(model_dir, device="cpu"):
    model_dir = Path(model_dir).resolve()
    config = json.loads((model_dir / "model_config.json").read_text(encoding="utf-8"))
    if config["class_to_index"] != CLASS_TO_INDEX:
        raise ValueError("Unexpected class mapping")
    if config["architecture"] != "torchvision.mobilenet_v3_small":
        raise ValueError("Unexpected architecture")
    expected_input = {
        "shape": [1, 3, 224, 224], "layout": "NCHW", "dtype": "float32",
        "color": "RGB", "resize": "whole_image_bilinear", "antialias": True,
        "center_crop": False, "scale": "0_1_before_normalization",
        "mean": [0.485, 0.456, 0.406], "std": [0.229, 0.224, 0.225],
    }
    if config["input"] != expected_input or config["num_classes"] != 2:
        raise ValueError("Model config does not match implemented preprocessing")
    weights_path = model_dir / config["weights_file"]
    actual = hashlib.sha256(weights_path.read_bytes()).hexdigest()
    if actual != config["weights_sha256"]:
        raise ValueError("Weight SHA256 mismatch")
    model = build_model(pretrained=False)
    model.load_state_dict(torch.load(weights_path, map_location="cpu", weights_only=True), strict=True)
    return model.to(device).eval()


def predict_image(model, image_path, device="cpu"):
    with Image.open(image_path) as im:
        x = build_preprocess()(im.convert("RGB")).unsqueeze(0).to(device)
    with torch.inference_mode():
        logits = model(x)[0].cpu()
        probs = logits.softmax(dim=0)
    index = int(probs.argmax())
    return {"label": CLASS_NAMES[index], "index": index,
            "probabilities": {name: float(probs[i]) for i, name in enumerate(CLASS_NAMES)},
            "logits": logits.tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--image", type=Path, required=True)
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cpu")
    args = parser.parse_args()
    torch.set_num_threads(4)
    model = load_model(args.model_dir, args.device)
    print(json.dumps(predict_image(model, args.image, args.device), ensure_ascii=False))


if __name__ == "__main__":
    main()

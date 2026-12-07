"""Exact model architecture and shared preprocessing for gesture_v1."""
from torch import nn
from torchvision.models import mobilenet_v3_small, MobileNet_V3_Small_Weights
from torchvision import transforms
from torchvision.transforms import InterpolationMode

CLASS_TO_INDEX = {"open": 0, "closed": 1}
CLASS_NAMES = ["open", "closed"]


def build_model(pretrained=False):
    weights = MobileNet_V3_Small_Weights.IMAGENET1K_V1 if pretrained else None
    model = mobilenet_v3_small(weights=weights)
    model.classifier[-1] = nn.Linear(model.classifier[-1].in_features, 2)
    return model


def build_preprocess():
    return transforms.Compose([
        transforms.Resize((224, 224), interpolation=InterpolationMode.BILINEAR,
                          antialias=True),
        transforms.ToTensor(),
        transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
    ])

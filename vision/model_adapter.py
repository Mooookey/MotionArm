"""Adapter for a trusted, local model package; inference dependencies stay separate."""
import importlib
import json
from pathlib import Path
import sys


def roi_bounds(width, height):
    side = int(min(width, height) * .85)
    return (width - side) // 2, (height - side) // 2, side


class ModelAdapter:
    def __init__(self, model_dir, class_to_index, device='cpu'):
        import torch
        self.torch = torch
        self.device = device
        self.model_dir = Path(model_dir).resolve()
        config = json.loads((self.model_dir / 'model_config.json').read_text(encoding='utf-8'))
        # Collection location is metadata; runtime always crops the center square.
        roi = config.get('camera_roi', {})
        if (roi.get('type') not in ('center_square', 'left_square')
                or roi.get('side_fraction_of_min_dimension') != .85
                or roi.get('mirror') is not False
                or roi.get('saved_dataset_images_already_cropped') is not True):
            raise ValueError('Model must use an unmirrored 85% square crop')
        if (set(class_to_index) != {'open', 'closed'}
                or sorted(class_to_index.values()) != [0, 1]
                or config.get('class_to_index') != class_to_index):
            raise ValueError('Configured class mapping must match model_config.json')
        self.mapping = class_to_index
        # Model packages are local trusted Python code. One model per client process.
        sys.path.insert(0, str(self.model_dir))
        model_module = importlib.import_module('model')
        predict_module = importlib.import_module('predict')
        if Path(model_module.__file__).resolve().parent != self.model_dir:
            raise ValueError('Conflicting model module already loaded')
        torch.set_num_threads(4)
        self.model = predict_module.load_model(self.model_dir, device)
        self.preprocess = model_module.build_preprocess()
        self.model_id = config.get('experiment', self.model_dir.name) + ':' + config['weights_sha256'][:16]
        with torch.inference_mode():
            self.model(torch.zeros(1, 3, 224, 224).to(device))

    def predict(self, frame):
        import cv2
        from PIL import Image
        height, width = frame.shape[:2]
        x, y, side = roi_bounds(width, height)
        rgb = cv2.cvtColor(frame[y:y + side, x:x + side], cv2.COLOR_BGR2RGB)
        tensor = self.preprocess(Image.fromarray(rgb)).unsqueeze(0).to(self.device)
        with self.torch.inference_mode():
            values = self.model(tensor)[0].softmax(dim=0).cpu().tolist()
        return {name: float(values[index]) for name, index in self.mapping.items()}

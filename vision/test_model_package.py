"""V3 release integrity and deployment crop independent from collection location."""
import hashlib
import json
from pathlib import Path
import unittest
from model_adapter import roi_bounds

class PackageTests(unittest.TestCase):
    def test_center_runtime_crop_even_with_left_collection(self):
        self.assertEqual(roi_bounds(1280,720),(334,54,612))
        self.assertEqual(roi_bounds(720,1280),(54,334,612))
    def test_distributed_weight_digest_and_named_classes(self):
        root=Path(__file__).resolve().parents[1]/'models/MotionArmGestureModel_v3'
        config=json.loads((root/'model_config.json').read_text())
        self.assertEqual(config['camera_roi']['type'],'left_square')
        self.assertEqual(config['class_to_index'],{'open':0,'closed':1})
        self.assertEqual(hashlib.sha256((root/'weights.pth').read_bytes()).hexdigest(),config['weights_sha256'])

if __name__=='__main__':unittest.main()

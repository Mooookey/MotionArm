"""CV serial slot and compact diagnostics regressions; no device access."""
import json
import unittest
from app.robot import RobotLink, decode

class RobotCvTransportTests(unittest.TestCase):
    def test_latest_only_slot_and_disarm_clear(self):
        link = RobotLink(lambda _:None, "TEST")
        first = dict(generation=1,sample_seq=4,state_id=1,gesture="open",age_ms=10)
        link.update_cv(first)
        first["gesture"] = "closed"
        self.assertEqual(link._cv_latest[0]["gesture"], "open")
        link.update_cv(dict(generation=1,sample_seq=5,state_id=2,gesture="closed",age_ms=20))
        self.assertEqual(link._cv_latest[0]["sample_seq"], 5)
        link.disarm()
        self.assertIsNone(link._cv_latest)
        self.assertEqual(link.heartbeat_until, 0)

    def test_invalid_slots_are_rejected(self):
        link = RobotLink(lambda _:None, "TEST")
        good = dict(generation=1,sample_seq=4,state_id=1,gesture="open",age_ms=0)
        for patch in ({"age_ms":251},{"age_ms":True},{"sample_seq":-1},{"gesture":"absent"},{"generation":2**32}):
            with self.subTest(patch=patch),self.assertRaises(ValueError):
                link.update_cv({**good,**patch})
        self.assertIsNone(link._cv_latest)

    def test_compact_wire_diagnostics_are_restored(self):
        wire = dict(v=3,type="gripper",seq=1,boot_id="robot",cv_v=1,source="CV",cv=[7,True,False,9,"WAIT_OPEN"])
        item = decode(json.dumps(wire).encode()+b"\n",3)
        self.assertEqual(item["cv"],dict(generation=7,enabled=True,ready=False,state_id=9,reason="WAIT_OPEN"))
        wire["cv"] = [1,True]
        with self.assertRaises(ValueError):
            decode(json.dumps(wire).encode()+b"\n",3)

if __name__ == "__main__":
    unittest.main()

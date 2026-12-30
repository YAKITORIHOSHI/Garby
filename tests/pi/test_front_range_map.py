import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "RasPi"))
from bridge_core import CoalescingBleQueue
from front_range_map import FrontRangeMap


class FrontRangeMapTests(unittest.TestCase):
    def setUp(self):
        self.sweep = FrontRangeMap()
        self.lease = {"id": "0123abcd", "by": "operator", "expiresAt": 103500}

    def poll(self, at, *, enabled=True, hot=False):
        return self.sweep.poll(self.lease, enabled=enabled, hot=hot, now=at, now_ms=round(at * 1000))

    def test_renewal_is_bounded_by_the_phone_expiration(self):
        self.assertEqual(self.poll(100), (("[TM:0123abcd]", 100.25), None))
        self.assertEqual(self.poll(100.25), (None, None))
        self.assertEqual(self.poll(100.5), (("[TM:0123abcd]", 100.75), None))
        keep, _ = self.poll(101.6)
        self.assertAlmostEqual(keep[1], 101.75)  # keep the 1.5 s executor lease plus relay budget
        self.assertEqual(self.poll(101.75), (None, None))
        self.assertEqual(self.poll(103.5), (None, None))
        self.assertFalse(self.sweep.accepts("0123abcd"))

    def test_reports_use_latest_valid_bearings_and_keep_acquisition_receipt_age(self):
        self.poll(100)
        for line in ("[TR:0123ABCD:8:600]", "[TR:0123abcd:x:600]", "[TR:0123abcd:9:4001]",
                     "[TR:0123abcd:9:0067]", "[TR:0123abcd:9:-0]", "[TR:0000ffff:8:600]"):
            self.sweep.observe(line, 100.1)
        self.assertIsNone(self.poll(100.2)[1])
        self.sweep.observe("[TR:0123abcd:8:564]", 100.3)
        self.sweep.observe("[TR:0123abcd:9:0]", 100.4)
        self.sweep.observe("[TR:0123abcd:g:-1]", 100.6)
        self.assertEqual(self.poll(100.75)[1], {"v": 1, "id": "0123abcd", "at": 100600, "bin": 16,
                                             "p": [[8, 564, 300], [9, 0, 200], [16, -1, 0]]})
        self.sweep.observe("[TR:0123abcd:8:562]", 100.9)
        self.assertIsNone(self.poll(100.95)[1])  # at most four frames per second
        self.assertIsNone(self.poll(101, hot=True)[1])
        self.assertEqual(self.poll(101.25, hot=True)[1]["p"][0], [8, 562, 0])
        self.sweep.observe("[TR:0123abcd:8:580]", 101.4)
        self.assertIsNone(self.poll(102.65)[1])  # don't republish stale frames

    def test_profile_preserves_extra_bearings_and_the_legacy_frame(self):
        self.poll(100)
        for code, mm, at in (("8", 750, 100.1), ("9", 752, 100.15), ("o", 0, 100.2), ("p", 515, 100.25)):
            self.sweep.observe(f"[TR:0123abcd:{code}:{mm}]", at)
        _, frame = self.poll(100.3)
        self.assertEqual(frame, {
            "v": 1, "id": "0123abcd", "at": 100150, "bin": 9,
            "p": [[8, 750, 50], [9, 752, 0]],
            "profile": {"at": 100250, "bin": 17,
                        "p": [[15, 0, 50], [16, 750, 150], [17, 515, 0], [18, 752, 100]]},
        })

        self.lease["expiresAt"] = 108000
        self.sweep.observe("[TR:0123abcd:p:-1]", 104.5)
        self.assertEqual(self.poll(104.5)[1], {
            "v": 1, "id": "0123abcd", "profile": {"at": 104500, "bin": 17, "p": [[17, -1, 0]]},
        })

    def test_orphan_points_and_lapsed_leases_cannot_fill_a_new_sweep(self):
        self.poll(100)
        self.sweep.observe("[TR:0123abcd:8:564]", 100.1)
        self.poll(100.2, enabled=False)
        self.sweep.observe("[TR:0123abcd:9:560]", 100.3)
        self.lease["id"] = "fedcba98"
        self.assertFalse(self.sweep.accepts("0123abcd"))
        self.assertIsNone(self.poll(100.4)[1])
        self.sweep.observe("[TR:fedcba98:7:850]", 100.5)
        self.assertEqual(self.poll(100.6)[1]["p"], [[7, 850, 0]])
        self.lease["expiresAt"] = 109500
        self.sweep.observe("[TR:fedcba98:9:852]", 105.5)
        self.assertEqual(self.poll(105.6)[1]["p"], [[9, 852, 0]])

    def test_diagnostic_renewals_never_evict_pending_traffic(self):
        mailbox = CoalescingBleQueue(maxlen=2)
        mailbox.put_nowait("[TM:0123abcd]")
        mailbox.put_nowait("[TM:fedcba98]", expires_at=105)
        mailbox.put_nowait("[OP:123:ESTOP]")
        self.assertEqual(mailbox.get_nowait(), "[OP:123:ESTOP]")
        self.assertEqual(mailbox.get_entry_nowait(), ("[TM:fedcba98]", 105))
        mailbox.put_nowait("[TM:0123abcd]")
        mailbox.put_nowait("P:1|F=O|B=C")
        mailbox.put_nowait("P:2|F=S|B=C")
        mailbox.put_nowait("[OP:123:ESTOP]")
        mailbox.put_nowait("[TM:fedcba98]")
        self.assertEqual(mailbox.get_nowait(), "[OP:123:ESTOP]")
        self.assertEqual(mailbox.get_nowait(), "P:2|F=S|B=C")

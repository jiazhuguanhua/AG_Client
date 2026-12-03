import sys
import unittest
from collections import namedtuple
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ag_uav" / "src"))
from ag_uav.inventory import Inventory, missing_mask

Report = namedtuple("Report", "kind content")


class InventoryTest(unittest.TestCase):
    def test_read_is_non_consuming_and_updates_are_per_kind(self):
        inventory = Inventory()
        inventory.store([Report(2, "report-2"), Report(0, "target")])
        first = inventory.snapshot()
        self.assertEqual(first, inventory.snapshot())
        self.assertEqual(missing_mask(first[1]), 0b010)

        inventory.store([Report(0, "new target"), Report(1, "report-1")])
        version, entries = inventory.snapshot()
        self.assertNotEqual(version, first[0])
        self.assertEqual([entry.content for entry in entries], ["new target", "report-1", "report-2"])
        self.assertEqual(missing_mask(entries), 0)

    def test_empty_peer_after_restart_does_not_clear_latch(self):
        inventory = Inventory()
        self.assertEqual(missing_mask(inventory.snapshot()[1]), 0b111)
        inventory.store([Report(1, "only report")])
        first = inventory.snapshot()
        inventory.store([])
        inventory.store([Report(1, "only report")])
        self.assertEqual(first, inventory.snapshot())


if __name__ == "__main__":
    unittest.main()

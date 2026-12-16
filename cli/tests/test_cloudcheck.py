"""PCD fixtures plus optional read-only WLR-722 runs from the local archive."""

import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cloudcheck import check_clouds


def pcd(mode, body):
    return (
        b"# .PCD v0.7\nVERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
        b"COUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA " + mode.encode() + b"\n" + body
    )


def compressed(tokens, original=24):
    return pcd("binary_compressed", struct.pack("<II", len(tokens), original) + tokens)


class CloudTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run_dir = Path(tmp.name) / "trial"
        self.folder = self.run_dir / "data/trial"
        self.folder.mkdir(parents=True)
        (self.folder / "index.txt").write_bytes(
            b"0 0 0\n0 0 0 ./data/trial//0.pcd\n5 1 0 ./data/trial/5.pcd\n# functional points\n"
        )
        self.global_file = self.folder / "global.pcd"
        self.global_file.write_bytes(compressed(b"\x17" + bytes(24)))
        (self.folder / "0.pcd").write_bytes(pcd("binary", bytes(24)))
        (self.folder / "5.pcd").write_bytes(pcd("ascii", b"1 2 3\n4 5 6\n"))

    def test_all_formats_and_lzf_overlap(self):
        self.assertEqual(check_clouds(self.run_dir), {"global.pcd": 2, "0.pcd": 2, "5.pcd": 2})
        # One literal byte then an extended copy of 23 bytes from distance 1.
        self.global_file.write_bytes(compressed(b"\x00X\xe0\x0e\x00"))
        self.assertEqual(check_clouds(self.run_dir)["global.pcd"], 2)

    def test_reject_corruption_at_each_layer(self):
        original = self.global_file.read_bytes()
        for bad in (
            b"not a point cloud\n",
            original.replace(b"x y z", b"i y z"),
            original.replace(b"2\nHEIGHT", b"3\nHEIGHT"),
            original.replace(b"4 4 4", b"4 4"),
            original.replace(b"F F F", b"F J F"),
            original.replace(b"1 1 1", b"0 1 1"),
            original[:-1],
            original + b"\x00",
            compressed(b"\x17" + bytes(24), 25),
            compressed(b"\xe0\x0f\x00"),
            compressed(b"\x00X\xe0"),
            compressed(b"\x00X"),
            compressed(b"\x17" + bytes(22)),
            pcd("binary", bytes(23)),
            pcd("binary", bytes(25)),
            pcd("ascii", b"1 2 3\n"),
            pcd("ascii", b"1 2 3\n4 5 nan\n"),
            pcd("ascii", b"1 2\n4 5 6\n"),
            pcd("zip", b"xyz"),
        ):
            self.global_file.write_bytes(bad)
            with self.subTest(data=bad), self.assertRaisesRegex(ValueError, "global.pcd"):
                check_clouds(self.run_dir)

    def test_missing_or_bad_tile(self):
        tile = self.folder / "5.pcd"
        tile.write_bytes(b"damaged")
        with self.assertRaisesRegex(ValueError, "5.pcd"):
            check_clouds(self.run_dir)
        tile.unlink()
        with self.assertRaises(OSError):
            check_clouds(self.run_dir)

    def test_archived_wlr722_clouds(self):
        full = os.environ.get("LITE3_FULL_ARCHIVE")
        if not full:
            self.skipTest("需要设置 LITE3_FULL_ARCHIVE 指向包含完整点云的 Jetson 归档根目录")
        run = (
            Path(full).expanduser().resolve()
            / "lite3_lightning_wlr722_20261130"
            / "runs/live_g2p5trial_20261201-201328-480516611"
        )
        self.assertTrue(run.is_dir(), f"LITE3_FULL_ARCHIVE 缺少建图目录 {run}")
        self.assertEqual(check_clouds(run), {"global.pcd": 55789, "0.pcd": 55788})


if __name__ == "__main__":
    unittest.main()

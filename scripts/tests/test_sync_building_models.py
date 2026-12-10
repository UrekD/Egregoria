import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "sync_building_models.py"
SPEC = importlib.util.spec_from_file_location("sync_building_models", SCRIPT)
sync = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sync)


class SyncTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.out = self.root / "out" / "egregoria"
        self.out.mkdir(parents=True)
        self.buildings = self.root / "assets/models/buildings"
        self.props = self.root / "assets/models/props"
        paths = patch.multiple(sync, REPO=self.root, DEST=self.buildings, PROPS=self.props)
        paths.start()
        self.addCleanup(paths.stop)
        self.assets = {}
        self.kinds = {}
        for name in sync.EXTRA_PROP_KINDS:
            self.prop(name)
        self.building("residential_low_a", noprops=True)
        self.building("residential_low_b")
        self.prop("bench")
        self.write_manifest()

    def export(self, file, data):
        path = self.out / file
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        return path.relative_to(self.root).as_posix()

    def building(self, name, noprops=False):
        self.assets[name] = {
            "category": "buildings",
            "size_m": [16, 16, 8],
            "glb": self.export(f"{name}.glb", name.encode()),
        }
        if noprops:
            self.assets[name]["noprops"] = self.export(f"{name}.noprops.glb", b"unbaked")

    def prop(self, key):
        self.kinds[key] = self.export(f"props/{key}/{key}.glb", key.encode())

    def write_manifest(self):
        (self.out / "manifest.json").write_text(
            json.dumps({"assets": self.assets, "prop_kinds": self.kinds})
        )

    def run_sync(self, *args):
        with patch("sys.argv", [str(SCRIPT), "--blender-out", str(self.out), *args]):
            return sync.main()

    def seed_indexes(self):
        patterns = [arg for key in (*self.assets, *self.kinds) for arg in ("--only", key)]
        self.assertEqual(self.run_sync(*patterns), 0)

    def test_default_sync_and_check_use_all_assets(self):
        self.assertEqual(self.run_sync("--check"), 1)
        self.assertFalse((self.buildings / "manifest.tsv").exists())
        self.assertFalse((self.props / "manifest.tsv").exists())
        self.assertEqual(self.run_sync(), 0)
        self.assertEqual(len(sync.existing_rows(self.buildings / "manifest.tsv")), 2)
        self.assertEqual(len(sync.existing_rows(self.props / "manifest.tsv")), 5)
        self.assertEqual(self.run_sync("--check"), 0)

    def test_filtered_sync_retains_rows_absent_from_the_export(self):
        self.seed_indexes()
        retained = [
            (self.buildings, "residential_low_a"),
            (self.props, "bench"),
            (self.props, "car_wagon"),
        ]
        before = [sync.existing_rows(folder / "manifest.tsv")[key] for folder, key in retained]
        self.assets.pop("residential_low_a")
        self.kinds.pop("bench")
        self.kinds.pop("car_wagon")
        # A partial export need not contain the source files of unrelated rows.
        (self.root / self.kinds["car_compact"]).unlink()
        (self.root / self.assets["residential_low_b"]["glb"]).write_bytes(b"new")
        self.write_manifest()

        self.assertEqual(self.run_sync("--only", "*_b"), 0)
        for (folder, key), old in zip(retained, before):
            self.assertEqual(sync.existing_rows(folder / "manifest.tsv")[key], old)
        self.assertEqual((self.buildings / "residential_low_b.glb").read_bytes(), b"new")
        self.assertEqual(self.run_sync("--only", "*_b", "--check"), 0)

    def test_filtered_check_reads_all_retained_digests(self):
        self.seed_indexes()
        for file in (
            self.buildings / "residential_low_a.glb",
            self.buildings / "residential_low_a.noprops.glb",
            self.props / "bench/bench.glb",
        ):
            with self.subTest(file=file.name):
                original = file.read_bytes()
                file.write_bytes(b"changed")
                self.assertEqual(self.run_sync("--only", "*_b", "--check"), 1)
                self.assertEqual(file.read_bytes(), b"changed")
                file.write_bytes(original)

    def test_filtered_sync_updates_all_keys_for_a_shared_prop_file(self):
        self.prop("tree_round")
        self.kinds["tree"] = self.kinds["tree_round"]
        self.write_manifest()
        source = self.root / self.kinds["tree"]
        # A filtered install includes all export aliases for the selected file.
        self.assertEqual(self.run_sync("--only", "tree"), 0)
        self.assertEqual(self.run_sync("--only", "tree", "--check"), 0)
        source.write_bytes(b"new tree")
        # A partial export can omit an alias that the installed index still uses.
        del self.kinds["tree_round"]
        self.write_manifest()

        self.assertEqual(self.run_sync("--only", "tree", "--check"), 1)
        self.assertEqual(self.run_sync("--only", "tree"), 0)
        rows = sync.existing_rows(self.props / "manifest.tsv")
        for key in ("tree", "tree_round"):
            self.assertEqual(rows[key].split("\t")[2], sync.sha256(source))
        self.assertEqual(self.run_sync("--only", "tree", "--check"), 0)

    def test_conflicting_shared_exports_are_rejected_before_copying(self):
        self.prop("tree")
        self.kinds["tree_round"] = self.export("extra/tree/tree.glb", b"different")
        self.write_manifest()

        for options in ((), ("--check",)):
            with self.assertRaisesRegex(SystemExit, "conflicting exports for props/tree/tree.glb"):
                self.run_sync("--only", "tree", "--only", "*_a", *options)
            self.assertFalse(self.buildings.exists())
            self.assertFalse(self.props.exists())


if __name__ == "__main__":
    unittest.main()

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
        models = self.root / "assets/models"
        paths = patch.multiple(
            sync,
            REPO=self.root,
            DEST=models / "buildings",
            PROPS=models / "props",
            MODELS=models,
        )
        paths.start()
        self.addCleanup(paths.stop)
        self.assets = {}
        self.kinds = {}
        for name in sync.EXTRA_PROP_KINDS:
            self.prop(name)
        self.building("residential_low_a", noprops=True)
        self.building("residential_low_b")
        self.prop("bench")
        self.vehicle("lorry")
        self.service("water_pump", noprops=True)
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

    def prop(self, key, file=None, data=None):
        self.kinds[key] = self.export(
            file or f"props/{key}/{key}.glb", data if data is not None else key.encode()
        )

    def vehicle(self, name):
        self.assets[name] = {
            "category": "vehicles",
            "size_m": [6, 2, 3],
            "glb": self.export(f"{name}.glb", name.encode()),
        }

    def service(self, name, noprops=False):
        self.assets[name] = {
            "category": "services",
            "size_m": [10, 10, 8],
            "glb": self.export(f"{name}.glb", name.encode()),
        }
        if noprops:
            self.assets[name]["noprops"] = self.export(f"{name}.noprops.glb", b"unbaked")

    def write_manifest(self):
        (self.out / "manifest.json").write_text(
            json.dumps({"assets": self.assets, "prop_kinds": self.kinds})
        )

    def run_sync(self, *args):
        with patch("sys.argv", [str(SCRIPT), "--blender-out", str(self.out), *args]):
            return sync.main()

    def tsv(self, path):
        return path.read_text().splitlines()

    def rows(self, path):
        return {line.split("\t")[0]: line for line in self.tsv(path) if line and not line.startswith("#")}

    def test_default_sync_writes_every_manifest_and_check_passes(self):
        models = self.root / "assets/models"
        self.assertEqual(self.run_sync("--check"), 1)
        self.assertFalse((models / "buildings/manifest.tsv").exists())
        self.assertEqual(self.run_sync(), 0)
        for path in (
            models / "buildings/manifest.tsv",
            models / "props/manifest.tsv",
            models / "vehicles.tsv",
            models / "services.tsv",
        ):
            self.assertTrue(path.is_file(), path)
        self.assertEqual(len(self.rows(models / "vehicles.tsv")), 1)
        self.assertEqual(len(self.rows(models / "services.tsv")), 1)
        self.assertEqual(self.run_sync("--check"), 0)

    def test_shared_prop_export_is_one_copy_with_every_alias(self):
        # Two export aliases of the same file: one managed copy, a row per alias, one digest.
        self.prop("tree")
        self.kinds["tree_round"] = self.kinds["tree"]
        self.write_manifest()
        self.assertEqual(self.run_sync(), 0)
        rows = self.rows(self.root / "assets/models/props/manifest.tsv")
        for key in ("tree", "tree_round"):
            self.assertEqual(rows[key].split("\t")[2], rows["tree"].split("\t")[2])
        self.assertEqual(rows["tree"].split("\t")[1], "props/tree/tree.glb")
        # A single file on disk backs both aliases.
        self.assertEqual(
            len(list((self.root / "assets/models/props/tree").glob("*.glb"))), 1
        )
        self.assertEqual(self.run_sync("--check"), 0)

    def test_conflicting_shared_exports_are_rejected_before_copying(self):
        self.prop("tree")
        self.kinds["tree_round"] = self.export("extra/tree/tree.glb", b"different")
        self.write_manifest()
        with self.assertRaisesRegex(SystemExit, "conflicting exports for props/tree/tree.glb"):
            self.run_sync()
        self.assertFalse((self.root / "assets/models/buildings").exists())
        self.assertFalse((self.root / "assets/models/props").exists())

    def test_a_changed_glb_is_reported_by_check(self):
        self.assertEqual(self.run_sync(), 0)
        building = self.root / "assets/models/buildings/residential_low_b.glb"
        building.write_bytes(b"drifted")
        self.assertEqual(self.run_sync("--check"), 1)
        self.assertEqual(building.read_bytes(), b"drifted")

    def test_removed_export_still_checks_its_committed_row(self):
        self.assertEqual(self.run_sync(), 0)
        del self.assets["residential_low_b"]
        self.write_manifest()
        # The committed row's file is gone from the export; --check must not silently pass.
        self.assertEqual(self.run_sync("--check"), 1)

    def test_services_header_names_the_noprops_column(self):
        header = sync.SERVICES_HEADER.split("  (")[0].split("\t")
        self.assertEqual(header[-1], "noprops_sha256")
        # Every generated services row carries that column.
        self.assertEqual(self.run_sync(), 0)
        for line in self.tsv(self.root / "assets/models/services.tsv"):
            if line and not line.startswith("#"):
                self.assertEqual(len(line.split("\t")), len(header))


if __name__ == "__main__":
    unittest.main()
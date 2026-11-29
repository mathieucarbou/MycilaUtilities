import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ".github/scripts/update-version.py"


class UpdateVersionTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        for name in (SCRIPT, "library.json", "library.properties", "src/MycilaUtilities.h"):
            target = self.root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
        self.current = json.loads((self.root / "library.json").read_text())["version"]
        (self.root / "README.md").write_text(f"Release v{self.current}; dependency {self.current}.1\n")
        (self.root / "docs" / "site").mkdir(parents=True)
        (self.root / "docs" / "site" / "index.html").write_text(f"Version {self.current}\n")
        (self.root / "docs" / "site" / "image.jpeg").write_bytes(b"\xff\xd8\x00")

    def run_script(self, *args):
        return subprocess.run(
            ["python3", str(self.root / SCRIPT), *args],
            cwd=self.root, capture_output=True, text=True
        )

    def test_updates_all_version_fields_and_documentation(self):
        result = self.run_script("12.34.56")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads((self.root / "library.json").read_text())["version"], "12.34.56")
        self.assertIn("version=12.34.56\n", (self.root / "library.properties").read_text())
        header = (self.root / "src" / "MycilaUtilities.h").read_text()
        self.assertIn('MYCILA_UTILITIES_VERSION          "12.34.56"', header)
        self.assertIn("MYCILA_UTILITIES_VERSION_MAJOR    12", header)
        self.assertIn("MYCILA_UTILITIES_VERSION_MINOR    34", header)
        self.assertIn("MYCILA_UTILITIES_VERSION_REVISION 56", header)
        self.assertEqual((self.root / "README.md").read_text(), f"Release v12.34.56; dependency {self.current}.1\n")
        self.assertEqual((self.root / "docs/site/index.html").read_text(), "Version 12.34.56\n")
        self.assertEqual((self.root / "docs/site/image.jpeg").read_bytes(), b"\xff\xd8\x00")
        self.assertEqual(self.run_script("12.34.56").returncode, 0)

    def test_rejects_invalid_versions_without_changes(self):
        original = (self.root / "library.json").read_bytes()
        for args in ((), ("1.2",), ("1.2.3.4",), ("01.2.3",), ("1.2.3-beta",), ("1.2.3", "4")):
            with self.subTest(args=args):
                result = self.run_script(*args)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("usage:", result.stderr)
                self.assertEqual((self.root / "library.json").read_bytes(), original)

    def test_rejects_inconsistent_declarations_before_writing(self):
        properties = self.root / "library.properties"
        properties.write_text(properties.read_text().replace(f"version={self.current}", "version=9.9.9"))
        original = (self.root / "library.json").read_bytes()
        result = self.run_script("1.2.3")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("library.properties", result.stderr)
        self.assertEqual((self.root / "library.json").read_bytes(), original)

    def test_rejects_inconsistent_header_before_writing(self):
        header = self.root / "src" / "MycilaUtilities.h"
        header.write_text(header.read_text().replace(
            f"MYCILA_UTILITIES_VERSION_REVISION {self.current.split('.')[2]}",
            "MYCILA_UTILITIES_VERSION_REVISION invalid"
        ))
        original = (self.root / "library.properties").read_bytes()
        result = self.run_script("1.2.3")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("MYCILA_UTILITIES_VERSION_REVISION", result.stderr)
        self.assertEqual((self.root / "library.properties").read_bytes(), original)


if __name__ == "__main__":
    unittest.main()

"""Accept GitHub repository links as copied from chat or Markdown."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/Control Center"))
from github_modules import github_link, prepare_steps


class GitHubModuleLinkTests(unittest.TestCase):
    def test_repository_link_wrappers(self):
        raw = "https://github.com/youssefradwan/MPCC-Fine-tuned"
        for copied in (raw, f"[{raw}]({raw})", f"< {raw} >", f"[MPCC](<{raw}>)", f"\ufeff{raw}\u200b"):
            with self.subTest(copied=copied):
                self.assertEqual(github_link(copied).url, raw + ".git")

    def test_markdown_preserves_checkout_reference(self):
        repo = "https://github.com/example/control"
        link = github_link(f"[Controller]({repo}/tree/feature/drive/src/controller)")
        self.assertEqual(link.page, repo + "/tree/feature/drive/src/controller")

    def test_markdown_requires_a_github_link(self):
        with self.assertRaises(ValueError):
            github_link("[github.com/example/control](https://example.com/control)")

    def test_discovers_solver_scripts_without_repo_or_package_names(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / "src" / "test_vehicle"
            (package / "scripts").mkdir(parents=True)
            root_script = root / "build_solvers.sh"
            package_script = package / "scripts" / "build_solver.sh"
            root_script.touch()
            package_script.touch()
            self.assertEqual(prepare_steps({root: {}, package: {}}),
                             {root_script.resolve(): root, package_script.resolve(): package})

    def test_explicit_prepare_takes_precedence(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "build_solver.sh").touch()
            custom = root / "prepare.sh"
            custom.touch()
            self.assertEqual(prepare_steps({root: {"prepare": "prepare.sh"}}), {custom.resolve(): root})

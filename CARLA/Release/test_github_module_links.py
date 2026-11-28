"""Accept GitHub repository links as copied from chat or Markdown."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/Control Center"))
from github_modules import github_link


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

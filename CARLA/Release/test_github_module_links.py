"""Accept GitHub repository links as copied from chat or Markdown."""

from pathlib import Path
import os
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/Control Center"))
from github_modules import github_link, prepare_build, prepare_steps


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

    def test_missing_avx512_kernels_retry_through_workspace_modules_symlink(self):
        with tempfile.TemporaryDirectory() as directory:
            test = Path(directory)
            systems = test / "Simulation/Systems"
            source = systems / "upstream"
            source.mkdir(parents=True)
            modules = test / "Modules"
            modules.symlink_to(systems, target_is_directory=True)
            project = source / "solver/CMakeLists.txt"
            project.parent.mkdir()
            original = "project(blasfeo C ASM)\n"
            project.write_text(original)
            script = source / "build_solver.sh"
            script.write_text("""set -e
if grep -q 'ASURT CPU fallback' solver/CMakeLists.txt; then
    test ! -e CMakeCache.txt
    mkdir -p install/lib
    exit 0
fi
printf '%s\\n' 'CMAKE_PROJECT_NAME:STATIC=blasfeo' 'TARGET:UNINITIALIZED=X64_INTEL_SKYLAKE_X' \
    "CMAKE_HOME_DIRECTORY:INTERNAL=$(pwd -P)/solver" > CMakeCache.txt
echo 'undefined reference to kernel_sgemm_nt_4x4_vs_lib4ccc'
exit 1
""")
            metadata = {source: {}}
            with (test / "build.log").open("w") as log:
                staged, locations = prepare_build([], source, modules / "build", prepare_steps(metadata), metadata,
                                                  os.environ.copy(), log)
            self.assertEqual(project.read_text(), original)
            self.assertEqual(staged.parent.name, "prepare-retry")
            self.assertTrue((locations[1] / "lib").is_dir())

    def test_module_declared_fallback_has_clean_build_outputs(self):
        with tempfile.TemporaryDirectory() as directory:
            test = Path(directory)
            source = test / "upstream"
            source.mkdir()
            (source / "prepare.sh").write_text("touch incomplete\nexit 1\n")
            (source / "fallback.sh").write_text(
                'set -e\ntest ! -e incomplete\nmkdir -p "$ASURT_MODULE_DEPENDENCY_PREFIX/lib"\n'
            )
            metadata = {source: {"prepare": "prepare.sh", "prepare_fallback": "fallback.sh"}}
            with (test / "build.log").open("w") as log:
                staged, locations = prepare_build([], source, test / "build", prepare_steps(metadata), metadata,
                                                  os.environ.copy(), log)
            self.assertEqual(staged.parent.name, "prepare-retry")
            self.assertTrue((locations[0] / "lib").is_dir())

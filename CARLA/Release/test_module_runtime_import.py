"""Imported ROS module runtime contracts, with no simulator or network."""
from pathlib import Path
from io import StringIO
import json
import os
import subprocess
import sys
import tempfile
import unittest
import zipfile
from unittest.mock import MagicMock, patch

CARLA = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARLA / "Tools/Control Center"), str(CARLA / "Tools/RViz")]
import github_modules as imports
import module_control as registry


class ModuleRuntimeImportTests(unittest.TestCase):
    def module(self, **overrides):
        settings = {"label": "Team planner", "group": "PathPlanning", "topic": "/team/path",
                    "binary": "/test/install/team/lib/team/planner_node", "setup": "/test/install/local_setup.bash",
                    "zip": {"source": "/test/source"}, "edited": True}
        settings.update(overrides)
        with patch.object(registry, "shipped_modules", return_value=[]):
            return registry.definitions({"team_planner": settings})[0]

    def test_imported_planner_uses_sim_time_without_overriding_explicit_value(self):
        command = self.module().command()
        self.assertIn("use_sim_time:=true", command)
        self.assertEqual(command.count("use_sim_time:=true"), 1)
        manual = self.module(zip=None)
        self.assertNotIn("use_sim_time:=true", manual.command())
        explicit = self.module(arguments=["--ros-args", "-p", "use_sim_time:=false"]).command()
        self.assertIn("use_sim_time:=false", explicit)
        self.assertNotIn("use_sim_time:=true", explicit)
        with_config = self.module(group="Path Planning", arguments=["--ros-args", "--params-file", "/test/config.yaml"]).command()
        self.assertLess(with_config.index("use_sim_time:=true"), with_config.index("--params-file"))

    def test_executable_controller_keeps_drive_relay_remaps(self):
        from dataclasses import replace
        controller = self.module(group="Control", drive_topic="/team/command", planner_input_topic="/team/reference")
        command = replace(controller, controller_relay=True).command()
        self.assertIn("use_sim_time:=true", command)
        self.assertIn("/team/reference:=/asurt/control/reference_path", command)
        self.assertIn("/team/command:=/asurt/control/controller_command", command)

    def test_launch_import_rejects_controller_and_ros_node_remaps(self):
        runtime = {"entrypoint_kind": "launch", "launch_sim_time": True, "dependency_profile": "cpu"}
        settings = {"binary": "/test/share/team/launch/planner.launch.py", "zip": {"runtime": runtime}}
        command = self.module(**settings).command()
        self.assertEqual(command[-2:], ["@ros-launch", "use_sim_time:=true"])
        override = self.module(**settings, arguments=["use_sim_time:=false"]).command()
        self.assertEqual(override[-1], "use_sim_time:=false")
        self.assertNotIn("use_sim_time:=true", override)
        with self.assertRaisesRegex(ValueError, "drive safety"):
            self.module(**settings, group="Control", drive_topic="/drive")
        with self.assertRaisesRegex(ValueError, "without node remaps"):
            self.module(**settings, arguments=["--ros-args", "-r", "/a:=/b"])
        with self.assertRaisesRegex(ValueError, "declare and forward"):
            self.module(binary=settings["binary"], zip={"runtime": dict(runtime, launch_sim_time=False)})

    def test_entrypoint_discovery_and_explicit_preference(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / "source"
            source.mkdir()
            binary = root / "install/team/lib/team/planner_node"
            launch = root / "install/team/share/team/launch/demo.launch.py"
            for path in (binary, launch):
                path.parent.mkdir(parents=True)
                path.touch()
            binary.chmod(0o755)
            entries = imports.installed_entrypoints(root / "install", {"team": source})
            self.assertEqual(set(entries), {"team/planner_node", "team/launch/demo.launch.py"})
            self.assertEqual(imports.preferred_entrypoint(entries, {root: {"preferred_launch": "demo.launch.py"}}),
                             "team/launch/demo.launch.py")
            self.assertEqual(imports.preferred_entrypoint(entries, {source: {"preferred_executable": "planner_node"}}),
                             "team/planner_node")
            with self.assertRaisesRegex(ValueError, "exactly one"):
                imports.preferred_entrypoint(entries, {source: {"preferred_executable": "missing"}})
            with self.assertRaisesRegex(ValueError, "Conflicting"):
                imports.preferred_entrypoint(entries, {source: {"preferred_executable": "planner_node",
                                                                 "preferred_launch": "demo.launch.py"}})

    def test_cpu_gpu_requirements_are_explicit_and_confined(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ("requirements.txt", "cpu.txt", "cuda.txt"):
                (root / name).touch()
            metadata = {root: {"requirements_cpu": "cpu.txt", "requirements_gpu": "cuda.txt"}}
            self.assertEqual(imports.dependency_requirements(metadata, "default"), [root / "requirements.txt"])
            self.assertEqual(imports.dependency_requirements(metadata, "cpu"), [root / "cpu.txt"])
            self.assertEqual(imports.dependency_requirements(metadata, "gpu"), [root / "cuda.txt"])
            self.assertEqual(imports.dependency_requirements({root: {}}, "gpu"), [root / "requirements.txt"])
            with self.assertRaisesRegex(ValueError, "inside the checkout"):
                imports.dependency_requirements({root: {"requirements_gpu": "../outside"}}, "gpu")
            (root / "requirements-gpu.txt").touch()
            self.assertEqual(imports.dependency_requirements({root: {}}, "gpu"), [root / "requirements-gpu.txt"])

    def test_dependency_probe_rejects_conflicting_isolated_distributions(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp)
            for name in ("onnxruntime", "onnxruntime-gpu"):
                dist = target / f"{name.replace('-', '_')}-1.0.dist-info"
                dist.mkdir()
                (dist / "METADATA").write_text(f"Metadata-Version: 2.1\nName: {name}\nVersion: 1.0\n")
            result = subprocess.run([sys.executable, "-c", imports.PYTHON_DEPENDENCY_CHECK,
                                     str(target), "default"], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Both ONNX Runtime CPU and GPU", result.stderr)

    def test_manual_discovery_is_static_and_reads_source_and_installed_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'src/team'
            source.mkdir(parents=True)
            (source / 'package.xml').write_text('<package><name>team</name></package>')
            (source / 'requirements.txt').write_text('numpy<2\n-r extra.txt\nunsafe @ https://example.com/wheel.whl\n')
            (source / 'requirements-gpu.txt').write_text('onnxruntime-gpu\n')
            (source / 'pyproject.toml').write_text('[project]\ndependencies = ["scipy>=1"]\n[project.optional-dependencies]\nmodel = ["onnxruntime"]\n')
            (source / 'planner.py').write_text('import torch\nimport mysterious_import\nraise RuntimeError("must not execute")\n')
            (source / 'model.onnx').touch()
            prefix = root / 'install/team'
            binary = prefix / 'lib/team/planner_node'
            binary.parent.mkdir(parents=True)
            binary.write_text('from team import main\n')
            binary.chmod(0o755)
            share = prefix / 'share/team'
            share.mkdir(parents=True)
            (share / 'package.xml').write_text('<package><name>team</name></package>')
            site = prefix / 'lib/python3.10/site-packages/team-1.0.dist-info'
            site.mkdir(parents=True)
            (site / 'METADATA').write_text('Metadata-Version: 2.1\nName: team\nVersion: 1.0\nRequires-Dist: shapely>=2\nRequires-Dist: pytest; extra == "test"\n')
            scan = imports.scan_manual_dependencies(binary)
            self.assertIn(str(source), scan['sources'])
            self.assertIn(str(share), scan['installed'])
            self.assertIn(str(site), scan['installed'])
            self.assertTrue({'numpy<2', 'scipy>=1', 'onnxruntime', 'shapely>=2'} <= scan['requirements'].keys())
            self.assertEqual(set(scan['base_requirements']), {'numpy<2', 'scipy>=1', 'shapely>=2'})
            self.assertIn('onnxruntime-gpu', scan['requirements'])
            self.assertTrue(any(req.startswith('pytest;') for req in scan['requirements']))
            self.assertIn('torch', scan['imports'])
            self.assertIn('mysterious_import', scan['imports'])
            self.assertNotIn('mysterious_import', scan['requirements'])
            self.assertTrue(any('-r extra.txt' in warning for warning in scan['warnings']))
            self.assertTrue(any('https://example.com' in warning for warning in scan['warnings']))
            self.assertEqual(scan['models'], [str(source / 'model.onnx')])

    def test_manual_install_uses_only_reviewed_requirements_and_preserves_old_runtime(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'external'
            source.mkdir()
            binary = source / 'planner'
            binary.write_text('#!/bin/sh\nexit 0\n')
            binary.chmod(0o755)
            base_setup = source / 'setup.bash'
            base_setup.write_text('export EXISTING_SETUP=1\n')
            before = {path: path.read_bytes() for path in source.iterdir()}
            def fake_run(command, log, **kwargs):
                if 'venv' in command:
                    venv = Path(command[-1])
                    (venv / 'lib/python3.10/site-packages').mkdir(parents=True)
                    (venv / 'bin').mkdir()
                    (venv / 'bin/python3').touch()
                    (venv / 'pyvenv.cfg').touch()
                if 'sysconfig.get_path' in command[-1]:
                    return str(Path(command[0]).parent.parent / 'lib/python3.10/site-packages')
                return ''

            with patch.object(imports, 'run_command', side_effect=fake_run) as run:
                first = imports.prepare_manual_runtime(root, root, str(binary), str(base_setup), str(source),
                                                       ['numpy<2'], 'cpu', root / 'first.log', hints=['torch', 'mysterious_import'])
                second = imports.prepare_manual_runtime(root, root, str(binary), str(base_setup), str(source),
                                                        [], 'default', root / 'second.log', hints=['torch'])
            pip = [args[0][0] for args in run.call_args_list if 'pip' in args[0][0]]
            self.assertEqual(len(pip), 1)
            self.assertIn('--isolated', pip[0])
            self.assertIn('-I', pip[0])
            self.assertIn('--only-binary=:all:', pip[0])
            self.assertEqual(pip[0][-1], 'numpy<2')
            self.assertNotIn('torch', pip[0])
            self.assertNotIn('mysterious_import', pip[0])
            self.assertIn('--require-virtualenv', pip[0])
            self.assertIn('--no-user', pip[0])
            self.assertEqual(pip[0][0], first['venv_python'])
            self.assertNotIn('--target', pip[0])
            self.assertNotEqual(first['build'], second['build'])
            self.assertTrue(Path(first['setup']).is_file())
            self.assertEqual(before, {path: path.read_bytes() for path in source.iterdir()})
            self.assertEqual(first, json.loads(Path(first['receipt']).read_text()))
            registered = self.module(zip=None, binary=str(binary), setup=str(base_setup), manual_custom=True, manual_runtime=first)
            self.assertEqual(registered.setup, first['setup'])
            self.assertIn('use_sim_time:=true', registered.command())
            with self.assertRaisesRegex(ValueError, 'does not match'):
                self.module(zip=None, binary=str(binary), setup='', manual_runtime=first)

    def test_version_history_is_bounded_and_does_not_nest_snapshots(self):
        prior = {'binary': '/old/executable', 'previous_versions': [{'binary': str(i), 'previous_versions': []} for i in range(10)]}
        versions = imports.version_history(prior)
        self.assertEqual(len(versions), 5)
        self.assertEqual(versions[0]['binary'], '/old/executable')
        self.assertTrue(all('previous_versions' not in version for version in versions))
        self.assertEqual(len(prior['previous_versions']), 10)

    @unittest.skipIf(os.name == 'nt', 'POSIX launcher')
    def test_custom_launcher_places_bundled_torch_between_private_and_distro(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            private = root / 'private'
            torch = root / 'torch'
            private.mkdir()
            torch.mkdir()
            setup = root / 'setup.bash'
            setup.write_text(f'export ASURT_MODULE_PRIVATE_SITE="{private}"\nexport PYTHONPATH="{private}:$PYTHONPATH"\n')
            binary = root / 'node'
            binary.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$PYTHONPATH"\n')
            binary.chmod(0o755)
            env = dict(os.environ, PYTHONPATH='/ros/underlay', ASURT_BUNDLED_TORCH_SITE=str(torch))
            result = subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), str(setup), str(binary), ''],
                                    capture_output=True, text=True, check=True, env=env)
            self.assertEqual(result.stdout.strip(), f'{private}:{torch}:/ros/underlay')
            self.assertEqual(env['PYTHONPATH'], '/ros/underlay')

            # An explicit profile must not accidentally select the other
            # flavor simply because the launcher default differs.
            gpu = root / 'gpu'
            gpu.mkdir()
            env.update(ASURT_MODULE_DEVICE='cpu', ASURT_BUNDLED_TORCH_SITE=str(gpu),
                       ASURT_BUNDLED_TORCH_CPU_SITE=str(torch), ASURT_BUNDLED_TORCH_GPU_SITE=str(gpu))
            cpu_result = subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), str(setup), str(binary), ''],
                                        capture_output=True, text=True, check=True, env=env)
            self.assertEqual(cpu_result.stdout.strip(), f'{private}:{torch}:/ros/underlay')
            env.update(ASURT_MODULE_DEVICE='gpu', ASURT_BUNDLED_TORCH_SITE=str(torch))
            gpu_result = subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), str(setup), str(binary), ''],
                                        capture_output=True, text=True, check=True, env=env)
            self.assertEqual(gpu_result.stdout.strip(), f'{private}:{gpu}:/ros/underlay')

            # Real Python resolution, not just an assertion on path strings.
            distro = root / 'distro'
            distro.mkdir()
            for name in ('torch', 'typing_extensions', 'sympy'):
                (torch / f'{name}.py').write_text('ORIGIN = "bundled"\n')
                (distro / f'{name}.py').write_text('ORIGIN = "old distro"\n')
            (private / 'private_dep.py').write_text('ORIGIN = "private"\n')
            binary.write_text('#!/usr/bin/python3\nimport torch, typing_extensions, sympy, private_dep\nprint(torch.ORIGIN, typing_extensions.ORIGIN, sympy.ORIGIN, private_dep.ORIGIN)\n')
            env.update(ASURT_MODULE_DEVICE='cpu', PYTHONPATH=str(distro))
            def launch():
                return subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), str(setup), str(binary), ''],
                                      capture_output=True, text=True, check=True, env=env).stdout.strip()
            self.assertEqual(launch(), 'bundled bundled bundled private')
            (private / 'typing_extensions.py').write_text('ORIGIN = "private"\n')
            self.assertEqual(launch(), 'bundled private bundled private')
            # A private Torch distribution suppresses the entire bundled site,
            # including ancillary packages. Even a previously inserted fallback
            # path is stripped rather than mixing the two Torch environments.
            (private / 'torch.py').write_text('ORIGIN = "private"\n')
            env['PYTHONPATH'] = f'{torch}:{distro}:{gpu}'
            self.assertEqual(launch(), 'private private old distro private')

    @unittest.skipIf(os.name == 'nt' or not Path('/usr/bin/python3').is_file(), 'Ubuntu runtime fixture')
    def test_manual_runtime_empty_selection_checks_without_installing_or_importing_hints(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'external'
            source.mkdir()
            binary = source / 'planner'
            binary.write_text('#!/bin/sh\nexit 0\n')
            binary.chmod(0o755)
            bundled = root / 'bundled-cpu'
            bundled.mkdir()
            (bundled / 'fixture_hint.py').write_text('raise RuntimeError("a static hint must not be imported")\n')
            with patch.dict(os.environ, {'ASURT_BUNDLED_TORCH_CPU_SITE': str(bundled)}):
                runtime = imports.prepare_manual_runtime(root, root, str(binary), '', str(source), [], 'cpu',
                                                         root / 'runtime.log', hints=['fixture_hint'])
            self.assertIn('pip', runtime['installed_versions'])
            self.assertTrue((Path(runtime['venv']) / 'pyvenv.cfg').is_file())
            self.assertIn('fixture_hint discoverable', Path(runtime['log']).read_text())
            self.assertTrue(Path(runtime['setup']).is_file())

    @unittest.skipIf(os.name == 'nt' or not Path('/usr/bin/python3').is_file(), 'Ubuntu runtime fixture')
    def test_actual_venv_wheel_install_execution_fingerprint_and_save_gate(self):
        # The save-gate test uses a mock form and never creates a Tk window.
        # Headless release runners need not have the desktop toolkit installed.
        try:
            from module_settings import ModuleSettings
        except ModuleNotFoundError as error:
            if error.name != 'tkinter':
                raise
            with patch.dict(sys.modules, {'tkinter': MagicMock()}):
                from module_settings import ModuleSettings
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'external'
            source.mkdir()
            binary = source / 'planner'
            binary.write_text('#!/usr/bin/python3\nimport sys, fixture_private\nprint(sys.prefix, fixture_private.VALUE)\n')
            binary.chmod(0o755)
            (source / 'requirements.txt').write_text('fixture-private==1.0\n')
            scan = imports.scan_manual_dependencies(str(binary), str(source))
            signature = imports.manual_runtime_signature(str(binary), '', str(source), scan)
            wheel_dir = root / 'wheels'
            wheel_dir.mkdir()
            with zipfile.ZipFile(wheel_dir / 'fixture_private-1.0-py3-none-any.whl', 'w') as archive:
                archive.writestr('fixture_private.py', 'VALUE = "private-wheel"\n')
                archive.writestr('fixture_private-1.0.dist-info/METADATA', 'Metadata-Version: 2.1\nName: fixture-private\nVersion: 1.0\n')
                archive.writestr('fixture_private-1.0.dist-info/WHEEL', 'Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n')
                archive.writestr('fixture_private-1.0.dist-info/RECORD', '')
            original_run = imports.run_command

            def offline_run(command, log, **kwargs):
                if 'pip' in command and 'install' in command:
                    command = [*command, '--no-index', '--find-links', str(wheel_dir)]
                return original_run(command, log, **kwargs)

            with patch.object(imports, 'run_command', side_effect=offline_run):
                runtime = imports.prepare_manual_runtime(root, root, str(binary), '', str(source), scan['base_requirements'], 'cpu',
                                                         root / 'runtime.log', hints=scan['imports'], signature=signature)
            self.assertEqual(runtime['installed_versions']['fixture-private'], '1.0')
            self.assertTrue(imports.manual_runtime_current(runtime, str(binary), '', str(source), scan))
            result = subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), runtime['setup'], str(binary), ''],
                                    capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.strip(), f"{runtime['venv']} private-wheel")
            stock_python = subprocess.run(['/usr/bin/python3', '-I', '-c', 'import importlib.util; print(importlib.util.find_spec("fixture_private"))'],
                                          capture_output=True, text=True, check=True)
            self.assertEqual(stock_python.stdout.strip(), 'None')
            form = MagicMock()
            form.busy = False
            form.editable = True
            form.selected = 'team'
            form.stock.return_value = None
            form.names = ['team']
            form.catalog = {}
            form.pending_import = {}
            form.pending_manual_runtime = {}
            form.manual_source.get.return_value = str(source)
            form.input_fields.return_value = {}
            form.sources = {'team': {'binary': '/previous/working/planner', 'label': 'Existing'}}
            before = json.loads(json.dumps(form.sources))
            values = {'id': 'team', 'binary': str(binary), 'setup': '', 'arguments': '', 'label': 'Team', 'group': 'PathPlanning', 'topic': '/path'}
            form.variables = {key: MagicMock(get=MagicMock(return_value=value)) for key, value in values.items()}
            # A canceled review returns without committing anything.
            ModuleSettings.save(form)
            form.review_manual_dependencies.assert_called_once_with(scan=scan, save_after=True)
            form.commit.assert_not_called()
            self.assertEqual(form.sources, before)
            # Successful candidate permits exactly one transactional commit.
            form.pending_manual_runtime = runtime
            ModuleSettings.save(form)
            form.commit.assert_called_once()
            self.assertEqual(form.commit.call_args.args[0]['team']['manual_runtime'], runtime)
            self.assertEqual(form.commit.call_args.args[0]['team']['previous_versions'][0], before['team'])
            # An in-place metadata edit makes the venv stale again; no commit.
            (source / 'requirements.txt').write_text('fixture-private==2.0\n')
            form.commit.reset_mock()
            form.review_manual_dependencies.reset_mock()
            ModuleSettings.save(form)
            form.review_manual_dependencies.assert_called_once()
            form.commit.assert_not_called()
            self.assertTrue(Path(runtime['setup']).is_file())
            self.assertEqual(form.sources, before)
            # Failed candidate installs cannot overwrite a previously verified
            # venv, and never publish a completed receipt for the new candidate.
            with patch.object(imports, 'run_command', side_effect=offline_run):
                with self.assertRaises(RuntimeError):
                    imports.prepare_manual_runtime(root, root, str(binary), '', str(source), ['fixture-private==2.0'],
                                                   'cpu', root / 'failed.log')
            self.assertTrue(Path(runtime['receipt']).is_file())
            self.assertEqual(len(list((root / 'Modules/ManualRuntime').glob('*/asurt-build.json'))), 1)
            self.assertEqual(form.sources, before)
            rerun = subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), runtime['setup'], str(binary), ''],
                                   capture_output=True, text=True, check=True)
            self.assertEqual(rerun.stdout, result.stdout)

    def test_build_receipt_and_isolated_pip_command(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / "source"
            source.mkdir()
            (source / "requirements.txt").write_text("numpy<2\n")
            (source / "setup.py").write_text("setup(install_requires=['setuptools', 'scipy>=1'])\n")
            (source / "asurt-module.json").write_text(json.dumps({"preferred_executable": "planner_node"}))
            calls = []

            def run(command, log, **kwargs):
                calls.append((command, kwargs))
                if 'venv' in command:
                    venv = Path(command[-1])
                    (venv / 'lib/python3.10/site-packages').mkdir(parents=True)
                    (venv / 'bin').mkdir()
                    (venv / 'bin/python3').touch()
                    (venv / 'pyvenv.cfg').touch()
                if 'sysconfig.get_path' in command[-1]:
                    return str(Path(command[0]).parent.parent / 'lib/python3.10/site-packages')
                if "--install-base" in command:
                    install = Path(command[command.index("--install-base") + 1])
                    binary = install / "team/lib/team/planner_node"
                    binary.parent.mkdir(parents=True)
                    binary.touch()
                    binary.chmod(0o755)
                    (install / "local_setup.bash").touch()
                return ""

            with patch.object(imports.shutil, "which", return_value="colcon"), \
                 patch.object(imports, "discover_ros_packages", return_value={"team": source}), \
                 patch.object(imports, "repository_packages", return_value={}), \
                 patch.object(imports, "ros_source_dependencies", return_value={}), \
                 patch.object(imports, "install_ros_dependencies"), \
                 patch.object(imports, "run_command", side_effect=run):
                setup, entries = imports.workspace_build(root, root, source, source, "team", StringIO(), dependency_profile="cpu")
            pip = next(command for command, _ in calls if "--require-virtualenv" in command)
            self.assertIn("--isolated", pip)
            self.assertEqual(Path(pip[0]), setup.parent / 'venv/bin/python3')
            self.assertIn('scipy>=1', pip)
            self.assertNotIn('--target', pip)
            self.assertTrue(any(imports.PYTHON_DEPENDENCY_CHECK in command for command, _ in calls))
            self.assertIn("CUDA_VISIBLE_DEVICES=-1", setup.read_text())
            runtime = imports.build_runtime(setup, root / "build.log")
            self.assertEqual(runtime['kind'], 'venv')
            self.assertTrue((Path(runtime['venv']) / 'pyvenv.cfg').is_file())
            self.assertEqual(runtime["dependency_profile"], "cpu")
            self.assertEqual(runtime["preferred_entrypoint"], "team/planner_node")
            self.assertEqual(runtime["entrypoints"]["team/planner_node"], str(entries["team/planner_node"][0]))
            self.assertEqual(runtime["source"], str(source))

    @unittest.skipIf(os.name == "nt", "POSIX module launcher")
    def test_launch_wrapper_sources_setup_and_executes_ros2(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            launch = root / "team.launch.py"
            launch.touch()
            setup = root / "setup.bash"
            setup.write_text("export TEST_ASURT_MODULE_SETUP=active\n")
            ros = root / "ros2"
            ros.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$TEST_ASURT_MODULE_SETUP" "$@"\n')
            ros.chmod(0o755)
            env = dict(os.environ, PATH=str(root) + os.pathsep + os.environ["PATH"])
            result = subprocess.run(["bash", str(CARLA / "Tools/RViz/module-entry.sh"), str(setup),
                                     str(launch), "@ros-launch", "use_sim_time:=true"], env=env,
                                    capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.splitlines(), ["active", "launch", str(launch), "use_sim_time:=true"])

    @unittest.skipUnless(os.environ.get('ASURT_TEST_COLCON_RUNTIME') == '1', 'opt-in real ROS colcon build')
    def test_real_colcon_build_uses_fresh_venv_and_launches(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'source'
            (source / 'fixture_module').mkdir(parents=True)
            (source / 'resource').mkdir()
            (source / 'resource/fixture_module').touch()
            (source / 'fixture_module/__init__.py').touch()
            (source / 'fixture_module/node.py').write_text('import sys\ndef main():\n    print(sys.prefix)\n')
            (source / 'package.xml').write_text('''<package format="3"><name>fixture_module</name>
<version>0.0.1</version><description>Runtime fixture</description><maintainer email="fixture@example.org">Fixture</maintainer>
<license>MIT</license><buildtool_depend>ament_python</buildtool_depend><exec_depend>rclpy</exec_depend>
<export><build_type>ament_python</build_type></export></package>''')
            (source / 'setup.cfg').write_text('[develop]\nscript_dir=$base/lib/fixture_module\n[install]\ninstall_scripts=$base/lib/fixture_module\n')
            (source / 'setup.py').write_text('''from setuptools import setup
setup(name='fixture_module', version='0.0.1', packages=['fixture_module'],
data_files=[('share/ament_index/resource_index/packages', ['resource/fixture_module']), ('share/fixture_module', ['package.xml'])],
install_requires=['setuptools'], entry_points={'console_scripts': ['fixture_node=fixture_module.node:main']})''')
            with (root / 'build.log').open('w') as log, patch.object(imports, 'install_ros_dependencies'):
                setup, entries = imports.workspace_build(root, root, source, source, 'fixture', log, dependency_profile='cpu')
            receipt = imports.build_runtime(setup, root / 'build.log')
            self.assertTrue((Path(receipt['venv']) / 'pyvenv.cfg').is_file())
            result = subprocess.run(['bash', str(CARLA / 'Tools/RViz/module-entry.sh'), str(setup),
                str(entries['fixture_module/fixture_node'][0]), ''], text=True, capture_output=True, check=True)
            self.assertEqual(Path(result.stdout.strip()).resolve(), Path(receipt['venv']).resolve())


if __name__ == "__main__":
    unittest.main()

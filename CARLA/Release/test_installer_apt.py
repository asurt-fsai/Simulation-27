"""Regression coverage for the installer-local APT sources."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


INSTALLER = Path(__file__).resolve().parents[2] / "Install-ASURT.sh"
GAZEBO = "https://packages.osrfoundation.org/gazebo/ubuntu-stable"
ROS = "http://packages.ros.org/ros2/ubuntu"
UBUNTU = "http://archive.ubuntu.com/ubuntu"


@unittest.skipUnless(shutil.which("bash") and shutil.which("awk"), "Bash and awk required")
class AptSourcesTest(unittest.TestCase):
    def test_host_compatibility_routing(self):
        installer = INSTALLER.read_text(encoding="utf-8")
        selection = installer[installer.index('architecture=$(dpkg --print-architecture)'):installer.index('if [[ "$standalone" == true ]]; then')]
        validation = installer[installer.index('    if [[ "$ID" != ubuntu'):installer.index('    if [[ "$(id -u)" == 0 ]]; then')]
        script = r'''
set -eu
ID="$1" VERSION_ID="$2" platform="$3" wsl2="$4" standalone="$5"
compatibility=false
fixture_architecture="$6"
dpkg() { printf '%s\n' "$fixture_architecture"; }
''' + selection + '\n' + validation + '\nprintf "%s %s\\n" "$compatibility" "$arm64_compatibility"\n'
        cases = [
            ("ubuntu", "22.04", "linux", "false", "false", "amd64", 0, "false false"),
            ("ubuntu", "22.04", "windows", "true", "false", "amd64", 0, "false false"),
            ("ubuntu", "24.04", "linux", "false", "false", "amd64", 0, "true false"),
            ("ubuntu", "26.04", "linux", "false", "false", "amd64", 0, "true false"),
            ("ubuntu", "24.04", "linux", "false", "true", "amd64", 0, "false false"),
            ("ubuntu", "26.04", "linux", "false", "true", "amd64", 2, ""),
            ("ubuntu", "26.04", "linux", "true", "false", "amd64", 2, ""),
            ("ubuntu", "26.04", "windows", "true", "false", "amd64", 2, ""),
            ("ubuntu", "26.04", "linux", "false", "false", "arm64", 0, "true true"),
            ("ubuntu", "26.04", "linux", "false", "true", "arm64", 2, ""),
            ("ubuntu", "26.04", "linux", "true", "false", "arm64", 2, ""),
            ("ubuntu", "26.04", "windows", "true", "false", "arm64", 2, ""),
            ("ubuntu", "24.04", "linux", "false", "false", "arm64", 2, ""),
            ("ubuntu", "22.04", "linux", "false", "false", "arm64", 2, ""),
            ("ubuntu", "26.04", "linux", "false", "false", "armhf", 2, ""),
            ("ubuntu", "25.10", "linux", "false", "false", "amd64", 2, ""),
            ("debian", "26.04", "linux", "false", "false", "amd64", 2, ""),
        ]
        for *args, code, expected in cases:
            with self.subTest(args=args):
                result = subprocess.run(["bash", "-c", script, "test-host", *args],
                                        capture_output=True, text=True, check=False)
                self.assertEqual(result.returncode, code, result.stderr)
                self.assertEqual(result.stdout.strip(), expected)

    def run_noble_install(self, root, *, existing=False, ipv4=True, ready=True, jammy=True, skip_dependencies=True,
                          arm64=False, probe="ready", image_arch="amd64"):
        installer = INSTALLER.read_text(encoding="utf-8")
        functions = installer[installer.index("configure_ubuntu_compatibility_apt()"):installer.index("\nretire_standalone_shortcuts()")]
        script = functions + r'''
set -euo pipefail
root="$1"
temp="$root"
export PATH="$root/bin:$PATH"
export FIXTURE_ROOT="$root" SETUP_STATUS="$4"
repository=asurt-fsai/Simulation-27
branch=testing
maps=all
manifest_source="$root/asurt-release.json"
skip_dependencies="$6"
no_shortcuts=true
compatibility_args=(--no-shortcuts)
container_exists="$2"
ipv4_reachable="$3"
container_version="$5"
arm64_compatibility="$7"
fixture_probe="$8"
fixture_image_arch="$9"
apt_for_asurt() {
    printf '%s\n' "$*" >> "$root/host-apt-commands"
    touch "$root/qemu-ready"
}
podman() {
    case "$1" in
        run)
            printf '%s\n' "$@" > "$root/probe-args"
            case "$fixture_probe" in
                ready) printf 'amd64\n' ;;
                fallback) if [[ -f "$root/qemu-ready" ]]; then printf 'amd64\n'; else echo 'exec format error' >&2; return 126; fi ;;
                broken) echo 'exec format error' >&2; return 126 ;;
                network) echo 'network unavailable' >&2; return 125 ;;
                wrong) printf 'arm64\n' ;;
            esac
            ;;
        container)
            if [[ "$2" == inspect ]]; then printf 'fixture-image\n'; else [[ "$container_exists" == true ]]; fi
            ;;
        image) printf '%s\n' "$fixture_image_arch" ;;
        cp)
            if [[ "$2" == asurt-ubuntu2204:/usr/lib/os-release ]]; then
                printf 'ID=ubuntu\nVERSION_ID="%s"\n' "$container_version" > "$3"
            else
                cp -- "$2" "$root/${3##*/}"
            fi
            ;;
        exec) shift 4; "$@" ;;
        logs) printf '%s\n' 'E: Unable to reach the Ubuntu mirror' ;;
    esac
}
curl() { [[ "$ipv4_reachable" == true ]]; }
distrobox-create() { printf '%s\n' "$@" > "$root/created"; }
install_ubuntu_compatibility
'''
        (root / "bin").mkdir(parents=True)
        fixtures = {
            "distrobox-enter": r'''#!/bin/bash
while [[ "$1" != -- ]]; do shift; done
shift
if [[ "$1" == true ]]; then
    test -s "$FIXTURE_ROOT/99-asurt-ubuntu2204" &&
    test -s "$FIXTURE_ROOT/asurt-boost-mounts.sh" &&
    exit "$SETUP_STATUS"
    exit 99
fi
exec "$@"
''',
            "dpkg": '#!/bin/sh\necho "Unconfigured packages"\n',
            "apt-get": '#!/bin/sh\nprintf "%s\\n" "$*" >> "$FIXTURE_ROOT/apt-commands"\n',
        }
        for name, body in fixtures.items():
            executable = root / "bin" / name
            executable.write_text(body)
            executable.chmod(0o755)
        (root / "Install-ASURT.sh").write_text('printf "%s\\n" "$@" > "$(dirname "$0")/forwarded"\n')
        return subprocess.run(
            ["bash", "-c", script, "test-compat", str(root), str(existing).lower(), str(ipv4).lower(),
             str(0 if ready else 11), "22.04" if jammy else "24.04", str(skip_dependencies).lower(),
             str(arm64).lower(), probe, image_arch],
            capture_output=True, text=True, check=False,
        )

    def test_noble_hands_the_full_install_arguments_to_jammy(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "ASURT $workspace"
            result = self.run_noble_install(root)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue((root / ".ubuntu24-enter").stat().st_mode & 0o111)
            self.assertIn("docker.io/library/ubuntu:22.04", (root / "created").read_text())
            self.assertIn('Acquire::ForceIPv4 "true";', (root / "99-asurt-ubuntu2204").read_text())
            self.assertFalse((root / "apt-commands").exists())
            self.assertEqual((root / "forwarded").read_text().splitlines(), [
                "--repository", "asurt-fsai/Simulation-27", "--branch", "testing", "--root", str(root),
                "--maps", "all", "--manifest", str(root / "asurt-release.json"), "--skip-dependencies", "--no-shortcuts",
            ])

    def test_noble_reuses_the_container_and_repairs_interrupted_packages(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root, existing=True, ipv4=False, skip_dependencies=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertFalse((root / "created").exists())
            configuration = (root / "99-asurt-ubuntu2204").read_text()
            self.assertIn('Acquire::ForceIPv4 "false";', configuration)
            self.assertIn('Acquire::Retries "3";', configuration)
            self.assertEqual((root / "apt-commands").read_text().splitlines(),
                             ["update", "--fix-broken install -y"])
            self.assertTrue((root / "forwarded").exists())

    def test_arm64_selects_amd64_and_preserves_working_emulation(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root, arm64=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            for name in ("created", "probe-args"):
                args = (root / name).read_text().splitlines()
                self.assertEqual(args[args.index("--platform") + 1], "linux/amd64")
            self.assertFalse((root / "host-apt-commands").exists())
            self.assertTrue((root / "forwarded").exists())
            self.assertTrue((root / ".ubuntu24-enter").exists())

    def test_arm64_provisions_qemu_only_for_exec_format_error(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root, arm64=True, probe="fallback", skip_dependencies=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((root / "host-apt-commands").read_text().splitlines(),
                             ["update", "install -y qemu-user qemu-user-binfmt"])
            self.assertTrue((root / "forwarded").exists())

    def test_arm64_fails_before_install_if_emulation_is_unusable(self):
        for probe in ("broken", "network", "wrong"):
            with self.subTest(probe=probe), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                result = self.run_noble_install(root, arm64=True, probe=probe, skip_dependencies=False)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertFalse((root / "created").exists())
                self.assertFalse((root / "forwarded").exists())
                self.assertEqual((root / "host-apt-commands").exists(), probe == "broken")

    def test_arm64_rejects_wrong_existing_container_without_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root, arm64=True, existing=True, image_arch="arm64")
            self.assertEqual(result.returncode, 2, result.stderr)
            self.assertIn("not amd64", result.stderr)
            self.assertFalse((root / "created").exists())
            self.assertFalse((root / "forwarded").exists())
            self.assertFalse((root / "99-asurt-ubuntu2204").exists())

    def test_noble_shows_the_container_error_when_bootstrap_fails(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root, existing=True, ready=False)
            self.assertEqual(result.returncode, 11, result.stderr)
            self.assertIn("E: Unable to reach the Ubuntu mirror", result.stderr)
            self.assertFalse((root / "forwarded").exists())

    def test_noble_checks_the_container_version_before_configuring_apt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root, existing=True, jammy=False)
            self.assertEqual(result.returncode, 2, result.stderr)
            self.assertIn("container must use Ubuntu 22.04", result.stderr)
            self.assertFalse((root / "99-asurt-ubuntu2204").exists())

    def test_boost_hook_only_unmounts_the_affected_headers(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            result = self.run_noble_install(root)
            self.assertEqual(result.returncode, 0, result.stderr)
            config = root / "99-asurt-ubuntu2204"
            if shutil.which("apt-config"):
                dump = subprocess.check_output(["apt-config", "-c", str(config), "dump"], text=True)
                self.assertIn('DPkg::Pre-Invoke:: "/bin/sh /etc/apt/asurt-boost-mounts.sh";', dump)
            hook = root / "asurt-boost-mounts.sh"
            paths = "/usr/include/boost/compute/"
            mounted = ("detail/nvidia_compute_capability.hpp", "functional/detail/nvidia_popcount.hpp")
            bin_path = root / "bin"
            fake_mountpoint = bin_path / "mountpoint"
            fake_mountpoint.write_text(
                f'#!/bin/sh\n[ "$2" = "{paths}{mounted[0]}" ] || [ "$2" = "{paths}{mounted[1]}" ]\n')
            fake_umount = bin_path / "umount"
            fake_umount.write_text('#!/bin/sh\nprintf "%s\\n" "$2" >> "$FIXTURE_ROOT/unmounted"\n')
            fake_mountpoint.chmod(0o755)
            fake_umount.chmod(0o755)
            subprocess.run(["sh", "-ec", 'PATH="$1/bin:$PATH" FIXTURE_ROOT="$1" sh "$2"', "test-hook",
                            str(root), str(hook)], check=True)
            self.assertEqual((root / "unmounted").read_text().splitlines(),
                             [paths + header for header in mounted])

    def test_stage_only_removes_gazebo_from_installer_copy(self):
        installer = INSTALLER.read_text(encoding="utf-8")
        stage_function = installer[installer.index("stage_apt_sources()"):installer.index("\napt_for_asurt()")]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sources = root / "sources.list.d"
            sources.mkdir()
            main = root / "sources.list"
            original_main = f"deb {UBUNTU} jammy main universe\n"
            main.write_text(original_main)
            mixed_list = sources / "third-party.list"
            original_list = (f"deb [arch=amd64 signed-by=/keyrings/gazebo.gpg] {GAZEBO} jammy main\n"
                             f"deb-src {GAZEBO}/ jammy main\n"
                             f"deb [signed-by=/keyrings/ros.gpg] {ROS} jammy main\n")
            mixed_list.write_text(original_list)
            deb822 = sources / "custom.sources"
            original_deb822 = (f"Types: deb\nURIs: {GAZEBO}\nSuites: jammy\nComponents: main\n\n"
                               f"Types: deb\nuRis:\n {GAZEBO}/\n {UBUNTU}\nSuites: jammy\n"
                               "Components: main\nSigned-By: /keyrings/ubuntu.gpg\n")
            deb822.write_text(original_deb822)
            staged = root / "staged"
            subprocess.run(["bash", "-ec", stage_function + '\nstage_apt_sources "$@"',
                            "test-apt", str(root), str(staged)], check=True)
            self.assertEqual(main.read_text(), original_main)
            self.assertEqual(mixed_list.read_text(), original_list)
            self.assertEqual(deb822.read_text(), original_deb822)
            self.assertEqual((staged / "apt-sources.list").read_text(), original_main)
            self.assertEqual((staged / "apt-sources/third-party.list").read_text(),
                             f"deb [signed-by=/keyrings/ros.gpg] {ROS} jammy main\n")
            result = (staged / "apt-sources/custom.sources").read_text()
            self.assertNotIn(GAZEBO, result)
            self.assertEqual(result.count("Types: deb"), 1)
            self.assertIn(f"URIs: {UBUNTU}\n", result)
            self.assertIn("Signed-By: /keyrings/ubuntu.gpg\n", result)

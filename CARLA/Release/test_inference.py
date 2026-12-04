import hashlib
import io
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

import inference


class CudaDetectionTests(unittest.TestCase):
    def test_unavailable_nvidia_driver_stages_cuda_with_platform_guidance(self):
        for status in (100, 802, 803, 804):
            for initialization, enumeration in ((status, 0), (0, status)):
                with self.subTest(initialization=initialization, enumeration=enumeration):
                    driver = Mock()
                    driver.cuInit.return_value = initialization
                    driver.cuDeviceGetCount.return_value = enumeration
                    with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
                          patch.object(inference.ctypes, "CDLL", return_value=driver),
                          patch.object(inference, "nvidia_present", return_value=True),
                          patch.object(inference, "running_on_wsl", return_value=False),
                          patch("sys.stderr", new_callable=io.StringIO) as diagnostics):
                        self.assertEqual(inference.cuda_status(), "cuda-pending")
                        self.assertIn(f"error {status}", diagnostics.getvalue())
                        self.assertIn("Ubuntu NVIDIA driver", diagnostics.getvalue())
                        self.assertNotIn("WSL", diagnostics.getvalue())

    def test_usable_driver_still_selects_cuda(self):
        driver = Mock()
        driver.cuInit.return_value = 0
        def count_devices(pointer):
            pointer._obj.value = 1
            return 0
        driver.cuDeviceGetCount.side_effect = count_devices
        with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
              patch.object(inference.ctypes, "CDLL", return_value=driver)):
            self.assertEqual(inference.cuda_status(), "cuda")

    def test_missing_driver_for_known_windows_gpu_has_wsl_guidance(self):
        with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
              patch.object(inference.ctypes, "CDLL", side_effect=OSError),
              patch.object(inference, "nvidia_present", return_value=True),
              patch.object(inference, "running_on_wsl", return_value=True),
              patch("sys.stderr", new_callable=io.StringIO) as diagnostics):
            self.assertEqual(inference.cuda_status(), "cuda-pending")
            self.assertIn("Windows NVIDIA driver", diagnostics.getvalue())

    def test_missing_driver_on_cpu_only_machine_skips_cuda(self):
        with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
              patch.object(inference.ctypes, "CDLL", side_effect=OSError),
              patch.object(inference, "nvidia_present", return_value=False)):
            self.assertEqual(inference.cuda_status(), "cpu")


class RestoreCudaTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.data = Path(directory.name)
        self.root = self.data / "current"
        self.state = self.data / "state"
        (self.root / "bin").mkdir(parents=True)
        requirements = b"onnxruntime-gpu==1.22.0\n"
        (self.root / "bin/cuda-requirements.txt").write_bytes(requirements)
        self.cuda = self.data / "inference" / hashlib.sha256(requirements).hexdigest()
        (self.cuda / "onnxruntime").mkdir(parents=True)

    @patch.object(inference, "cuda_status", return_value="cuda")
    @patch.object(inference.subprocess, "run")
    def test_activates_cached_runtime_after_both_models_verify(self, run, _available):
        inference.restore_cuda(self.root, self.state, self.data)
        self.assertEqual((self.state / "inference-cuda").resolve(), self.cuda)
        run.assert_called_once()
        self.assertEqual(run.call_args.kwargs["env"]["ASURT_RELEASE_CUDA_ROOT"], str(self.cuda))
        self.assertEqual(run.call_args.kwargs["env"]["ASURT_EXPECT_INFERENCE_BACKEND"], "cuda")

    @patch.object(inference, "cuda_status", return_value="cuda")
    @patch.object(inference.subprocess, "run", side_effect=subprocess.CalledProcessError(1, "verify"))
    def test_failed_validation_keeps_cpu_selected(self, _run, _available):
        with self.assertRaises(subprocess.CalledProcessError):
            inference.restore_cuda(self.root, self.state, self.data)
        self.assertFalse((self.state / "inference-cuda").is_symlink())

    @patch.object(inference, "cuda_status", return_value="cuda-pending")
    @patch.object(inference.subprocess, "run")
    def test_unavailable_host_driver_leaves_cpu_selected(self, run, _available):
        with self.assertRaisesRegex(RuntimeError, "CUDA is unavailable"):
            inference.restore_cuda(self.root, self.state, self.data)
        self.assertFalse((self.state / "inference-cuda").is_symlink())
        run.assert_not_called()

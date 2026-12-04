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
    def test_driver_compatibility_errors_select_cpu(self):
        for status in (803, 804):
            for initialization, enumeration in ((status, 0), (0, status)):
                with self.subTest(initialization=initialization, enumeration=enumeration):
                    driver = Mock()
                    driver.cuInit.return_value = initialization
                    driver.cuDeviceGetCount.return_value = enumeration
                    with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
                          patch.object(inference.ctypes, "CDLL", return_value=driver),
                          patch("sys.stderr", new_callable=io.StringIO) as diagnostics):
                        self.assertFalse(inference.cuda_available())
                        self.assertIn(f"error {status}", diagnostics.getvalue())

    def test_usable_driver_still_selects_cuda(self):
        driver = Mock()
        driver.cuInit.return_value = 0
        def count_devices(pointer):
            pointer._obj.value = 1
            return 0
        driver.cuDeviceGetCount.side_effect = count_devices
        with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
              patch.object(inference.ctypes, "CDLL", return_value=driver)):
            self.assertTrue(inference.cuda_available())

    def test_other_initialization_errors_are_reported(self):
        driver = Mock()
        driver.cuInit.return_value = 802
        with (patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": "0"}),
              patch.object(inference.ctypes, "CDLL", return_value=driver)):
            with self.assertRaisesRegex(RuntimeError, "error 802"):
                inference.cuda_available()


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

    @patch.object(inference, "cuda_available", return_value=True)
    @patch.object(inference.subprocess, "run")
    def test_activates_cached_runtime_after_both_models_verify(self, run, _available):
        inference.restore_cuda(self.root, self.state, self.data)
        self.assertEqual((self.state / "inference-cuda").resolve(), self.cuda)
        run.assert_called_once()
        self.assertEqual(run.call_args.kwargs["env"]["ASURT_RELEASE_CUDA_ROOT"], str(self.cuda))
        self.assertEqual(run.call_args.kwargs["env"]["ASURT_EXPECT_INFERENCE_BACKEND"], "cuda")

    @patch.object(inference, "cuda_available", return_value=True)
    @patch.object(inference.subprocess, "run", side_effect=subprocess.CalledProcessError(1, "verify"))
    def test_failed_validation_keeps_cpu_selected(self, _run, _available):
        with self.assertRaises(subprocess.CalledProcessError):
            inference.restore_cuda(self.root, self.state, self.data)
        self.assertFalse((self.state / "inference-cuda").is_symlink())

    @patch.object(inference, "cuda_available", return_value=False)
    @patch.object(inference.subprocess, "run")
    def test_unavailable_host_driver_leaves_cpu_selected(self, run, _available):
        with self.assertRaisesRegex(RuntimeError, "CUDA is unavailable"):
            inference.restore_cuda(self.root, self.state, self.data)
        self.assertFalse((self.state / "inference-cuda").is_symlink())
        run.assert_not_called()

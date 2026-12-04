import io
import os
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

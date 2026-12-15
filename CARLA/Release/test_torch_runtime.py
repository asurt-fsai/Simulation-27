"""Installer-managed Torch never modifies system or another module's site."""
import os
import subprocess
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from asurt_update import prepare_torch, provision_torch


class TorchRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.work = tempfile.TemporaryDirectory()
        self.addCleanup(self.work.cleanup)
        self.root = Path(self.work.name)
        self.stack = self.root / 'stack'
        spec = self.stack / 'bin/torch-runtime.json'
        spec.parent.mkdir(parents=True)
        spec.write_text((Path(__file__).parent / 'torch-runtime.json').read_text())

    def test_install_and_verify_before_reuse(self):
        def run(args, **kwargs):
            if 'install' in args:
                target = Path(args[args.index('--target') + 1])
                target.mkdir()
                self.assertIn('--isolated', args)
                self.assertIn('torch==2.7.1+cpu', args)
            else:
                self.assertEqual(kwargs['env']['PYTHONNOUSERSITE'], '1')
                self.assertEqual(kwargs['env']['CUDA_VISIBLE_DEVICES'], '-1')
                self.assertEqual(kwargs['env']['PYTHONPATH'], args[-3])
        with patch('asurt_update.subprocess.run', side_effect=run) as mocked:
            target = provision_torch(self.root, self.stack, 'cpu')
            self.assertTrue((target / '.verified').is_file())
            self.assertEqual(mocked.call_count, 2)
            self.assertEqual(provision_torch(self.root, self.stack, 'cpu'), target)
            self.assertEqual(mocked.call_count, 3)

    def test_failed_gpu_leaves_cpu_available(self):
        with patch('asurt_update.provision_torch', side_effect=[self.root, subprocess.CalledProcessError(1, 'pip')]) as provision:
            prepare_torch(self.root, self.stack, self.root / 'cuda')
            self.assertEqual([call.args[-1] for call in provision.call_args_list], ['cpu', 'gpu'])

    def test_cpu_failure_does_not_activate_an_unverified_runtime(self):
        with patch('asurt_update.subprocess.run', side_effect=subprocess.CalledProcessError(1, 'pip')):
            with self.assertRaises(subprocess.CalledProcessError):
                prepare_torch(self.root, self.stack, None)
        self.assertFalse(list((self.root / 'torch-runtime').glob('*/*/.verified')))

    @unittest.skipUnless(os.environ.get('ASURT_TEST_TORCH_INSTALL') == '1', 'opt-in wheel download and real inference')
    def test_real_cpu_wheel_and_inference(self):
        site = provision_torch(self.root, self.stack, 'cpu')
        self.assertTrue((site / 'torch/__init__.py').is_file())
        self.assertTrue((site / '.verified').is_file())

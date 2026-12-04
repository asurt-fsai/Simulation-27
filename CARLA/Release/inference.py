"""Detect CUDA hardware and verify inference before activating a release."""

import argparse
import ctypes
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def running_on_wsl():
    release = os.uname().release.lower()
    return 'microsoft-standard' in release or 'wsl2' in release


def nvidia_present(wsl):
    if wsl:
        smi = shutil.which('nvidia-smi.exe')
        if smi:
            try:
                probe = subprocess.run([smi, '-L'], capture_output=True, text=True, timeout=8)
                if probe.returncode == 0 and 'GPU 0:' in probe.stdout:
                    return True
            except (OSError, subprocess.SubprocessError):
                pass
    for device in Path('/sys/bus/pci/devices').glob('*'):
        try:
            if ((device / 'vendor').read_text().strip() == '0x10de'
                    and (device / 'class').read_text().startswith('0x03')):
                return True
        except OSError:
            continue
    return False


def unavailable_cuda(reason, wsl):
    if not nvidia_present(wsl):
        return 'cpu'
    guidance = ('Check the Windows NVIDIA driver and WSL GPU access.' if wsl else
                'Check nvidia-smi and the Ubuntu NVIDIA driver. Reboot if the driver was just updated.')
    print(f'NVIDIA GPU detected. {reason} {guidance}', file=sys.stderr, flush=True)
    return 'cuda-pending'


def cuda_status():
    if os.environ.get('CUDA_VISIBLE_DEVICES') in {'', '-1'}:
        return 'cpu'
    wsl = running_on_wsl()
    wsl_driver = Path('/usr/lib/wsl/lib/libcuda.so.1')
    try:
        driver = ctypes.CDLL(str(wsl_driver) if wsl and wsl_driver.is_file() else 'libcuda.so.1')
    except OSError:
        return unavailable_cuda('The CUDA driver library could not be loaded.', wsl)
    result = driver.cuInit(0)
    if result != 0:
        return unavailable_cuda(f'The CUDA driver could not initialize (error {result}).', wsl)
    count = ctypes.c_int()
    result = driver.cuDeviceGetCount(ctypes.byref(count))
    if result != 0:
        return unavailable_cuda(f'The CUDA driver could not enumerate devices (error {result}).', wsl)
    if count.value == 0:
        return unavailable_cuda('The CUDA driver reported zero available devices.', wsl)
    return 'cuda'


def verify(root, backend):
    import numpy as np
    import onnxruntime as ort

    provider = {'cpu': 'CPUExecutionProvider', 'cuda': 'CUDAExecutionProvider'}[backend]
    systems = root / 'Simulation/Systems'
    models = {
        'YOLO26 camera': (systems / 'Perception/Models/yolo26n_fsoco_e2e_opset17.onnx', (1, 3, 640, 640), (1, 300, 6)),
        'Deep-learning planner': (systems / 'Legacy/fs-system-26-oldstack/Deeplearning/src/planning_deep_learning/planning_deep_learning/Completed_Models/best_model.onnx', (1, 10, 4), (1, 15, 2)),
    }
    with tempfile.TemporaryDirectory(prefix='asurt-inference-') as tmp:
        for label, (model, input_shape, output_shape) in models.items():
            options = ort.SessionOptions()
            options.intra_op_num_threads = 2
            options.inter_op_num_threads = 1
            if backend == 'cuda':
                options.enable_profiling = True
                options.profile_file_prefix = str(Path(tmp) / 'ort')
            session = ort.InferenceSession(str(model), sess_options=options, providers=[provider])
            if provider not in session.get_providers():
                raise RuntimeError(f'{label}: {provider} did not initialize.')
            inputs = {session.get_inputs()[0].name: np.zeros(input_shape, dtype=np.float32)}
            output, = session.run(None, inputs)
            if output.shape != output_shape or not np.isfinite(output).all():
                raise RuntimeError(f'{label}: unexpected model output.')
            if backend == 'cuda':
                events = json.loads(Path(session.end_profiling()).read_text())
                kernels = sum(e.get('cat') == 'Node' and e.get('args', {}).get('provider') == provider for e in events)
                if not kernels:
                    raise RuntimeError(f'{label}: no operators ran on CUDA.')
                print(f'{label}: CUDA verified ({kernels} GPU operator events).', flush=True)
            else:
                print(f'{label}: CPU inference verified.', flush=True)


def restore_cuda(root, state, data_root):
    """Reactivate the verified ASURT runtime after the host driver is working."""
    log = state / "log/carla"
    log.mkdir(parents=True, exist_ok=True)
    with (log / "session.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Stop the ASURT simulator before restoring GPU inference.") from None
        if cuda_status() != 'cuda':
            raise RuntimeError("CUDA is unavailable on this installation.")

        key = hashlib.sha256((root / "bin/cuda-requirements.txt").read_bytes()).hexdigest()
        cuda = data_root / "inference" / key
        if not (cuda / "onnxruntime").is_dir():
            raise RuntimeError("The matching CUDA runtime is missing. Rerun the ASURT installer to provision it.")
        subprocess.run(
            ["bash", root / "bin/asurt", "exec", sys.executable, root / "bin/inference.py", "verify"],
            env=dict(os.environ, ASURT_RELEASE_CUDA_ROOT=str(cuda), ASURT_EXPECT_INFERENCE_BACKEND="cuda"),
            check=True, timeout=90,
        )
        with tempfile.TemporaryDirectory(dir=state) as temporary:
            link = Path(temporary) / "inference-cuda"
            link.symlink_to(cuda, target_is_directory=True)
            link.replace(state / "inference-cuda")
    print("CUDA inference restored for the ZED camera and deep-learning planner.")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('detect', 'verify', 'restore-cuda'))
    parser.add_argument('--data-root', type=Path)
    args = parser.parse_args()
    if args.action == 'detect':
        print(cuda_status())
    elif args.action == 'restore-cuda':
        if args.data_root is None:
            parser.error('restore-cuda requires --data-root')
        try:
            restore_cuda(Path(os.environ['ASURT_ROOT']), Path(os.environ['ASURT_STATE_ROOT']), args.data_root)
        except (OSError, RuntimeError, subprocess.SubprocessError) as error:
            parser.exit(1, f'ASURT CUDA recovery: {error}\n')
    else:
        backend = os.environ['ASURT_INFERENCE_BACKEND']
        expected = os.environ.get('ASURT_EXPECT_INFERENCE_BACKEND', backend)
        if backend != expected:
            parser.exit(1, f'ASURT expected {expected} inference. The launcher selected {backend}.\n')
        verify(Path(os.environ['ASURT_ROOT']), backend)

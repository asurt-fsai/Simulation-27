"""Sample CPU, memory and NVIDIA utilization outside the Tk event loop."""
import shutil
import subprocess
from threading import Event, Thread

import psutil


class SystemResources:
    def __init__(self):
        self.text = ""
        self.module_pids = {}
        self.module_usage = {}
        self.stop = Event()
        Thread(target=self.sample, name="system-resources", daemon=True).start()

    def sample(self):
        smi = shutil.which("nvidia-smi")
        psutil.cpu_percent()
        while not self.stop.wait(1.):
            cpu = psutil.cpu_percent()
            ram = psutil.virtual_memory()
            swap = psutil.swap_memory()
            line = f"CPU {cpu:.0f}%  ·  RAM {(ram.total-ram.available)/2**30:.1f}/{ram.total/2**30:.1f} GiB"
            if swap.total:
                line += f"  ·  Swap {swap.used/2**30:.1f}/{swap.total/2**30:.1f} GiB"
            if smi:
                line += self.gpu(smi)
            self.text = line
            usage = {}
            for key, pid in self.module_pids.items():
                try:
                    process = psutil.Process(pid)
                    rss = sum(child.memory_info().rss for child in [process, *process.children(recursive=True)])
                    usage[key] = (pid, round(rss / 2**20))
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            self.module_usage = usage

    @staticmethod
    def gpu(smi):
        try:
            result = subprocess.run([smi, "--query-gpu=utilization.gpu,memory.used,memory.total",
                                     "--format=csv,noheader,nounits"], capture_output=True, text=True,
                                    timeout=.7, check=True)
            cards = []
            for line in result.stdout.splitlines():
                usage, used, total = (float(field) for field in line.split(","))
                cards.append(f"{usage:.0f}%  ·  VRAM {used/1024:.1f}/{total/1024:.1f} GiB")
            return "".join(f"  ·  GPU {card}" for card in cards)
        except (OSError, subprocess.SubprocessError, ValueError):
            return ""

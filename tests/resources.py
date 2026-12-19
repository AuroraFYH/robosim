"""Sample CPU/RSS of this simulation, plus device-wide NVIDIA load."""
import subprocess
import csv
import time
import psutil
import sys

names = ('gzserver','gzclient','rviz2','sensors.py','truth.py','drive_guard.py','probe.py')
processes = []
for p in psutil.process_iter(['cmdline']):
    args = p.info['cmdline'] or []
    if any(a.split('/')[-1] in names for a in args[:2]):
        processes.append(p)
        p.cpu_percent()
with open(sys.argv[1], 'w') as f:
    log = csv.writer(f)
    log.writerow(['elapsed','cpu_pct_one_core','rss_sum_MiB','system_available_MiB','gpu_pct','vram_MiB'])
    start = time.monotonic()
    while True:
        time.sleep(3)
        active = [p for p in processes if p.is_running()]
        gpu = subprocess.check_output(['nvidia-smi','--query-gpu=utilization.gpu,memory.used',
            '--format=csv,noheader,nounits'],text=True).strip().split(',')
        log.writerow([round(time.monotonic()-start,2),sum(p.cpu_percent() for p in active),
                      sum(p.memory_info().rss for p in active)//1048576,
                      psutil.virtual_memory().available//1048576,*gpu])
        f.flush()

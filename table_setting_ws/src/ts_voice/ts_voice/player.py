"""여러 출력의 재생을 관리하고 긴급 안내가 오면 현재 재생만 멈춘다."""
import subprocess
import threading
import time


class Interrupted(Exception):
    pass


class Player:
    def __init__(self, devices):
        self.devices = devices
        self._lock = threading.Lock()
        self._epoch = 0
        self._active = []

    @property
    def epoch(self):
        with self._lock:
            return self._epoch

    def interrupt(self):
        with self._lock:
            self._epoch += 1
            for process in self._active:
                if process.poll() is None:
                    process.terminate()

    def play(self, path, epoch):
        procs = []
        with self._lock:
            if epoch != self._epoch:
                raise Interrupted()
            try:
                for device in self.devices:
                    procs.append(subprocess.Popen(
                        ['aplay', '-q', '-D', device, str(path)],
                        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE))
            except OSError:
                for proc in procs:
                    proc.kill()
                    proc.communicate()
                raise
            self._active = procs
        deadline = time.monotonic() + 30
        try:
            while any(p.poll() is None for p in procs):
                if epoch != self.epoch:
                    raise Interrupted()
                if time.monotonic() > deadline:
                    raise TimeoutError('음성 재생 30초 초과')
                time.sleep(0.02)
            if epoch != self.epoch:
                raise Interrupted()
            errors = []
            for device, proc in zip(self.devices, procs):
                _, err = proc.communicate()
                if proc.returncode:
                    errors.append(f'{device}: {err.decode(errors="replace")}')
            if errors:
                raise RuntimeError('; '.join(errors))
        finally:
            with self._lock:
                for proc in procs:
                    if proc.poll() is None:
                        proc.kill()
                    proc.wait()
                    if proc.stderr and not proc.stderr.closed:
                        proc.stderr.close()
                self._active = []

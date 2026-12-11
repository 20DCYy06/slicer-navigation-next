"""Same synchronous grid/odometry interface as the Noetic benchmark worker."""
from pathlib import Path
import select
import subprocess
import tempfile
from contextlib import ExitStack
from ros1_runner import Session as BaseSession

HERE = Path(__file__).resolve().parent


class Session(BaseSession):
    def __init__(self, output_dir, kind="smac2d-rpp", xy_tol=.14, yaw_tol=-1):
        if kind not in ("smac2d-rpp", "lattice-rpp", "smac2d-mppi", "lattice-mppi"):
            raise ValueError(kind)
        self.folder = Path(output_dir).resolve()
        self.kind, self.xy_tol, self.yaw_tol = kind, xy_tol, yaw_tol
        self.target = None
        self.shape = (0, 0)
        self.path = []
        self.stack = ExitStack()

    def read(self):
        log = self.folder / "nav2_worker.log"
        if not select.select([self.proc.stdout], [], [], 40)[0]:
            raise TimeoutError(f"Nav2 worker timed out; see {log}")
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError(f"Nav2 worker exited with {self.proc.poll()}; see {log}")
        return line.rstrip()

    def __exit__(self, exc_type, value, traceback):
        result = super().__exit__(exc_type, value, traceback)
        if exc_type is None and self.proc.returncode != 0:
            raise RuntimeError(f"Nav2 worker exit {self.proc.returncode}; see {self.folder}/nav2_worker.log")
        return result

    def __enter__(self):
        self.folder.mkdir(parents=True, exist_ok=True)
        try:
            work = Path(self.stack.enter_context(tempfile.TemporaryDirectory(prefix="slicer-nav2-")))
            self.grid_file = work / "grid.bin"
            log = self.stack.enter_context((self.folder / "nav2_worker.log").open("w"))
            command = [HERE / "nav2_in_image.sh", work, "/study/build/nav2_worker/nav2_worker",
                       "/run-data/grid.bin", self.kind, str(self.xy_tol), str(self.yaw_tol)]
            self.proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=log, text=True)
            self.stack.callback(self.stop)
            if self.read() != "READY":
                raise RuntimeError("see nav2_worker.log")
            return self
        except Exception:
            self.stack.close()
            raise

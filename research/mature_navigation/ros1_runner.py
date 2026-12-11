"""Synchronous nav_core test worker, isolated ROS master and no command publisher."""
from contextlib import ExitStack
from pathlib import Path
import fcntl
import json
import math
import os
import select
import shlex
import subprocess
import sys
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "hierarchical_se2"))
from baseline import isolated_master


def parameters(xy_tol, yaw_tol):
    footprint = [[-.175, -.18], [.105, -.18], [.105, .18], [-.175, .18]]
    costmap = dict(global_frame="world", robot_base_frame="base_link",
                   update_frequency=0., publish_frequency=0., footprint=footprint,
                   footprint_padding=0., plugins=[])
    tol = dict(xy_goal_tolerance=xy_tol, yaw_goal_tolerance=yaw_tol if yaw_tol >= 0 else math.pi+.01)
    teb = dict(odom_topic="/sim/odom", map_frame="world", max_vel_x=.5, max_vel_x_backwards=.08,
               max_vel_y=0., max_vel_theta=.85, acc_lim_x=.45, acc_lim_theta=1.,
               footprint_model={"type":"polygon","vertices":footprint}, min_turning_radius=0.,
               min_obstacle_dist=.045, inflation_dist=.16, penalty_epsilon=.02,
               max_global_plan_lookahead_dist=2., exact_arc_length=True,
               enable_homotopy_class_planning=False, enable_multithreading=False,
               allow_init_with_backwards_motion=False, weight_kinematics_forward_drive=4.,
               costmap_obstacles_behind_robot_dist=1., feasibility_check_no_poses=5, **tol)
    dwa = dict(odom_topic="/sim/odom", max_vel_x=.5, min_vel_x=-.08,
               max_vel_y=0., min_vel_y=0., max_vel_trans=.5, min_vel_trans=0.,
               max_vel_theta=.85, min_vel_theta=.08, acc_lim_x=.45, acc_lim_y=0.,
               acc_lim_theta=1., vx_samples=10, vy_samples=1, vth_samples=20,
               sim_time=2., **tol)
    return dict(controller_frequency=10., global_grid=costmap, local_grid=costmap,
                GlobalPlanner=dict(allow_unknown=False,use_dijkstra=True,use_grid_path=False),
                TebLocalPlannerROS=teb,DWAPlannerROS=dwa)


def environment(work):
    minimal = dict(PATH=os.environ["PATH"], USER=os.environ.get("USER","ugv"))
    captured = subprocess.check_output(["bash","-c","source /opt/ros/noetic/setup.bash && env -0"],
                                       env=minimal)
    env = dict(os.fsdecode(chunk).split("=",1) for chunk in captured.split(b"\0") if chunk)
    env.update(ROS_IP="127.0.0.1",ROS_HOME=str(work),ROS_LOG_DIR=str(work / "logs"))
    return env


def executable(env):
    directory = HERE / "build"
    directory.mkdir(exist_ok=True)
    target = directory / "ros1_worker"
    source = HERE / "ros1_worker.cpp"
    with (directory / "compile.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not target.exists() or target.stat().st_mtime < source.stat().st_mtime:
            flags = subprocess.check_output(["pkg-config","--cflags","--libs","roscpp","costmap_2d","nav_core",
                                             "pluginlib","tf2_geometry_msgs","tf2_ros"],env=env,text=True)
            temp = target.with_suffix(".new")
            subprocess.run(["g++","-std=c++17","-O2",str(source),"-o",str(temp),*shlex.split(flags)],
                           env=env,check=True)
            temp.replace(target)
    return target


class Session:
    def __init__(self, output_dir, kind="teb", xy_tol=.14, yaw_tol=-1):
        if kind not in ("teb", "dwa"):
            raise ValueError(kind)
        self.folder = Path(output_dir).resolve()
        self.kind = kind
        self.params = parameters(float(xy_tol),float(yaw_tol))
        self.target = None
        self.shape = (0,0)
        self.path = []
        self.stack = ExitStack()

    def __enter__(self):
        self.folder.mkdir(parents=True,exist_ok=True)
        try:
            work = Path(self.stack.enter_context(tempfile.TemporaryDirectory(prefix="ros1-nav-sim-")))
            env = environment(work)
            binary = executable(env)
            env, master = self.stack.enter_context(isolated_master(env, self.folder))
            if master.setParam("/mature_runner", "/mature_runner", self.params)[0] != 1:
                raise RuntimeError("could not configure isolated master")
            self.grid_file = work / "observation.bin"
            log = self.stack.enter_context((self.folder/"ros1_worker.log").open("w"))
            self.proc = subprocess.Popen([str(binary),str(self.grid_file),self.kind],env=env,
                                         stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True)
            self.stack.callback(self.stop)
            if self.read() != "READY":
                raise RuntimeError("initialization failed, see ros1_worker.log")
            (self.folder/"ros1_params.json").write_text(json.dumps(self.params,indent=2))
            return self
        except BaseException:
            self.stack.close()
            raise

    def read(self):
        if not select.select([self.proc.stdout], [], [], 40)[0]:
            raise TimeoutError(f"plugin did not respond; see {self.folder}/ros1_worker.log")
        msg = self.proc.stdout.readline()
        if not msg:
            raise RuntimeError(f"plugin exited; see {self.folder}/ros1_worker.log")
        return msg.rstrip()

    def stop(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()

    def __exit__(self,*exc):
        return self.stack.__exit__(*exc)

    def step(self, grid, res, x0, y0, pose, velocity, target, replan=False):
        changed = grid is not None
        if changed:
            grid = np.asarray(grid)
            if grid.ndim != 2 or grid.dtype != np.uint8:
                raise ValueError("expected two-dimensional uint8 ROS costmap bytes")
            self.shape = grid.shape
            grid.tofile(self.grid_file)
        h,w = self.shape
        target = tuple(target)
        replan = replan or target != self.target
        self.target = target
        if w < 3 or h < 3:
            raise ValueError("initial grid required")
        values = [w,h,res,x0,y0,*pose,*velocity,*target,int(changed),int(replan)]
        self.proc.stdin.write(" ".join(map(str, values))+"\n")
        self.proc.stdin.flush()
        answer = json.loads(self.read())
        if replan:
            self.path = answer["global_plan"]
        else:
            answer["global_plan"] = self.path
        return answer

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        print(executable(environment(Path(folder))))

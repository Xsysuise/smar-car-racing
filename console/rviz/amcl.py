"""Bounded local AMCL lifetime. The renderer and its TF mirror stay open."""

import math
import signal
import subprocess
import threading
import time


# Original Scorpio SLAM nav_nodes.launch observation and particle models.
# The local matcher has a prior and must be able to converge while stopped.
# Keep its per-scan updates, time limit and private transform tree.
SLAM_PARAMS = {
    "odom_model_type": "diff",
    "transform_tolerance": 0.8,
    "laser_model_type": "likelihood_field",
    "laser_min_range": 0.15,
    "laser_max_range": 6.0,
    "laser_max_beams": 90,
    "laser_sigma_hit": 0.12,
    "laser_likelihood_max_dist": 1.0,
    "laser_z_hit": 0.5,
    "laser_z_rand": 0.5,
    "min_particles": 500,
    "max_particles": 3000,
    "kld_err": 0.05,
    "kld_z": 0.99,
    "resample_interval": 1,
    "recovery_alpha_slow": 0.001,
    "recovery_alpha_fast": 0.1,
}


class Matcher:
    def __init__(self, clock=time.monotonic, launch=subprocess.Popen):
        self.clock = clock
        self.launch = launch
        self.child = None
        self.reaper = None
        self.state = "idle"
        self.deadline = 0.0
        self.purpose = "once"

    @property
    def running(self):
        return self.child is not None

    def start(self, attempt, task):
        self.finish("idle")
        if self.reaper is not None:
            # Never let the previous AMCL subscriber consume the next seed.
            self.reaper.join()
            self.reaper = None
        self.purpose = "prepare" if task else "once"
        self.deadline = self.clock() + 12.0
        try:
            self.child = self.launch(
                [
                    "/opt/ros/noetic/lib/amcl/amcl",
                    "__name:=race_amcl_" + str(attempt),
                    "_use_map_topic:=true",
                    "_tf_broadcast:=false",
                    "_global_frame_id:=local_map",
                    "_odom_frame_id:=odom",
                    "_base_frame_id:=base_footprint",
                    *(f"_{key}:={value}" for key, value in SLAM_PARAMS.items()),
                    "_update_min_d:=-1.0",
                    "_update_min_a:=-1.0",
                    "_save_pose_rate:=-1.0",
                    "map:=/race/amcl_map",
                    "initialpose:=/race/seed",
                ],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
            )
            self.state = "seeding"
        except OSError:
            self.finish("failed")

    @staticmethod
    def reap(child):
        try:
            child.wait(timeout=0.65)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()

    def finish(self, state, *, background=False):
        child, self.child = self.child, None
        self.state = state
        self.deadline = 0.0
        self.purpose = "once"
        if child is not None:
            if child.poll() is None:
                # Let roscpp unregister subscriptions and publishers from the master.
                child.send_signal(signal.SIGINT)
            if background:
                # The mirror forwards /scan and /tf on the stop caller's thread.
                self.reaper = threading.Thread(target=self.reap, args=(child,))
                self.reaper.start()
            else:
                self.reap(child)

    def matched(self):
        self.poll()
        if not self.running:
            return
        if self.purpose == "once":
            self.finish("done")
        elif self.purpose == "prepare" and self.state != "matched":
            # Leave a limited window to verify the start and confirm launch.
            # Repeated scan messages never extend this deadline.
            self.deadline = self.clock() + 45.0
            self.state = "matched"

    def track(self):
        self.poll()
        if self.running and self.purpose == "prepare" and self.state == "matched":
            self.purpose = "tracking"
            self.deadline = None

    def poll(self):
        if self.running:
            if self.child.poll() is not None:
                self.finish("failed")
            elif self.deadline is not None and self.clock() >= self.deadline:
                self.finish("timeout")

    def status(self):
        self.poll()
        return {
            "state": self.state,
            "running": self.running,
            "purpose": self.purpose,
            "remaining": max(0, math.ceil(self.deadline - self.clock()))
            if self.running and self.deadline is not None
            else None,
        }

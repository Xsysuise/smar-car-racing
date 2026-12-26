"""Bounded local AMCL lifetime. The renderer and its TF mirror stay open."""

import math
import signal
import subprocess
import threading
import time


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
                    "_min_particles:=250",
                    "_max_particles:=1600",
                    "_resample_interval:=1",
                    "_update_min_d:=-1.0",
                    "_update_min_a:=-1.0",
                    "_laser_max_beams:=100",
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

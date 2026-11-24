# CRAM's GARMI demo in the lobby, open loop: GARMI carries a bowl off the kitchen
# counter and a spoon out of a drawer to the dining table (coraplex's
# coraplex_garmi_demo, the workshop's demo/garmi_cram), with the lobby's assets: its
# apartment, its GARMI, a spoon of its library and, for the bowl, a cup (CRAM's
# Bowl, grasped at its rim: the library's bowls, 4-5 cm high, are too low for GARMI's
# fingers over the counter, and CRAM finds no grasp of them).
#
# All of it is planned at once in CRAM's kinematic simulation, in the CRAM kernel
# (lobby_cram.garmi_transport; giskard in that process: no world kept in step with a
# giskard over ROS, which lost updates and stopped the demo), from the lobby's state
# as it starts: the apartment, GARMI's pose and joints, the bowl's and the spoon's
# poses. Then played back here as it was planned: the arms', hands', lift's and
# head's targets (their actuators), the base driven along CRAM's path by its own
# controller (its goal marker kept on CRAM's pose BASE_LEAD s ahead; the playback
# waits while the base is BASE_LAG behind). Nothing else is watched or tried again:
# whether the bowl and the spoon come along is up to the lobby's physics (FOLLOW:
# they are moved along with CRAM's instead). A plan that fails part way is played back as far as CRAM got.
# Planning takes a few minutes (the apartment's parse, CRAM trying grasps and places).
#
# In CRAM's world (lobby_cram.garmi_world) GARMI is CRAM's own (from its URDF: the
# class finds links the lobby's MJCF has not; their joints are named alike), and the
# apartment's drawers have a handle each and open the other way (CRAM's conventions;
# the lobby's model unchanged): the lobby's drawer has no handle, so it stays shut here.
import math
import py_trees
from py_trees.common import Status
import lobby

APARTMENT = "mjcf_assets/environments/aicor/garmi_apartment_usd/garmi_apartment_usd.xml"
GARMI = "mjcf_assets/robots/aicor/garmi/garmi.xml"
BOWL = "mjcf_assets/objects/robocasa/cup_3/cup_3.xml"       # (the bowl: a cup 8.6 cm across, 10.5 cm high)
SPOON = "mjcf_assets/objects/robocasa/spoon_0/spoon_0.xml"  # (19 cm long)
COUNTER = 0.945              # the kitchen counter's top (m), over the drawers at x -0.31..0.13, y 7.1..7.66
DRAWER = "cabinet_0000_drawer_1"  # the top drawer there, its bottom at z 0.725: the spoon lengthwise at its front
                             # (where it comes out from under the counter, opened, for the hand to lift it)
GARMI_AT = (0.5, 5.8, math.pi / 2)  # in the room, facing the kitchen
# (model, x, y, yaw, z): z, where the model's origin is (an object's: its bottom, about)
THINGS = [(APARTMENT, 0.0, 0.0, 0.0, 0.0), (GARMI, *GARMI_AT, 0.0),
          (BOWL, 0.0, 7.25, 0.0, COUNTER + 0.002), (SPOON, -0.09, 7.28, 0.0, 0.727)]
TABLE = 0.76                 # the dining table's top (x 1.43..2.28, y 4.1..5.45)
TARGETS = {"bowl": [1.6, 5.2, TABLE + 0.06], "spoon": [1.6, 5.45, TABLE + 0.03]}  # (their free bodies', m)
SPEED = 1.0                  # CRAM's time per simulated s here
FOLLOW = False               # the bowl and the spoon moved along with CRAM's (else: physics alone)
TICK = 0.1                   # s (simulated): how often the Behavior panel ticks the tree
BASE_LEAD = 0.5              # s: the base's goal marker on CRAM's path this far ahead of the playback
BASE_LAG = (0.08, 0.1)       # m, rad: the playback waits while the base is farther than this from CRAM's pose
BASE_WAIT = 3.0              # s (simulated): but not longer than this at a time
plan = {}                    # the lobby's names: "apartment", "garmi", "bowl", "spoon"


def obj_pose(name):
    b = lobby.body(f"{plan[name]}/root")  # (a library object's free body)
    return [b["x"], b["y"], b["z"], *b["quat"]]


def joints():
    return {j["name"].split("/")[-1]: j["qpos"] for bd in lobby.inspect(plan["garmi"])["bodies"]
            for j in bd.get("joints", []) if isinstance(j.get("qpos"), (int, float))}


class Ready(py_trees.behaviour.Behaviour):
    """Notes the names, switches GARMI's IK off (its joints are CRAM's) and its base
    controller on (it drives the base along CRAM's path), and clears its goal."""

    def update(self):
        plan["apartment"], plan["garmi"], plan["bowl"], plan["spoon"] = spawn.names
        g = plan["garmi"]
        c = lobby.controllers(g) or {}
        todo = [(k, on) for k, on in (("ik", False), ("base", True)) if bool(c.get(k)) != on]
        for k, on in todo:
            lobby.set_controller(g, k, on)
        if todo:
            self.feedback_message = ", ".join(f"{k} {'on' if on else 'off'}" for k, on in todo) + "…"
            return Status.RUNNING
        lobby.stop(g)
        return Status.SUCCESS


def plan_cell():
    """CRAM's call, from the lobby's state; the spoon told level (it settles tilted,
    and CRAM finds no grasp of it so: lobby_cram.garmi_transport's level)."""
    p = lobby.pose(plan["garmi"])
    return lobby.cram_call("garmi_transport", [p["x"], p["y"], p["yaw"]], joints(),
                           {"bowl": [BOWL, obj_pose("bowl"), None], "spoon": [SPOON, obj_pose("spoon"), DRAWER, True]},
                           TARGETS, [[APARTMENT, 0.0, 0.0, 0.0, 0.0]])


class Plan(py_trees.behaviour.Behaviour):
    """CRAM plans it (plan_cell's cell): RUNNING meanwhile; SUCCESS with the plan in
    .result once there is one, also of a plan that failed part way (what CRAM did
    till then; its error printed), else FAILURE."""

    def initialise(self):
        self.job, self.result, self.t0 = lobby.cram_run(plan_cell()), None, lobby.time()

    def update(self):
        r = lobby.cram_result(self.job)
        if r is None:
            self.feedback_message = f"planning ({lobby.time() - self.t0:.0f} s)"
            return Status.RUNNING
        v = r.get("value") if isinstance(r.get("value"), dict) else {}
        if not (r.get("ok") and v.get("ctrl")):
            self.feedback_message = "CRAM: " + str(v.get("error") or r.get("error")).strip()
            return Status.FAILURE
        if not v.get("ok"):
            print(f"CRAM's plan failed part way ({len(v['ctrl'])} steps; played back): {v.get('error')}")
        self.result = {"value": v}
        self.feedback_message = f"{len(v['ctrl'])} steps" + ("" if v.get("ok") else " (failed part way)")
        return Status.SUCCESS


class Play(py_trees.behaviour.Behaviour):
    """CRAM's plan (cram's result) played back: every tick the actuators' targets of
    the step its time has come to (ramped to over a tick), and the base's goal marker
    on CRAM's pose BASE_LEAD s on, for its controller to drive it there. The
    playback's clock stops while the base is BASE_LAG from CRAM's pose of the step
    (at most BASE_WAIT s at a time): the arms do not reach for what the base has not
    brought them to. SUCCESS at its end, the base there."""

    def __init__(self, name, cram):
        super().__init__(name)
        self.cram = cram

    def initialise(self):
        self.t = self.cram.result["value"]
        self.clock, self.prev, self.since = 0.0, lobby.time(), lobby.time()
        n, dt = len(self.t["ctrl"]), self.t["dt"]
        print(f"CRAM's plan: {n} steps of {dt} s ({n * dt:.0f} s), planned in {self.t['secs']} s")

    def terminate(self, new_status):
        if plan.get("garmi"):
            lobby.stop(plan["garmi"])

    def update(self):
        t, g = self.t, plan["garmi"]
        n, dt, now = len(t["ctrl"]), t["dt"], lobby.time()
        step, self.prev = now - self.prev, now
        k = min(int(self.clock / dt), n - 1)
        # how far the base is from CRAM's pose of this step
        p = lobby.pose(g)
        x, y, yaw = t["base"][k]
        off = math.hypot(p["x"] - x, p["y"] - y)
        turn = abs(math.atan2(math.sin(p["yaw"] - yaw), math.cos(p["yaw"] - yaw)))
        behind = off > BASE_LAG[0] or turn > BASE_LAG[1]
        if not behind or now - self.since > BASE_WAIT:
            self.clock += step * SPEED
            if not behind:
                self.since = now
        k = min(int(self.clock / dt), n - 1)
        lobby.set_actuators(g, dict(zip(t["actuators"], t["ctrl"][k])), ramp=1.5 * TICK)
        lobby.set_goal(g, *t["base"][min(k + round(BASE_LEAD / dt), n - 1)])
        if FOLLOW:
            for name, path in t["objects"].items():
                lobby.place_body(f"{plan[name]}/root", *path[k][:3])
        self.feedback_message = (f"step {k + 1} of {n} ({k * dt:.0f} s)"
                                 + (f": the base {off * 100:.0f} cm, {math.degrees(turn):.0f} deg off CRAM's" if behind else ""))
        return Status.SUCCESS if k >= n - 1 and (not behind or now - self.since > BASE_WAIT) else Status.RUNNING


spawn = lobby.Spawn("apartment, GARMI, bowl and spoon", THINGS)
cram = Plan("CRAM plans it all")
root = py_trees.composites.Sequence("GARMI carries bowl and spoon by CRAM", memory=True, children=[
    spawn,
    lobby.Cram(),
    Ready("Ready"),
    lobby.Wait(1.0),  # (the bowl and the spoon settled)
    cram,
    Play("Play CRAM's plan", cram),
])

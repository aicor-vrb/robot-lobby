# CRAM's GARMI demo in the lobby, open loop: GARMI carries a bowl off the kitchen
# counter and a spoon out of a drawer to the dining table (coraplex's
# coraplex_garmi_demo, the workshop's demo/garmi_cram), with the lobby's assets: its
# apartment, its GARMI, and coraplex's own bowl and spoon (CORAPLEX_OBJECTS; else
# a bowl and a spoon of its library: robocasa's bowl_1, 5 cm
# high: low for GARMI's long fingertips over the counter, CRAM may find no grasp of it;
# cup_3, 10.5 cm high, as CRAM's Bowl is one it grasps).
#
# One step at a time, as coraplex's TransportAction has them (park, pick up, park,
# carry and put down, park; the bowl, then the spoon): CRAM's world is built once
# (lobby_cram.garmi_start: the apartment, GARMI, the bowl and the spoon where the lobby
# has them), then each step is planned in CRAM's kinematic simulation (garmi_act;
# giskard in the kernel's process: no world kept in step with a giskard over ROS, which
# lost updates and stopped the demo) from the lobby's state of that moment (GARMI's
# pose and joints, where the bowl and the spoon lie: those CRAM holds, or has in a
# drawer, as CRAM has them), and executed here before the next is planned: the
# arms', hands', lift's and head's targets (their actuators), the base driven along
# CRAM's path by its own controller (its goal marker kept on CRAM's pose BASE_LEAD s
# ahead; the execution waits while the base is BASE_LAG behind). Whether the bowl and
# the spoon come along is up to the lobby's physics (FOLLOW: they are moved along with
# CRAM's instead); the tree checks it: after a pick, the object in a hand (HELD of it,
# LIFTED over where it lay), after a place, on its target (NEAR). A step that fails
# (CRAM finds no plan, its plan fails part way: executed as far as CRAM got, or the
# check fails) is tried again, TRIES times at most: a pick parked first, a place from
# the pick (park, pick, park, place). The plan after a failure first puts CRAM's world
# back to the lobby's (lobby_cram.garmi_act's reset): the objects no hand holds here
# where they lie, let go of in CRAM's too, the drawers as open as here. A step plans in
# some 2-40 s (wall time; each plan's row keeps how long it took).
#
# In CRAM's world (lobby_cram.garmi_world) GARMI is the lobby's (GARMI's MJCF, in the
# shape CRAM's Garmi class finds its parts in: lobby_cram._lobby_garmi_xml; no collision
# checks between its own links), and the apartment's drawers have a handle each and open the other way (CRAM's conventions;
# the lobby's model unchanged: its handle CRAM's grasp, lobby_cram._cram_env).
import math
import time as _clock  # (wall time: how long CRAM plans; lobby.time() is the simulated one)
import py_trees
from py_trees.common import Status
import lobby

APARTMENT = "mjcf_assets/environments/aicor/garmi_apartment_usd/garmi_apartment_usd.xml"
GARMI = "mjcf_assets/robots/aicor/garmi_planar/garmi_planar.xml"  # (its base on planar joints: no wheel slip)
CORAPLEX_OBJECTS = True      # the bowl and the spoon coraplex's own demo carries (its meshes: CRAM's and the lobby's the same
                             # shape; mjcf_assets/scripts/import_coraplex_objects.py), else robocasa's of the library
if CORAPLEX_OBJECTS:
    BOWL = "mjcf_assets/objects/aicor/coraplex_bowl/coraplex_bowl.xml"     # (14 cm across, 6.7 cm high, its frame 3.2 cm over its bottom)
    SPOON = "mjcf_assets/objects/aicor/coraplex_spoon/coraplex_spoon.xml"  # (21.7 cm long, its frame 0.6 cm over its bottom)
    SPOON_YAW = math.pi / 2  # (long along its x: turned to lie along y, as robocasa's does)
else:
    BOWL = "mjcf_assets/objects/robocasa/bowl_1/bowl_1.xml"     # (12 cm across, 5.3 cm high)
    SPOON = "mjcf_assets/objects/robocasa/spoon_1/spoon_1.xml"  # (17 cm long)
    SPOON_YAW = 0.0          # (long along its y)
COUNTER = 0.945              # the kitchen counter's top (m), over the drawers at x -0.31..0.13, y 7.1..7.66
DRAWER = "cabinet_0000_drawer_1"  # the top drawer there, its bottom at z 0.725: the spoon lengthwise at its front
                             # (where it comes out from under the counter, opened, for the hand to lift it)
GARMI_AT = (0.5, 5.8, math.pi / 2)  # in the room, facing the kitchen
# (model, x, y, yaw, z): z, where the model's origin is (an object's: its bottom, about)
THINGS = [(APARTMENT, 0.0, 0.0, 0.0, 0.0), (GARMI, *GARMI_AT, 0.0),
          (BOWL, 0.0, 7.25, 0.0, COUNTER + 0.002), (SPOON, -0.09, 7.28, SPOON_YAW, 0.727)]
TABLE = 0.76                 # the dining table's top (x 1.43..2.28, y 4.1..5.45)
TARGETS = ({"bowl": [1.6, 5.2, TABLE + 0.035], "spoon": [1.6, 5.45, TABLE + 0.01]} if CORAPLEX_OBJECTS else
           {"bowl": [1.6, 5.2, TABLE + 0.03], "spoon": [1.6, 5.45, TABLE + 0.02]})  # (their free bodies', m)
SPEED = 1.0                  # CRAM's time per simulated s here
FOLLOW = False               # the bowl and the spoon moved along with CRAM's (else: physics alone)
TICK = 0.1                   # s (simulated): how often the Behavior panel ticks the tree
PHYSICS = {"noslip_iterations": 10, "timestep": 0.002}  # the Physics panel's (noslip: a held object slips less)
BASE_LEAD = 0.5              # s: the base's goal marker on CRAM's path this far ahead of the execution
BASE_LAG = (0.08, 0.1)       # m, rad: the execution waits while the base is farther than this from CRAM's pose
BASE_WAIT = 3.0              # s (simulated): but not longer than this at a time
TRIES = 10                    # a pick (parked first), and a pick-and-place, at most this many times
HELD = 0.25                  # m: an object this close to a hand's body (the wrist's flange, 10 cm behind its TCP) is in it,
LIFTED = 0.03                # m: and this much over where it lay
NEAR = 0.10                  # m: a placed object this close to its target is on it
CHECK = True                 # a pick's and a place's outcome checked in the lobby (Check: a failed one tried again);
                             # off: each step done once CRAM's plan has played (only CRAM's own failures tried again)
SYNC = "full"                # before every step, CRAM's world from the lobby's: "full", all of it (GARMI's base and joints,
                             # the drawers, the objects: those in a hand here, in CRAM's hand as here; lobby_cram.garmi_act's
                             # sync); "tolerant", only what is far off (SYNC_TOL), the objects lying free (after a failure: all)
CHECK_WAIT = 10.0             # s (simulated): the tree waits this long after each check (its log, and the step's rows, seen)
HANDS = ("left_fr3_hand", "right_fr3_hand")
LIVE = True                  # CRAM's world shown live in the session's cramera viewer (its address printed); off: CRAM's world starts faster
VIEW = {"distance": 3.5, "azim": -2.3, "elev": 0.55, "up": 0.9}  # the window's camera turned to GARMI at the start:
                             # 3.5 m off, from behind on its left as it faces the kitchen, 0.9 m over its base (lobby.view)
plan = {}                    # the lobby's names: "apartment", "garmi", "bowl", "spoon"
state = {"failed": False}    # a step failed: the next plan puts CRAM's world back to the lobby's first;
                             # "held": the objects CRAM's GARMI holds after the last plan, "lay": where each lay at first


def obj_pose(name):
    b = lobby.body(f"{plan[name]}/root")  # (a library object's free body)
    return [b["x"], b["y"], b["z"], *b["quat"]]


def joints(of="garmi", bodies=None):
    return {j["name"].split("/")[-1]: j["qpos"] for bd in lobby.inspect(plan[of], bodies)["bodies"]
            for j in bd.get("joints", []) if isinstance(j.get("qpos"), (int, float))}


def hand_off(name):
    """How far the object `name` is from GARMI's nearer hand (m)."""
    p = obj_pose(name)[:3]
    return min(math.dist(p, [b["x"], b["y"], b["z"]]) for b in (lobby.body(f"{plan['garmi']}/{h}") for h in HANDS) if b)


def in_hand(name):
    """Whether the object `name` is in a hand here: HELD of it, LIFTED over where it lay at first."""
    lay = state.get("lay", {}).get(name)
    return hand_off(name) <= HELD and (lay is None or obj_pose(name)[2] - lay[2] >= LIFTED)


class Ready(py_trees.behaviour.Behaviour):
    """Notes the names, sets PHYSICS (a new timestep rebuilds the world: waits for it),
    switches GARMI's IK off (its joints are CRAM's) and its base controller on (it drives
    the base along CRAM's path), clears its goal and puts the camera on it (VIEW)."""

    def update(self):
        plan["apartment"], plan["garmi"], plan["bowl"], plan["spoon"] = spawn.names
        ph = lobby.physics()
        if any(abs((ph.get(k) or 0) - v) > 1e-9 for k, v in PHYSICS.items()):
            lobby.physics(**PHYSICS)
            self.feedback_message = "physics…"
            return Status.RUNNING
        g = plan["garmi"]
        c = lobby.controllers(g) or {}
        todo = [(k, on) for k, on in (("ik", False), ("base", True)) if bool(c.get(k)) != on]
        for k, on in todo:
            lobby.set_controller(g, k, on)
        if todo:
            self.feedback_message = ", ".join(f"{k} {'on' if on else 'off'}" for k, on in todo) + "…"
            return Status.RUNNING
        lobby.stop(g)
        lobby.view(g, **VIEW)
        return Status.SUCCESS


def objects():
    """The bowl and the spoon for CRAM: [model, pose, parent, level]; the spoon told level
    (it settles tilted, and CRAM finds no grasp of it so: lobby_cram.garmi_transport's level)."""
    return {"bowl": [BOWL, obj_pose("bowl"), None], "spoon": [SPOON, obj_pose("spoon"), DRAWER, True]}


def start_cell():
    p = lobby.pose(plan["garmi"])
    return lobby.cram_call("garmi_start", [p["x"], p["y"], p["yaw"]], joints(), objects(), [[APARTMENT, 0.0, 0.0, 0.0, 0.0]],
                           robot=GARMI, live=LIVE)  # (CRAM plans with this very model: lobby_cram._lobby_garmi_xml)


def act_cell(action, obj=None):
    p = lobby.pose(plan["garmi"])
    again = {}
    if SYNC == "full":  # (all of it, every step: no reset after a failure needed)
        state["failed"] = False
        again = {"sync": "full", "held_here": [n for n in ("bowl", "spoon") if in_hand(n)],
                 "env_joints": joints("apartment", "drawer")}
    elif state["failed"]:  # (CRAM's world back to the lobby's: what no hand holds here, the drawers)
        again = {"reset": [n for n in ("bowl", "spoon") if hand_off(n) > HELD],
                 "env_joints": joints("apartment", "drawer")}
        state["failed"] = False
        print(f"{action}{' ' + obj if obj else ''}: CRAM's world reset to the lobby's (the {', '.join(again['reset']) or 'no'} objects, "
              f"{len(again['env_joints'])} drawers)")
    return lobby.cram_call("garmi_act", action, [p["x"], p["y"], p["yaw"]], joints(),
                           {n: obj_pose(n) for n in ("bowl", "spoon")}, obj=obj,
                           target=TARGETS[obj] if action == "place" else None, **again)


class Plan(py_trees.behaviour.Behaviour):
    """CRAM plans (`cell()`'s cell): RUNNING meanwhile, its row showing for how long
    (wall time); SUCCESS with the plan in .result once there is one, also of a step that
    failed part way (what CRAM did till then; its error printed: .failed), else
    FAILURE. Its row keeps how long it took. steps=False: a cell with no plan to execute
    (CRAM's world): SUCCESS once it is done."""

    def __init__(self, name, cell, steps=True):
        super().__init__(name)
        self.cell, self.steps = cell, steps

    def initialise(self):
        self.lay = {n: obj_pose(n) for n in ("bowl", "spoon")} if plan.get("bowl") else {}  # (where they lie: Check's)
        for n, pose in self.lay.items():
            state.setdefault("lay", {}).setdefault(n, pose)
        self.job, self.result, self.failed, self.t0 = lobby.cram_run(self.cell()), None, None, _clock.monotonic()

    def update(self):
        r = lobby.cram_result(self.job)
        secs = _clock.monotonic() - self.t0
        if r is None:
            self.feedback_message = f"planning ({secs:.0f} s)"
            return Status.RUNNING
        v = r.get("value") if isinstance(r.get("value"), dict) else {}
        done = bool(r.get("ok")) and (bool(v.get("ctrl")) if self.steps else v.get("ok") is not False)
        if not done:
            self.feedback_message = f"CRAM, after {secs:.0f} s: " + str(v.get("error") or r.get("error")).strip()
            state["failed"] = True
            return Status.FAILURE
        if self.steps and not v.get("ok"):
            self.failed = v.get("error")
            print(f"{self.name}: CRAM's plan failed part way ({len(v['ctrl'])} steps; executed): {self.failed}")
        self.result = {"value": v}
        if self.steps:
            state["held"] = v.get("held") or []
        if not self.steps:  # (CRAM's world: where it is followed live)
            lobby._live_note(v, self.name)
        self.feedback_message = f"took {secs:.1f} s" + (f": {len(v['ctrl'])} steps" if self.steps else "") \
            + ("" if v.get("ok") is not False else " (failed part way)")
        print(f"{self.name}: {self.feedback_message}")
        return Status.SUCCESS


class Execute(py_trees.behaviour.Behaviour):
    """CRAM's plan (cram's result) executed: every tick the actuators' targets of
    the step its time has come to (ramped to over a tick), and the base's goal marker
    on CRAM's pose BASE_LEAD s on, for its controller to drive it there. The
    execution's clock stops while the base is BASE_LAG from CRAM's pose of the step
    (at most BASE_WAIT s at a time): the arms do not reach for what the base has not
    brought them to. SUCCESS at its end, the base there."""

    def __init__(self, name, cram):
        super().__init__(name)
        self.cram = cram

    def initialise(self):
        self.t = self.cram.result["value"]
        self.clock, self.prev, self.since = 0.0, lobby.time(), lobby.time()
        n, dt = len(self.t["ctrl"]), self.t["dt"]
        sy = self.t.get("synced") or {}
        h = sy.get("held") or {}
        print(f"{self.name}: {n} steps of {dt} s ({n * dt:.0f} s)"
              + (f"; the lobby's base, {sy.get('joints', 0)} joints taken" if sy.get("base") else f"; {sy.get('joints', 0)} joints taken" if sy else "")
              + (f"; in the hand as here: {', '.join(h['moved'])}" if h.get("moved") else "")
              + (f"; in the hand as CRAM has it: {h['kept']}" if h.get("kept") else "")
              + (f"; in a hand here, not CRAM's: {', '.join(h['not_cram'])}" if h.get("not_cram") else ""))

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
        if k >= n - 1 and (not behind or now - self.since > BASE_WAIT):
            if self.cram.failed:
                state["failed"] = True
                self.feedback_message = f"CRAM's plan failed part way: {self.cram.failed}"
                return Status.FAILURE
            return Status.SUCCESS
        return Status.RUNNING


class Check(py_trees.behaviour.Behaviour):
    """A pick's or a place's outcome in the lobby: after a pick, `obj` in a hand (HELD
    of it, LIFTED over where it lay when the pick was planned: `plan_`'s); after a place,
    on its target (NEAR). FAILURE else (the next plan resets CRAM's world: state). Its
    outcome held CHECK_WAIT s (simulated) before it is given, either way (its log seen)."""

    def __init__(self, name, action, obj, plan_):
        super().__init__(name)
        self.action, self.obj, self.plan_ = action, obj, plan_

    def initialise(self):
        self.outcome = self.t = None

    def update(self):
        if self.outcome is None:
            self.outcome, self.t = self.check(), lobby.time()
        if lobby.time() - self.t < CHECK_WAIT:
            return Status.RUNNING
        return self.outcome

    def check(self):
        o = obj_pose(self.obj)
        if self.action == "pick":
            off, up = hand_off(self.obj), o[2] - self.plan_.lay[self.obj][2]
            ok, what = off <= HELD and up >= LIFTED, f"{off * 100:.0f} cm from the hand, {up * 100:+.0f} cm"
        else:
            off = math.dist(o[:3], TARGETS[self.obj])
            ok, what = off <= NEAR, f"{off * 100:.0f} cm from its target"
        self.feedback_message = f"the {self.obj} {what}"
        print(f"{self.name}: {'ok' if ok else 'failed'}: {self.feedback_message}")
        if not ok:
            state["failed"] = True
            return Status.FAILURE
        return Status.SUCCESS


class Held(py_trees.behaviour.Behaviour):
    """Whether `obj` is picked up already, in CRAM's world and in the lobby's: CRAM's
    GARMI holds it after the last plan, and here it is in a hand (HELD of it, LIFTED over
    where it lay at first). SUCCESS so (a pick whose plan failed part way after the
    grasp, e.g. as it lifted it: not picked again, from the hand), else FAILURE."""

    def __init__(self, obj):
        super().__init__(f"{obj} held already?")
        self.obj = obj

    def update(self):
        o = self.obj
        held = o in state.get("held", []) and in_hand(o)
        self.feedback_message = "yes" if held else "no"
        if held:
            print(f"{o}: held already (by CRAM's GARMI and here, {hand_off(o) * 100:.0f} cm from the hand): not picked again")
        return Status.SUCCESS if held else Status.FAILURE


def step(action, obj=None):
    """A step: CRAM plans it from the lobby's state now, then it is executed (a pick's
    or a place's outcome then checked: CHECK)."""
    name = f"{action} {obj}" if obj else action
    p = Plan(f"{name}: plan", lambda: act_cell(action, obj))
    check = [Check(f"{name}: check", action, obj, p)] if CHECK and action in ("pick", "place") else []
    return py_trees.composites.Sequence(name, memory=True, children=[p, Execute(f"{name}: execute", p), *check])


def transport(obj):
    """TransportAction's steps for `obj`, tried again where they fail: the pick (parked
    first) TRIES times, the whole from the pick (a place failing: the object dropped,
    or not on its target) TRIES times."""
    pick = py_trees.composites.Selector(f"{obj} picked up", memory=True, children=[
        Held(obj), py_trees.composites.Sequence(f"park, pick {obj}", memory=True, children=[step("park"), step("pick", obj)])])
    return py_trees.decorators.Retry(f"{obj}, again if it fails", py_trees.composites.Sequence(f"carry {obj}", memory=True, children=[
        py_trees.decorators.Retry(f"pick {obj}, again if it fails", pick, TRIES),
        step("park"),
        step("place", obj),
    ]), TRIES)


spawn = lobby.Spawn("apartment, GARMI, bowl and spoon", THINGS)
root = py_trees.composites.Sequence("GARMI carries bowl and spoon by CRAM", memory=True, children=[
    spawn,
    lobby.Cram(restart=True),  # (a fresh CRAM kernel: what earlier runs built goes)
    Ready("Ready"),
    lobby.Wait(1.0),  # (the bowl and the spoon settled)
    Plan("CRAM's world", start_cell, steps=False),
    # TransportAction's steps, the bowl's and then the spoon's
    transport("bowl"),
    transport("spoon"),
    step("park"),
])

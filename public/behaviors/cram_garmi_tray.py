# CRAM plans for GARMI, a person teleoperates a G1 (in VR): in an L-shaped kitchen, a
# coraplex bowl lies in the top drawer of the drawer stack at its long side's right end; a
# wooden tray with a hand hole in each end lies on a white table some way off. At the
# table's other side stands AICOR's TIAGo, teleoperated (in VR) too
# (TELEOP): CRAM's world has them where the lobby has them, as the G1, GARMI keeping clear.
# The person, as the G1 (Dex3 hands: two fingers in each hole), lifts the tray
# off the table and carries it to the kitchen, beside GARMI; GARMI, by CRAM,
# opens the drawer, takes the bowl out and puts it on the tray the G1 holds.
#
# GARMI's part, after the bowl is in its hand: it waits, holding it, for the
# tray (WaitForTray: off the table, within TRAY_NEAR of GARMI's base, still for
# TRAY_STILL s: the G1, teleoperated, holds it there), then puts the bowl on it
# (CRAM's place, its target the tray's middle as the lobby has it then, the bowl
# on its floor, turned as it is held, GARMI facing the tray: its hand on the bowl's
# side towards GARMI, not reaching round to the tray's far side; GARMI driving up
# to it, the G1 and the tray kept clear of), parks, and checks it lies on the tray
# (OnTray), again if not.
#
# Up to the bowl in its hand: CRAM plans each step from the
# lobby's state of that moment (lobby_cram.garmi_act, all of it taken: GARMI's
# base and joints, the drawers, the bowl and the tray, the G1), the lobby plays
# it back (Execute: the arms' targets, the base's goal along CRAM's path), and
# its outcome is checked here: park, open the drawer (CRAM's MoveAndOpenAction:
# its handle grasped and pulled; OpenDrawn: out OPENED of its travel, else
# again), park, then pick the bowl (CRAM's MoveAndPickUpAction, planned with the
# drawer and the bowl where the lobby has them after the opening: the lobby's
# drawer stops some cm short of CRAM's, the bowl with it; Check: the bowl in a
# hand and lifted), a failed pick tried again (parked first).
#
# Before that: the scene (the kitchen, the bowl in its drawer, the table, the tray on
# it, GARMI before the drawer stack and the G1 before the table), the physics
# set, a fresh CRAM kernel, and CRAM's world built from the lobby's
# (lobby_cram.garmi_start): the kitchen and the table as they stand (CRAM finds
# the kitchen's drawers, each with its handle), the bowl in the top drawer (it
# moves with it), the tray, GARMI (the lobby's model of it, its base and joints
# as here) and the G1 (CRAM does not control it: its pose and joints as here).
# Every pose is in the world's frame; the kitchen's things (the drawer, the bowl
# in it) follow KITCHEN (kitchen() turns its frame's points into the world's).
import math
import time as _clock
import py_trees
from py_trees.common import Status
import lobby

KITCHEN_MODEL = "mjcf_assets/objects/private_meshes/l_kitchen_appliances/l_kitchen_appliances.xml"  # (2.6 m along x, its front its -y
# side; its return, 1.72 m, at its -x end, out towards -y)
TABLE = "mjcf_assets/environments/custom/white_table/white_table.xml"  # (80 x 80 cm)
TRAY = "mjcf_assets/objects/custom/wooden_tray/wooden_tray.xml"  # (32 x 44 cm, the hand holes in its ends: its y axis;
                             # its long sides at -x, +x: CRAM's robots come at an object from its -x side)
BOWL = "mjcf_assets/objects/aicor/coraplex_bowl/coraplex_bowl.xml"  # (14 cm across, 6.7 cm high, its origin its bottom)
GARMI = "mjcf_assets/robots/aicor/garmi_planar/garmi_planar.xml"  # (its base on planar joints: no wheel slip; two FR3 arms)
G1 = "unitree_g1_with_hands"  # (menagerie's, Dex3 hands)
G1_MODEL = "mjcf_assets/robots/mujoco_menagerie/unitree_g1/g1_with_hands.xml"  # (its file, for CRAM)
TIAGO = "mjcf_assets/robots/aicor/tiago/tiago.xml"  # (AICOR's TIAGo, its base planar; teleoperated in VR)
TOP = 0.725                  # the white table's top (m)

KITCHEN = (0.0, 0.0, 0.0)    # the kitchen: x, y, yaw (its front, the drawers' fronts, towards its -y)
# in the kitchen's frame: the drawer stack's top drawer (its slide along -y, 0 to 34.5 cm out), its floor's top
# (m over the floor), what is inside it (across x: +-15.7 cm; along y, shut: 28.6 to 74.6 cm), its handle
DRAWER = "l_kitchen_appliances_b4_top_drawer_joint"
DRAWER_X, DRAWER_FLOOR = 1.1, 0.6961
HANDLE = (1.1, 0.2475, 0.7735)
# the bowl in the drawer (kitchen frame, the drawer shut): at its front, so with the drawer out (34.5 cm) all of
# it is clear of the worktop's front (y 0.2475) and can be lifted out (the worktop over the drawer 5.5 cm above
# the bowl's rim)
BOWL_IN_DRAWER = (DRAWER_X, 0.45)
GARMI_AT = (1.1, -1.05, math.pi / 2)  # x, y, yaw: before the drawer stack, facing it (the drawer out to y -0.08; its
                                       # base 0.8 x 0.6 m, its front some 40 cm before its origin; its hands, as spawned, 85 cm: 12 cm short of the drawer out)
TABLE_AT = (0, -5, 0.0)          # the white table, some 4 m from GARMI
TRAY_AT = (TABLE_AT[0], TABLE_AT[1] + 0.24, math.pi / 2)  # on the table, turned: its handles along x (the G1's left and
                                                          # right), its -x side (where GARMI comes from) at -y
G1_AT = (TABLE_AT[0], TABLE_AT[1] + 0.85, -math.pi / 2)  # before the table's +y edge, facing it (-y)
TIAGO_AT = (TABLE_AT[0] - 1, TABLE_AT[1], 0.0)  # before the table's -x edge, facing it (+x)
# the robots people teleoperate (in VR), CRAM's GARMI keeping clear of them: the lobby's name, model, (CRAM's) file,
# the body CRAM's world puts where the lobby has it (its root), where it stands
TELEOP = (("g1", G1, G1_MODEL, "pelvis", G1_AT),
          ("tiago", TIAGO, TIAGO, "base_footprint", TIAGO_AT))
NOSLIP = 10                  # the noslip post-pass's iterations (a held thing slips less)
TIMESTEP = 0.005             # s: the physics' step
CONE = "pyramidal"           # the friction cone
SYNC = 60                    # a server's world: its states a second
LIVE = True                  # CRAM's world shown live in the session's cramera viewer (its address printed); off: CRAM's world starts faster
SAVE_AS = "garmi_tray"       # the live recording saved as this scene (and the time: garmi_tray_1203_154210) once GARMI's last step
                             # is done (lobby_cram.live_save; None: not saved); the cramera viewer lists it
DRAWER_BODY = DRAWER.removesuffix("_joint")  # (CRAM's body of the drawer: what the bowl lies in)
OBJECTS = ("bowl", "tray")   # what CRAM's world has of the lobby's objects (the tray: no semantic annotation, kept clear of)
SPEED = 1.0                  # CRAM's time per simulated s here
TICK = 0.1                   # s (simulated): how often the Behavior panel ticks the tree
BASE_LAG = (0.03, 0.05)      # m, rad: the execution waits while the base is farther than this from CRAM's pose
ARRIVED = (0.01, 0.02, 0.02)  # m, rad (the base's), rad (an arm joint's): before a gripper closes or opens, the
                             # execution waits till GARMI is this near CRAM's pose of that step
LAG_WAIT = 3.0               # s (simulated): but not longer than this at a time
GRIP = 0.5                   # s (simulated): after a gripper moved, the execution waits at least this long, and till its
FINGERS_STILL = 0.0003       # fingers move less than this (m) in a tick (CRAM's close at once: the lobby's take some 0.5 s)
TRIES = 5                    # an opening, and a pick (parked first), at most this many times
TRAVEL = 0.345               # m: the drawer's travel
CLOSED = 0.03                # m: the drawer out no more than this: shut (CRAM's CloseAction pushes it to 1 cm out)
OPENED = 0.7                 # the drawer out this share of its travel: open (lobby_cram.OPEN_ENOUGH: CRAM's too)
HELD = 0.25                  # m: an object this close to a hand's body (the wrist's flange, 10 cm behind its TCP) is in it,
LIFTED = 0.05                # m: and this much over where it lay at first (checked once the arms are parked after the pick:
                             # CRAM's pick lifts it only some 3 cm, the bowl hanging tilted from its rim, its middle less)
LIVE_SYNC = 0.2              # s (wall): CRAM's world taken to the lobby's state this often at most (LiveSync; None: only as
                             # each step is planned), a cell after the last one's reply, none while CRAM plans
COLLISION_AVOIDANCE = True  # False: CRAM plans GARMI's steps without collision avoidance (lobby_cram.garmi_act's
                             # collision_avoidance: its arms and its base's drive keep clear of nothing)
WAIT_FOR_G1 = True          # False: no waiting for the G1 to bring the tray: GARMI drives to it where it lies (on the
                             # white table, some 4 m off) and puts the bowl on it there (to try the place alone)
TRAY_NEAR = 1.5              # m: the tray this near GARMI's base (across the floor) for the place
TRAY_STILL = 1.0             # s (simulated): and still this long (moving less than TRAY_REST a tick)
TRAY_REST = 0.003            # m
TRAY_FLOOR = 0.012           # m: the tray's floor over its body's origin (its board's top)
BOWL_ORIGIN = 0.0325         # m: the bowl's free body over its bottom
PLACE_ABOVE = 0.2            # m: the place's pre-place, GARMI's TCP this far over where it lets the bowl go (clear of the
                             # tray's 11 cm end boards and the G1's hands), coming straight down from there (coraplex's: 0.1)
ON_TRAY = (0.09, 0.15, 0.03)  # m: the bowl on the tray, its middle this near the tray's (along its x, its y) and its bottom
                             # this near the tray's floor
OBJ_TOL = 0.015              # m: an object no hand holds left where CRAM has it if the lobby's is this near (the bowl just
                             # put down: a few mm off, CRAM's fingers, still at it, in it; its next plan fails at once)
CHECK_WAIT = 3.0             # s (simulated): the tree waits this long after each check (its log seen)
HANDS = ("left_fr3_hand", "right_fr3_hand")
GRIPPING = (0.0005, 0.036)   # m: a hand's finger this far out, closed on something (0: closed on nothing, 0.04: open)
plan = {}                    # the lobby's names: "kitchen", "table", "tray", "bowl", "garmi", "g1", "tiago"
state = {}                   # "held": the objects CRAM's GARMI holds after the last plan, "lay": where each lay at first


def kitchen(x, y, z=0.0):
    """A point (x, y, z) of the kitchen's frame in the world's."""
    kx, ky, kyaw = KITCHEN
    c, s = math.cos(kyaw), math.sin(kyaw)
    return kx + c * x - s * y, ky + s * x + c * y, z


def things():
    bx, by, _ = kitchen(*BOWL_IN_DRAWER)
    return [(KITCHEN_MODEL, *KITCHEN, 0.0),
            (TABLE, *TABLE_AT, 0.0),
            (TRAY, *TRAY_AT, TOP),
            (BOWL, bx, by, KITCHEN[2], DRAWER_FLOOR + 0.002),
            (GARMI, *GARMI_AT, 0.0),
            *[(model, *at, 0.0) for _, model, _, _, at in TELEOP]]


def obj_pose(name):
    b = lobby.body(f"{plan[name]}/{'root' if name == 'bowl' else 'wooden_tray'}")  # (a library object's free body)
    return [b["x"], b["y"], b["z"], *b["quat"]]


def joints(of, bodies=None):
    return {j["name"].split("/")[-1]: j["qpos"] for bd in lobby.inspect(plan[of], bodies)["bodies"]
            for j in bd.get("joints", []) if isinstance(j.get("qpos"), (int, float))}  # (1-DoF joints)


def teleop_state():
    """The teleoperated robots as the lobby has them, for CRAM (it does not control them): each
    one's root body's pose and its joints."""
    out = {}
    for n, _, _, root, _ in TELEOP:
        b = lobby.body(f"{plan[n]}/{root}")
        if b:
            out[n] = {"pose": [b["x"], b["y"], b["z"], *b["quat"]], "joints": joints(n)}
    return out


def start_cell():
    """CRAM's world from the lobby's (lobby_cram.garmi_start)."""
    p, t = lobby.pose(plan["garmi"]), lobby.pose(plan["table"])
    return lobby.cram_call(
        "garmi_start", [p["x"], p["y"], p["yaw"]], joints("garmi"),
        {"bowl": [BOWL, obj_pose("bowl"), DRAWER_BODY], "tray": [TRAY, obj_pose("tray"), None]},
        [[KITCHEN_MODEL, KITCHEN[0], KITCHEN[1], 0.0, KITCHEN[2]], [TABLE, t["x"], t["y"], 0.0, t["yaw"]]],
        robot=GARMI, live=LIVE, passive={n: [f, *at[:2], 0.0, at[2]] for n, _, f, _, at in TELEOP}, passive_state=teleop_state(),
        env_joints=joints("kitchen"))


def hand_off(name):
    """How far the object `name` is from GARMI's nearer hand (m)."""
    p = obj_pose(name)[:3]
    return min(math.dist(p, [b["x"], b["y"], b["z"]]) for b in (lobby.body(f"{plan['garmi']}/{h}") for h in HANDS) if b)


def in_hand(name):
    """Whether the object `name` is in a hand here: a hand HELD of it closed on something
    (its finger GRIPPING out), however high (CRAM's pick lifts it only some 3 cm)."""
    p, q = obj_pose(name)[:3], joints("garmi")
    for h in HANDS:
        b = lobby.body(f"{plan['garmi']}/{h}")
        f = q.get(h.replace("_hand", "_finger_joint1"), 0.0)
        if b and math.dist(p, [b["x"], b["y"], b["z"]]) <= HELD and GRIPPING[0] < f < GRIPPING[1]:
            return True
    return False


def sync_args():
    """The lobby's state now, as lobby_cram.garmi_act and garmi_sync take it: GARMI's base
    and joints, the objects, and keyword arguments (the drawers, what a hand holds here,
    the G1)."""
    p = lobby.pose(plan["garmi"])
    return ([p["x"], p["y"], p["yaw"]], joints("garmi"), {n: obj_pose(n) for n in OBJECTS},
            {"env_joints": joints("kitchen"), "held_here": [n for n in OBJECTS if n != "tray" and in_hand(n)],
             "passive_state": teleop_state(), "held_pose": "cram", "obj_tol": OBJ_TOL})  # (what both hold, in CRAM's hand as
                                                                                     # its grasp has it; OBJ_TOL)


def act_cell(action, obj=None, target=None, **extra):
    """A step for CRAM (lobby_cram.garmi_act), from all of the lobby's state now; target:
    a place's [x, y, z] (the object's free body's), or a function returning it."""
    base, q, poses, kw = sync_args()
    target = target() if callable(target) else target
    return lobby.cram_call("garmi_act", action, base, q, poses, obj=obj, target=target and [float(v) for v in target],
                           sync="full", collision_avoidance=COLLISION_AVOIDANCE, **kw, **extra)


def tray_frame():
    """The tray as the lobby has it: its middle (x, y), its floor's height and its yaw."""
    t = obj_pose("tray")
    qw, qx, qy, qz = t[3:7]
    return t[0], t[1], t[2] + TRAY_FLOOR, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def on_tray():
    """Where the bowl goes on the tray now (its free body's x, y, z): the tray's middle, on its floor."""
    x, y, floor, _ = tray_frame()
    return x, y, floor + BOWL_ORIGIN


def save_cell(failed=False):
    """The live recording saved as a scene (lobby_cram.live_save), named SAVE_AS and the time (failed: SAVE_AS,
    "failed" and the time: a step failed for good); its task "handover" and the time (the cramera viewer lists
    one recording of a task: each its own), its robot "garmi"."""
    at = _clock.strftime('%m%d_%H%M%S')
    return lobby.cram_call("live_save", f"{SAVE_AS}_{'failed_' if failed else ''}{at}", task=f"handover_{at}", robot="garmi")


def save(failed=False):
    """The recording saved (save_cell); a failed save only its message, the sync kept on."""
    return py_trees.decorators.FailureIsSuccess(
        "save the recording (a failed save: its message, the sync kept on)",
        lobby.CramRun("save the recording" + (" (a step failed)" if failed else ""), lambda: save_cell(failed), on_result=saved))


def saved(r):
    v = r.get("value") or {}
    print(f"the recording saved as the scene {v.get('scene')} ({v.get('frames')} frames)")


def world_built(r):
    v = r.get("value") or {}
    print(f"CRAM's world: {v.get('secs')} s; drawers {v.get('drawers')}; CRAM does not control {v.get('passive')}")


def open_viewer(state):
    """The session's cramera viewer (following CRAM's world live) in a popup, once per page."""
    url = lobby.cram_live_url()
    if url and lobby.open_url(url, popup=True, once=True) is False:
        print(f"the browser blocked the popup (allow popups for this page): {url}")


class Ready(py_trees.behaviour.Behaviour):
    """Notes the names, sets noslip, the cone and the timestep (a server's world:
    the sync rate too, for everyone there), switches GARMI's IK off (its joints are
    CRAM's) and its base controller off (Execute sets its base's joints' targets). The teleoperated robots' (G1, TIAGo) controllers are left as they are (the people's, in VR)."""

    def update(self):
        plan.update(zip(("kitchen", "table", "tray", "bowl", "garmi", *(t[0] for t in TELEOP)), spawn.names))
        ph = lobby.physics()
        want = dict(noslip_iterations=NOSLIP, cone=CONE, timestep=TIMESTEP, **({"stateHz": SYNC} if lobby.networked() else {}))
        if any(ph.get(k) != v if isinstance(v, str) else abs((ph.get(k) or 0) - v) > 1e-9 for k, v in want.items()):
            lobby.physics(**want)
            self.feedback_message = "physics…"
            return Status.RUNNING  # (a new timestep rebuilds the world: looked at again next tick)
        g = plan["garmi"]
        c = lobby.controllers(g) or {}
        todo = [(k, on) for k, on in (("ik", False), ("base", False)) if bool(c.get(k)) != on]
        for k, on in todo:
            lobby.set_controller(g, k, on)
        if todo:
            self.feedback_message = ", ".join(f"{k} {'on' if on else 'off'}" for k, on in todo) + "…"
            return Status.RUNNING
        print("the scene:", ", ".join(f"{k} {v}" for k, v in plan.items()))
        return Status.SUCCESS


class Plan(py_trees.behaviour.Behaviour):
    """CRAM plans a step (`cell()`'s cell): RUNNING meanwhile; SUCCESS with the plan in
    .result once there is one, also of a step that failed part way (what CRAM did till
    then; its error: .failed), else FAILURE."""

    def __init__(self, name, cell):
        super().__init__(name)
        self.cell = cell

    def initialise(self):
        state["planning"] = True  # (LiveSync waits)
        self.lay = {n: obj_pose(n) for n in OBJECTS}  # (where they lie: Check's)
        for n, pose in self.lay.items():
            state.setdefault("lay", {}).setdefault(n, pose)
        self.job, self.result, self.failed, self.t0 = lobby.cram_run(self.cell()), None, None, _clock.monotonic()

    def update(self):
        r = lobby.cram_result(self.job)
        secs = _clock.monotonic() - self.t0
        if r is None:
            self.feedback_message = f"planning ({secs:.0f} s)"
            return Status.RUNNING
        state["planning"] = False
        v = r.get("value") if isinstance(r.get("value"), dict) else {}
        if not (r.get("ok") and v.get("ctrl")):
            self.feedback_message = f"CRAM, after {secs:.0f} s: " + str(v.get("error") or r.get("error")).strip()
            print(f"{self.name}: {self.feedback_message}")
            return Status.FAILURE
        if not v.get("ok"):
            self.failed = v.get("error")
            print(f"{self.name}: CRAM's plan failed part way ({len(v['ctrl'])} steps; executed): {self.failed}")
        self.result = {"value": v}
        state["held"] = v.get("held") or []
        self.feedback_message = f"took {secs:.1f} s: {len(v['ctrl'])} steps" + ("" if v.get("ok") else " (failed part way)")
        print(f"{self.name}: {self.feedback_message}")
        return Status.SUCCESS


class LiveSync(py_trees.behaviour.Behaviour):
    """CRAM's world kept to the lobby's state between the steps and while they play
    (lobby_cram.garmi_sync, every LIVE_SYNC s at most: a cell once the last one's reply is
    in; none while CRAM plans, its own cell first): the cramera viewer following the lobby.
    Always RUNNING, beside the steps and after them, until the tree is stopped."""

    def initialise(self):
        self.job, self.t, self.n, self.t0, self.ms = None, 0.0, 0, _clock.monotonic(), 0

    def update(self):
        now = _clock.monotonic()
        if self.job is not None:
            r = lobby.cram_result(self.job)
            if r is None:
                return Status.RUNNING
            self.job, v = None, r.get("value") if isinstance(r.get("value"), dict) else {}
            if v.get("ok"):
                self.n, self.ms = self.n + 1, v.get("ms", 0)
            else:
                self.feedback_message = "failed: " + str(v.get("error") or r.get("error"))[:120]
        if state.get("planning") or now - self.t < LIVE_SYNC:
            return Status.RUNNING
        base, q, poses, kw = sync_args()
        self.job, self.t = lobby.cram_run(lobby.cram_call("garmi_sync", base, q, poses, **kw)), now
        self.feedback_message = f"{self.n / max(now - self.t0, 1e-6):.1f} a second ({self.ms} ms in CRAM)"
        return Status.RUNNING


class Execute(py_trees.behaviour.Behaviour):
    """CRAM's plan (`cram`'s result) played back: every tick the actuators' targets of
    the step its time has come to (ramped to over a tick), the base's too (its planar
    joints' position servos, base_x, base_y, base_yaw: CRAM's pose of the step in their
    frame, the base controller off: no goal it stops some cm short of). The clock stops
    while the base is BASE_LAG from CRAM's pose of the step, and before a step where a
    gripper closes or opens till the base and the arms are ARRIVED there (a handle
    grasped where CRAM grasps it), and after it till the fingers are still (GRIP: CRAM's
    close at once, the next step lifts), at most LAG_WAIT s at a time. SUCCESS at its end."""

    def __init__(self, name, cram):
        super().__init__(name)
        self.cram = cram

    def initialise(self):
        self.t = self.cram.result["value"]
        self.clock, self.prev, self.since = 0.0, lobby.time(), lobby.time()
        # the base's joints' frame: where the base is with them at 0 (from its pose and their positions now)
        p, q = lobby.pose(plan["garmi"]), joints("garmi")
        self.yaw0 = p["yaw"] - q["base_yaw"]
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        self.p0 = (p["x"] - (c * q["base_x"] - s * q["base_y"]), p["y"] - (s * q["base_x"] + c * q["base_y"]))
        self.qyaw = q["base_yaw"]
        a, g = self.t["actuators"], self.t["joints"]
        self.grippers = [i for i, n in enumerate(a) if n.endswith("_gripper")]
        self.arm = [(i, g[i][0], g[i][1]) for i, n in enumerate(a) if "_fr3_joint" in n]
        self.fingers = [g[i][0] for i in self.grippers]
        self.grip = None  # (since when, the fingers' positions then): a gripper moved, the execution waits
        n, dt = len(self.t["ctrl"]), self.t["dt"]
        sy = self.t.get("synced") or {}
        print(f"{self.name}: {n} steps of {dt} s ({n * dt:.0f} s); the lobby's state taken: base {sy.get('base')}, "
              f"{sy.get('joints', 0)} joints, the teleoperated robots' {sy.get('passive', 0)}")

    def base_targets(self, k):
        """CRAM's base pose of step k as the base's joints' targets."""
        x, y, yaw = self.t["base"][k]
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        dx, dy = x - self.p0[0], y - self.p0[1]
        d = yaw - self.yaw0 - self.qyaw
        self.qyaw += math.atan2(math.sin(d), math.cos(d))  # (unwrapped: no turn the long way round)
        return {"base_x": c * dx + s * dy, "base_y": -s * dx + c * dy, "base_yaw": self.qyaw}

    def update(self):
        t, g = self.t, plan["garmi"]
        n, dt, now = len(t["ctrl"]), t["dt"], lobby.time()
        step, self.prev = now - self.prev, now
        k = min(int(self.clock / dt), n - 1)
        p = lobby.pose(g)
        x, y, yaw = t["base"][k]
        off = math.hypot(p["x"] - x, p["y"] - y)
        turn = abs(math.atan2(math.sin(p["yaw"] - yaw), math.cos(p["yaw"] - yaw)))
        if self.grip is not None:  # a gripper moved: on once its fingers are still
            q = joints("garmi")
            f = [q.get(j, 0) for j in self.fingers]
            moving = max(abs(a - b) for a, b in zip(f, self.grip[1])) > FINGERS_STILL
            if (moving or now - self.grip[0] < GRIP) and now - self.grip[0] < LAG_WAIT:
                self.grip = (self.grip[0], f)
                self.since = now
                self.feedback_message = f"step {k + 1} of {n}: the fingers"
                return Status.RUNNING
            self.grip = None
        # the next step a gripper changes in: GARMI where CRAM has it first
        gate = k + 1 < n and any(abs(t["ctrl"][k + 1][i] - t["ctrl"][k][i]) > 25 for i in self.grippers)
        if gate:
            q = joints("garmi")
            errs = {j: q.get(j, 0) - t["ctrl"][k][i] / sc for i, j, sc in self.arm}
            worst = max(errs, key=lambda j: abs(errs[j]))
            arm = abs(errs[worst])
            behind = off > ARRIVED[0] or turn > ARRIVED[1] or arm > ARRIVED[2]
        else:
            arm, behind = 0.0, off > BASE_LAG[0] or turn > BASE_LAG[1]
        if not behind or now - self.since > LAG_WAIT:
            if gate:  # (how near GARMI got to CRAM's pose before the gripper moves)
                print(f"{self.name}: step {k + 1}, a gripper next: the base {off * 100:.1f} cm, {math.degrees(turn):.1f} deg off CRAM's, "
                      f"{worst} {errs[worst]:+.3f} rad" + ("" if not behind else " (waited no longer)"))
            self.clock += step * SPEED
            self.since = now
        k0, k = k, min(int(self.clock / dt), n - 1)
        if gate and k > k0:  # (past a gripper's change: the fingers waited for, from the next tick)
            q = joints("garmi")
            self.grip = (now, [q.get(j, 0) for j in self.fingers])
        lobby.set_actuators(g, {**dict(zip(t["actuators"], t["ctrl"][k])), **self.base_targets(k)}, ramp=1.5 * TICK)
        self.feedback_message = (f"step {k + 1} of {n} ({k * dt:.0f} s)"
                                 + (f": the base {off * 100:.1f} cm, {math.degrees(turn):.1f} deg, the arm {arm:.3f} rad off CRAM's"
                                    + (" (a gripper next)" if gate else "") if behind else ""))
        if k >= n - 1 and (not behind or now - self.since > LAG_WAIT):
            if self.cram.failed:
                self.feedback_message = f"CRAM's plan failed part way: {self.cram.failed}"
                return Status.FAILURE
            return Status.SUCCESS
        return Status.RUNNING


class Check(py_trees.behaviour.Behaviour):
    """A pick's outcome in the lobby, once the arms are parked after it: `obj` in a hand
    (HELD of it, LIFTED over where it lay at first), and the drawer how far out. FAILURE
    else. Its outcome held CHECK_WAIT s (simulated) before it is given (its log seen)."""

    def __init__(self, name, obj):
        super().__init__(name)
        self.obj = obj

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
        off, up = hand_off(self.obj), o[2] - state["lay"][self.obj][2]
        ok = in_hand(self.obj) and up >= LIFTED
        self.feedback_message = (f"the {self.obj} {off * 100:.0f} cm from the hand, {up * 100:+.0f} cm; "
                                 f"the drawer {joints('kitchen').get(DRAWER, 0) * 100:.0f} cm out")
        print(f"{self.name}: {'ok' if ok else 'failed'}: {self.feedback_message}")
        return Status.SUCCESS if ok else Status.FAILURE


class Opened(py_trees.behaviour.Behaviour):
    """Whether the drawer is out OPENED of its travel here (shut: out no more than CLOSED):
    SUCCESS so, else FAILURE. Its outcome held CHECK_WAIT s (simulated) when it is a check
    (its log seen)."""

    def __init__(self, name, wait=0.0, shut=False):
        super().__init__(name)
        self.wait, self.shut = wait, shut

    def initialise(self):
        self.outcome = self.t = None

    def update(self):
        if self.outcome is None:
            d = joints("kitchen").get(DRAWER, 0.0)
            ok = d <= CLOSED if self.shut else d >= OPENED * TRAVEL
            self.outcome, self.t = Status.SUCCESS if ok else Status.FAILURE, lobby.time()
            self.feedback_message = f"the drawer {d * 100:.0f} cm out"
            if self.wait:
                print(f"{self.name}: {'ok' if self.outcome == Status.SUCCESS else 'failed'}: {self.feedback_message}")
        if lobby.time() - self.t < self.wait:
            return Status.RUNNING
        return self.outcome


class WaitForTray(py_trees.behaviour.Behaviour):
    """Waits, as long as it takes, for the tray (the G1's, teleoperated) off the table,
    within TRAY_NEAR of GARMI's base (across the floor) and still for TRAY_STILL s."""

    def initialise(self):
        self.last, self.since = None, None

    def update(self):
        now, t, g = lobby.time(), obj_pose("tray"), lobby.pose(plan["garmi"])
        tb = lobby.pose(plan["table"])
        off_table = t[2] > TOP + 0.03 or max(abs(t[0] - tb["x"]), abs(t[1] - tb["y"])) > 0.45
        d = math.hypot(t[0] - g["x"], t[1] - g["y"])
        still = self.last is not None and math.dist(t[:3], self.last[:3]) < TRAY_REST
        self.last = t
        if not (off_table and d <= TRAY_NEAR and still):
            self.since = None
            self.feedback_message = (f"the tray {d:.1f} m from GARMI" + ("" if off_table else ", on the table")
                                     + ("" if still or not off_table else ", moving"))
            return Status.RUNNING
        self.since = self.since if self.since is not None else now
        if now - self.since < TRAY_STILL:
            self.feedback_message = f"the tray {d:.2f} m from GARMI, still {now - self.since:.1f} s"
            return Status.RUNNING
        print(f"the tray {d:.2f} m from GARMI, at {[round(v, 3) for v in t[:3]]}: the bowl goes on it")
        return Status.SUCCESS


class OnTray(py_trees.behaviour.Behaviour):
    """A place's outcome in the lobby, once the arms are parked after it: the bowl out of
    GARMI's hands, on the tray (its middle ON_TRAY of the tray's, along its x and its y;
    its bottom on the tray's floor). FAILURE else. Its outcome held CHECK_WAIT s."""

    def initialise(self):
        self.outcome = self.t = None

    def update(self):
        if self.outcome is None:
            self.outcome, self.t = self.check(), lobby.time()
        if lobby.time() - self.t < CHECK_WAIT:
            return Status.RUNNING
        return self.outcome

    def check(self):
        b = obj_pose("bowl")
        x, y, floor, yaw = tray_frame()
        c, s_ = math.cos(yaw), math.sin(yaw)
        ax, ay = c * (b[0] - x) + s_ * (b[1] - y), -s_ * (b[0] - x) + c * (b[1] - y)
        up = b[2] - BOWL_ORIGIN - floor
        held = in_hand("bowl")
        ok = not held and abs(ax) <= ON_TRAY[0] and abs(ay) <= ON_TRAY[1] and abs(up) <= ON_TRAY[2]
        self.feedback_message = (f"the bowl {ax * 100:+.0f}, {ay * 100:+.0f} cm from the tray's middle, its bottom "
                                 f"{up * 100:+.1f} cm over its floor" + (", still in the hand" if held else ""))
        print(f"{self.name}: {'ok' if ok else 'failed'}: {self.feedback_message}")
        return Status.SUCCESS if ok else Status.FAILURE


class Held(py_trees.behaviour.Behaviour):
    """Whether `obj` is picked up already, in CRAM's world (its GARMI holds it after the
    last plan) and here (in_hand): SUCCESS so (not picked again, from the hand: a pick
    whose park after it failed), else FAILURE."""

    def __init__(self, obj):
        super().__init__(f"{obj} held already?")
        self.obj = obj

    def update(self):
        held = self.obj in state.get("held", []) and in_hand(self.obj)
        self.feedback_message = "yes" if held else "no"
        return Status.SUCCESS if held else Status.FAILURE


def step(action, obj=None, target=None, **extra):
    """A step: CRAM plans it from the lobby's state now (target: act_cell's), the lobby
    plays it back."""
    name = f"{action} {'the drawer' if obj == DRAWER_BODY else obj}" if obj else action
    p = Plan(f"{name}: plan", lambda: act_cell(action, obj, target, **extra))
    return py_trees.composites.Sequence(name, memory=True, children=[p, Execute(f"{name}: execute", p)])


def open_drawer():
    """The drawer opened (CRAM's MoveAndOpenAction), parked first, again if it is not
    out OPENED of its travel (TRIES); nothing done if it is already."""
    return py_trees.composites.Selector("the drawer open", memory=True, children=[
        Opened("the drawer open already?"),
        py_trees.decorators.Retry("open the drawer, again if it fails", py_trees.composites.Sequence(
            "park, open the drawer", memory=True, children=[
                step("park"), step("open", DRAWER_BODY), Opened("open the drawer: check", wait=CHECK_WAIT)]), TRIES)])


def close_drawer():
    """The drawer pushed shut (lobby_cram's "close": CRAM's CloseAction by its handle),
    parked first, again if it is still out more than CLOSED (TRIES); then parked."""
    return py_trees.composites.Sequence("the drawer shut, parked", memory=True, children=[
        py_trees.composites.Selector("the drawer shut", memory=True, children=[
            Opened("the drawer shut already?", shut=True),
            py_trees.decorators.Retry("close the drawer, again if it fails", py_trees.composites.Sequence(
                "park, close the drawer", memory=True, children=[
                    step("park"), step("close", DRAWER_BODY),
                    Opened("close the drawer: check", wait=CHECK_WAIT, shut=True)]), TRIES)]),
        step("park")])


def take_out(obj):
    """`obj` picked up (parked first; not if it is held already: Held), the arms parked
    after (it lifted out, held before GARMI), then checked (Check), again if it fails
    (TRIES): each try looks whether it is held already first."""
    return py_trees.decorators.Retry(f"take {obj} out, again if it fails", py_trees.composites.Sequence(
        f"pick {obj}, park, check", memory=True, children=[
            py_trees.composites.Selector(f"{obj} picked up", memory=True, children=[
                Held(obj), py_trees.composites.Sequence(f"park, pick {obj}", memory=True, children=[step("park"), step("pick", obj)])]),
            step("park"), Check(f"pick {obj}: check", obj)]), TRIES)


def onto_tray(obj):
    """`obj` (held) put on the tray once the G1 holds it near and still (WaitForTray),
    the arms parked after, then checked (OnTray), again if it fails (TRIES)."""
    return py_trees.decorators.Retry(f"{obj} onto the tray, again if it fails", py_trees.composites.Sequence(
        f"wait for the tray, place {obj}, park, check", memory=True, children=[
            py_trees.composites.Selector(f"{obj} put down", memory=True, children=[
                py_trees.decorators.Inverter(f"{obj} not held?", Held(obj)),  # (put down already: parked, checked again)
                py_trees.composites.Sequence(f"wait for the tray, place {obj}", memory=True, children=[
                    *([WaitForTray("wait for the tray (the G1's)")] if WAIT_FOR_G1 else []), step("place", obj, on_tray, place_above=PLACE_ABOVE, place_yaw="as_held")])]),
            step("park"), OnTray(f"place {obj}: check")]), TRIES)


tasks = py_trees.composites.Sequence("GARMI's steps", memory=True, children=[
    open_drawer(),     # (GARMI opens the drawer)
    take_out("bowl"),  # (and takes the bowl out)
    onto_tray("bowl"),  # (and puts it on the tray the G1 holds)
    close_drawer(),     # (and shuts the drawer)
])
# the recording saved after the last step, and also when a step fails for good (its tries used up: the tree
# then fails, the recording saved first, as SAVE_AS_failed_<time>)
steps = py_trees.composites.Selector("GARMI's steps, the recording saved", memory=True, children=[
    py_trees.composites.Sequence("GARMI's steps, save", memory=True, children=[tasks, save()]),
    py_trees.composites.Sequence("a step failed: save, fail", memory=True, children=[
        save(failed=True), py_trees.behaviours.Failure("a step failed")]),
]) if LIVE and SAVE_AS else tasks
spawn = lobby.Spawn("kitchen, table, tray, bowl, GARMI, G1 and TIAGo", things)
root = py_trees.composites.Sequence("GARMI (CRAM); G1, TIAGo (teleoperated): the bowl onto the tray", memory=True, children=[
    spawn,
    lobby.Cram(restart=True, on_ready=open_viewer),  # (a fresh CRAM kernel: what earlier runs built goes)
    Ready("Ready"),
    lobby.Wait(1.0),  # (the bowl and the tray settled)
    lobby.CramRun("CRAM's world", start_cell, on_result=world_built),
    # (the sync goes on after GARMI's steps are done, until the tree is stopped: the
    # Parallel stays RUNNING, the steps' SUCCESS kept, not ticked again)
    py_trees.composites.Parallel("GARMI's steps, CRAM world sync",
                                 policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=True),
                                 children=[steps, *([LiveSync("CRAM world sync")] if LIVE_SYNC else [])]),
])

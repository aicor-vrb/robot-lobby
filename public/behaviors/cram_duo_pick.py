# CRAM plans, the lobby moves, closed loop, two robots in one CRAM world: the
# SO-ARM101 picks up a cube and puts it down a little way off, the Panda,
# across the table, takes it from there back where it was; round and round.
# Each action as cram_panda_pick.py has it (planned by CRAM from the lobby's
# state, played back here, watched, its outcome checked, tried again), one
# robot's at a time.
#
# CRAM's world (lobby_cram.scene_start) has both robots at their bases, the
# cube and the table, in the lobby's frame: each action is one robot's
# (lobby_cram.scene_act), planned with the other where it is now, and what
# one has put down is where the other picks it up.
import math
import py_trees
from py_trees.common import Status
import lobby

PANDA = "mjcf_assets/robots/aicor/franka_emika_panda/franka_emika_panda.xml"  # (menagerie's, a stiffer hand)
ARM = "mjcf_assets/robots/custom/soarm101/soarm101.xml"  # (menagerie's with a keyframe: its park pose)
CUBE = "mjcf_assets/objects/custom/cube/cube.xml"
TABLE = "mjcf_assets/environments/custom/white_table/white_table.xml"  # (80 x 80 cm)
TOP = 0.725                  # its top (m): the arms and the cube on it
# the Panda at the table's -x side reaching towards +x, the SO-ARM101 at its +x side towards -x (turned
# by pi: its forward is the world's -x, its left the world's -y); the cube and the places are set from
# their bases, so they move along when a base is moved
TABLE2_AT = (-0.8, 0.0)      # a second table, the Panda's, beside the first (at the origin)
PANDA_AT = (-0.6, 0.0)
SO101_AT = (0.38, 0.0)
START = (SO101_AT[0] - 0.25, SO101_AT[1] - 0.2)  # the cube's at first: 20 cm before the SO-ARM101, 15 cm to its left
THINGS = [(TABLE, 0.0, 0.0, 0.0), (TABLE, *TABLE2_AT, 0.0), (PANDA, *PANDA_AT, 0.0, TOP), (ARM, *SO101_AT, math.pi, TOP), (CUBE, *START, 0.0, TOP)]
# where the SO-ARM101 puts the cube's centre (m, in the world): 30 cm straight before it, its TCP turned
# however it gets there (HANDOFF_TCP: lobby_cram.scene_act's tcp, "any": only where the TCP is a goal;
# e.g. ["out", "-side", [0.05, 0.1]]: level, pointing away, only 36 to 40 cm away)
HANDOFF = (SO101_AT[0] - 0.4, SO101_AT[1], TOP + 0.2)
HANDOFF_TCP = "any"
# how the SO-ARM101's TCP picks the cube up (lobby_cram.scene_act's tcp: each tried in turn, the first CRAM plans):
# from above (None) where it gets there so (some 16 to 25 cm before it), else tilted, along its own line out to the
# cube ("out:30": 30 degrees down, steeper where the cube is turned: its jaws closing square to a face, tilted no
# more than 10 degrees), the fixed jaw on its left ("side") or right ("-side"): out to some 33 cm
SO101_PICK_TCP = [None, ["out:30", "-side"], ["out:50", "side"]]
TARGET = (*START, TOP + 0.15)  # where the Panda puts it: back where it started, for the SO-ARM101 to take again
# each arm's: grasp_height (m over the cube's bottom: CRAM's ShapeSortingPiece, see cram_panda_pick.py and
# cram_so101_pick.py), fingers_still (its fingers moving less than this in a tick: still; m, a jaw: rad) and
# tuning (CRAM's PickUpAction's and PlaceAction's parameters, over lobby_cram.ROBOTS': the Panda lifts the cube
# 20 cm, and comes down onto the place from there, over the SO-ARM101 parked beside it)
ARMS = {"panda": {"grasp_height": 0.045, "fingers_still": 0.0003, "tuning": {"retreat_distance": 0.2}},
        "so101": {"grasp_height": 0.03, "fingers_still": 0.003, "tuning": {}}}
NEAR = 0.02                  # m: the cube this near its target while the fingers still hold it: down there already (no slip)
PLACED = 0.04                # m: a place is done with the cube, at rest on the table, this near its target (across the table:
                             # the height left out, a cube let go over the place falls; the next pick starts from where it lies)
ON_TABLE = TOP + 0.025       # m: the cube's centre at rest on the table (its half size 2.5 cm; on any face)
HELD = 0.04                  # m: the cube this near the TCP (between the fingers): held
MOVED = 0.02                 # m: the cube moved this far during a pick, before the fingers close: start again
REST = 0.002                 # m: the cube moving less than this in a tick (0.1 s) is at rest
ARRIVED = 0.008              # rad: the arm's joints this near CRAM's before the gripper moves
WAIT = 2.0                   # s (simulated): at most that long, for the cube's rest or the arm
TICK = 0.1                   # s (simulated): how often the Behavior panel ticks the tree
LAG = 0.05                   # rad: the playback waits whenever the arm is this far behind CRAM's
GRIP = 0.3                   # s (simulated): after the gripper moved, the playback waits at least this long
NET = 0.03                   # s (wall): about how late a server's state arrives here, and a command there (networked)
SETTLE = 10                  # steps after the last for the arm to get there
TRIES = 50                    # picks, and picks-and-places, at most
NOSLIP = 10                  # the noslip post-pass's iterations (a held cube slips less)
CONE = "pyramidal"           # the friction cone
CHECK = False                # each action's outcome checked (a pick held, a place on its target; the cube watched while it plays):
                             # a failed one tried again; off: each action done once CRAM's plan has played (only CRAM failing to plan fails)
LIVE = True                  # CRAM's world shown live in the session's cramera viewer (its address printed); off: CRAM's world starts faster
SYNC = 60                    # a server's world: its states a second (World panel's Sync rate; fresher, the arm's lag judged better)
plan = {}                    # the lobby's names: "panda", "so101", "table", "cube"


def cube():
    b = lobby.body(f'{plan["cube"]}/cube')
    return [b["x"], b["y"], b["z"], *b["quat"]]


def tcp(who):
    return lobby.ik_chains(plan[who])[0]["tip_pose"]["pos"]


def held(who):
    return math.dist(cube()[:3], tcp(who)) < HELD


def joints(who):
    return {j["name"].split("/")[-1]: j["qpos"] for bd in lobby.inspect(plan[who])["bodies"]
            for j in bd.get("joints", []) if isinstance(j.get("qpos"), (int, float))}  # (1-DoF joints)


def all_joints():
    return {who: joints(who) for who in ARMS}


class Ready(py_trees.behaviour.Behaviour):
    """Notes the arms and the cube, sets noslip and the cone (a server's world:
    the sync rate too, for everyone there), and switches the arms' IK off
    (their joints are CRAM's)."""

    def update(self):
        plan["table"], plan["table2"], plan["panda"], plan["so101"], plan["cube"] = spawn.names
        ph = lobby.physics()
        want = dict(noslip_iterations=NOSLIP, cone=CONE, **({"stateHz": SYNC} if lobby.networked() else {}))
        if any(ph.get(k) != v for k, v in want.items()):
            lobby.physics(**want)
        ik = [who for who in ARMS if lobby.controllers(plan[who])["ik"]]
        for who in ik:
            lobby.set_controller(plan[who], "ik", False)
        if ik:
            self.feedback_message = "IK off…"
            return Status.RUNNING
        return Status.SUCCESS


def start_cell():
    """CRAM's world from the lobby's: both arms at their bases, the cube, the tables."""
    tables = [lobby.pose(plan[t]) for t in ("table", "table2")]
    robots = {who: [model, (p := lobby.pose(plan[who]))["x"], p["y"], TOP, p["yaw"]] for who, model in (("panda", PANDA), ("so101", ARM))}
    return lobby.cram_call("scene_start", robots, all_joints(), {"cube": CUBE}, {"cube": cube()},
                           env=[[TABLE, t["x"], t["y"], 0.0, t["yaw"]] for t in tables], live=LIVE)


class Act(py_trees.behaviour.Behaviour):
    """One action of arm `who` ("panda", "so101") by CRAM: planned from the
    lobby's state once the cube is at rest, played back, watched while it
    plays, its outcome checked. params: CRAM's action's own parameters
    (PickUpAction's, PlaceAction's, e.g. lift_linear_velocity=0.05), over
    ARMS' tuning; tcp: a pick's or a place's, how the TCP is turned there
    (lobby_cram.scene_act's)."""

    def __init__(self, who, action, target=None, tcp=None, **params):
        super().__init__(f"{who} {action}")
        self.who, self.action, self.target, self.tcp, self.params = who, action, target, tcp, params

    def initialise(self):
        self.job = self.traj = self.t_out = None
        self.last, self.t_rest = cube(), lobby.time()
        self.feedback_message = "waiting for the cube to rest"

    def fail(self, why):
        self.feedback_message = why
        k = int(getattr(self, "k", 0) or 0)
        print(f"{self.who} {self.action}: {why} (step {k}; the cube at {[round(v, 3) for v in cube()[:3]]}, the TCP at {[round(v, 3) for v in tcp(self.who)]})")
        return Status.FAILURE

    def update(self):
        if self.job is None:  # the cube at rest first: then planned from the lobby's state
            c = cube()
            moving = math.dist(c[:3], self.last[:3]) > REST
            self.last = c
            if moving and lobby.time() - self.t_rest < WAIT:
                return Status.RUNNING
            self.held, self.cube0 = held(self.who), c
            self.job = lobby.cram_run(lobby.cram_call("scene_act", self.who, self.action, all_joints(), {"cube": c}, obj="cube",
                                                      held=self.held, target=self.target and list(self.target),
                                                      grasp_height=ARMS[self.who]["grasp_height"], tuning=ARMS[self.who]["tuning"], params=self.params,
                                                      tcp=self.tcp))
            self.feedback_message = "planning"
            return Status.RUNNING
        if self.traj is None:  # waiting for CRAM's plan
            r = lobby.cram_result(self.job)
            if r is None:
                return Status.RUNNING
            v = r.get("value") if isinstance(r.get("value"), dict) else {}
            if not (r.get("ok") and v.get("ok")):
                return self.fail("CRAM: " + str(v.get("error") or r.get("error")).strip())  # (all of it: the row's tooltip)
            self.traj, self.k, self.t, self.since, self.hold, self.fingers = v, 0.0, lobby.time(), lobby.time(), 0.0, None
            self.prev, self.iv = lobby.time(), TICK
            note = " (CRAM let go of the cube: the lobby's arm does not hold it)" if v.get("released") else ""
            tilt = f', {v["pitch"]} deg down' if v.get("pitch") else ""
            print(f'{self.action}: {len(v["ctrl"])} steps, planned in {v["secs"]} s{tilt}{note}')
        t, now = self.traj, lobby.time()
        ctrl, n = t["ctrl"], len(t["ctrl"])
        k = min(int(self.k), n - 1)
        step, done = ctrl[k], int(self.k) >= n + SETTLE  # (the last step's targets held a while for the arm)
        g = t["gripper"]  # its actuator: index, open, closed (targets)
        gi, finger = g["index"], t["joints"][g["index"]][0]

        def opened(u):  # whether the gripper's target u is more open than closed
            return (u - g["closed"]) / (g["open"] - g["closed"]) > 0.5

        def changes(i):  # whether the gripper moves from step i to the next
            return abs(ctrl[i + 1][gi] - ctrl[i][gi]) > 0.01 * abs(g["open"] - g["closed"])
        # the ticks' interval (s simulated; its recent longest): the ramps last
        # a half more, till the next tick's command is there
        self.iv, self.prev = max(TICK, min(now - self.prev, 1.0), 0.9 * self.iv), now
        ramp, late = 1.5 * self.iv, 0.0
        if lobby.networked():  # how much earlier the arm we see had its commands (s simulated)
            ph = lobby.physics()
            late = ph["speed"] * (1 / ph.get("stateHz", 30) + 2 * NET) if ph.get("speed") else 2 * self.iv
        behind = round(late / t["dt"])  # (steps)

        def send(i):  # the targets of step i, reached by the next tick's command (smoothly: ramped)
            lobby.set_actuators(plan[self.who], dict(zip(t["actuators"], ctrl[i])), ramp=ramp)

        def off(u):  # how far the arm is from step u's joint targets (rad; not the gripper's)
            return max(abs(q[j] - v / s) for i, ((j, s), v) in enumerate(zip(t["joints"], u)) if i != gi and j in q)
        # the next step: once the time for it has come and the arm is not far
        # behind; where the gripper changes, once the arm has got where CRAM has it
        gate = 0 < k < n - 1 and changes(k)
        if now - self.since < WAIT:
            q = joints(self.who)
            # (where the gripper changes, at CRAM's step itself: it waits there anyway)
            gap = off(step) if gate else min(off(ctrl[i]) for i in range(max(0, k - behind), k + 1))
            if gap > (ARRIVED if gate else LAG):
                send(k)
                self.t = now
                self.feedback_message = f"step {k} of {n}: the arm {gap:.3f} rad from CRAM's"
                return Status.RUNNING
        if self.fingers is not None:  # the gripper moved: on once its fingers stopped
            f = joints(self.who)[finger]
            moving, self.fingers = abs(f - self.fingers) > ARMS[self.who]["fingers_still"], f
            if (moving or now - self.hold < GRIP) and now - self.hold < WAIT:
                send(k)
                self.t = now
                self.feedback_message = f"step {k} of {n}: the fingers"
                return Status.RUNNING
            self.fingers = None
        self.k += (now - self.t) / t["dt"]
        self.t = now
        if int(self.k) != k:
            self.since = now
            if gate:
                self.hold, self.fingers = now, joints(self.who)[finger]
        # one tick ahead, but not past the next change of the gripper (waited for there)
        i, last = min(k + 1, n - 1) if gate else k, min(int(self.k) + round(ramp / t["dt"]), n - 1)
        while i < last and not changes(i):
            i += 1
        send(i)
        # watching it
        if CHECK and self.action == "pick" and opened(step[gi]) and math.dist(cube()[:3], self.cube0[:3]) > MOVED:
            return self.fail("the cube moved before the grasp")  # (fingers still open)
        if (CHECK and self.held and self.action == "place" and not opened(step[gi]) and not held(self.who)
                and math.dist(cube()[:3], self.target) > NEAR):  # (before the release; down on the target already: as good)
            return self.fail("the cube slipped out of the fingers")
        if not done:
            self.feedback_message = f"step {min(k + 1, n)} of {n}"
            return Status.RUNNING
        # its outcome
        if self.action == "pick":
            c, p, q = cube(), tcp(self.who), joints(self.who)
            print(f"pick: the cube {[round(a - b, 3) for a, b in zip(c[:3], p)]} from the TCP, tilted "
                  f"{math.degrees(math.acos(min(1, 1 - 2 * (c[4] ** 2 + c[5] ** 2)))):.0f} deg, {finger} {q.get(finger, 0):.3f}")
            if CHECK and not held(self.who):
                return self.fail("the grasp missed")
        if CHECK and self.action == "place":  # once the cube is at rest (let go over the place, it falls)
            c = cube()
            if self.t_out is None:
                self.t_out, self.last = now, c
                self.feedback_message = "waiting for the cube to rest"
                return Status.RUNNING
            moving = math.dist(c[:3], self.last[:3]) > REST
            self.last = c
            if moving and now - self.t_out < WAIT:
                return Status.RUNNING
            off = math.dist(c[:2], self.target[:2])
            if held(self.who):
                return self.fail("the cube still in the fingers")
            if abs(c[2] - ON_TABLE) > 0.01:
                return self.fail(f"the cube not on the table (its centre at {c[2]:.3f} m)")
            if off > PLACED:
                return self.fail(f"the cube {off * 100:.1f} cm from the target")
            print(f"place: the cube {off * 100:.1f} cm from the target")
        self.feedback_message = "done"
        return Status.SUCCESS




def transport(who, target, pick=None, place=None):
    """`who` picks the cube up (again if it fails, parked first) and puts it at
    `target` (all of it again if that fails), then parks. pick, place: Act's
    parameters for this one ({name: value}: CRAM's PickUpAction's and
    PlaceAction's, a place's tcp)."""
    pick_params, place_params = pick or {}, place or {}
    pick = py_trees.composites.Sequence(f"{who}: park, pick", memory=True, children=[Act(who, "park"), Act(who, "pick", **pick_params)])
    return py_trees.composites.Sequence(f"{who} to {target[:2]}", memory=True, children=[
        py_trees.decorators.Retry(f"{who}: pick and place", py_trees.composites.Sequence(f"{who}: transport", memory=True, children=[
            py_trees.decorators.Retry(f"{who}: pick, again if it fails", pick, TRIES),
            Act(who, "place", target, **place_params),
        ]), TRIES),
        Act(who, "park"),
    ])


spawn = lobby.Spawn("Panda, SO-ARM101 and cube", THINGS)
root = py_trees.composites.Sequence("Hand over by CRAM", memory=True, children=[
    spawn,
    lobby.Cram(restart=True),  # (a fresh CRAM kernel: what earlier runs built goes)
    Ready("Ready"),
    lobby.CramRun("CRAM's world", start_cell),
    Act("panda", "park"),
    # round and round, till a transport fails all its tries (or the tree is stopped)
    py_trees.decorators.Repeat("for ever", py_trees.composites.Sequence("round", memory=True, children=[
        transport("so101", HANDOFF, pick={"tcp": SO101_PICK_TCP}, place={"tcp": HANDOFF_TCP}),
        transport("panda", TARGET),
    ]), num_success=-1),
])

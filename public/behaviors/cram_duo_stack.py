# CRAM plans, the lobby moves, closed loop, two robots in one CRAM world, and a
# person with a third: the Panda and the SO-ARM101, at either end of one table,
# and TIAGo at its side (not controlled here: teleoperated, e.g. in VR), stack
# cubes into a tower between them, taking turns: the Panda puts down the first,
# then the tree waits for a cube on it (TIAGo's: any cube at rest on top of the
# first), then the SO-ARM101 puts the third on top (the cube left nearest it:
# planned at once, whether it can reach it or not), then the Panda puts the fourth
# (TIAGo takes whichever cubes it likes: each arm one of those left, the Panda its
# own if TIAGo left it, else the nearest). Each of the arms' actions
# as cram_duo_pick.py has it (planned by CRAM from the lobby's state, played
# back here, watched, its outcome checked, tried again), one robot's at a time.
#
# CRAM's world (lobby_cram.scene_start) has the Panda, the SO-ARM101, the cubes
# and the tables, in the lobby's frame, and TIAGo, which CRAM does not control:
# its base and joints where the lobby has them as each action is planned (not
# while it plays: TIAGo moved meanwhile, CRAM does not know). CRAM's collision
# avoidance on (AVOID): the arms' links keep clear of the rest, TIAGo too (not
# the gripper and what it holds while it picks and places: CRAM's own allowance);
# it steers round what is near, it finds no way round what stands in the way (the
# plan fails). Each place goes on top of the tower's top cube as the lobby has it
# now (not where it was meant to go): a cube put down a little off carries the
# tower's next one along.
import math
import py_trees
from py_trees.common import Status
import lobby

PANDA = "mjcf_assets/robots/aicor/franka_emika_panda/franka_emika_panda.xml"  # (menagerie's, a stiffer hand)
ARM = "mjcf_assets/robots/custom/soarm101/soarm101.xml"  # (menagerie's with a keyframe: its park pose)
TIAGO = "mjcf_assets/robots/aicor/tiago/tiago.xml"  # (its base planar: on the floor, driven as it is teleoperated)
CUBE = "mjcf_assets/objects/custom/cube/cube.xml"
TABLE = "mjcf_assets/environments/custom/white_table/white_table.xml"  # (80 x 80 cm)
TOP = 0.725                  # its top (m): the arms and the cubes on it
SIZE = 0.05                  # the cubes' size (m)
# the Panda at the table's -x side reaching towards +x, the SO-ARM101 at its +x side towards -x (turned by
# pi: its forward is the world's -x, its left the world's -y)
TABLE2_AT = (-0.8, 0.0)      # a second table, the Panda's, beside the first (at the origin; each 80 cm across: edge to edge)
PANDA_AT = (-0.5, 0.0)
SO101_AT = (0.38, 0.0)
TOWER = (SO101_AT[0] - 0.35, 0.0)  # where the tower stands: 35 cm before the SO-ARM101, 53 cm before the Panda
TIAGO_AT = (TOWER[0], 1, -math.pi / 2)  # on the floor at the table's +y side, facing it, some 33 cm back from its edge (x, y, yaw; its base some 27 cm round)
# the cubes, in the tower's order (bottom first): who puts it on the tower ("tiago": the person teleoperating it), where
# it lies at first, and its yaw
# (rad). The SO-ARM101's jaws close on a cube level only with a face of it towards the arm (towards its pan's axis,
# 3.9 cm before its base): on one turned otherwise, tilted (it turns in them, some 10 degrees, and is put down so)


# all of them out of the SO-ARM101's reach (over 40 cm from its pan's axis: it picks out to some 33 cm), within the
# Panda's; TIAGo's at the table's +y edge, before TIAGo (TIAGo takes whichever it likes: each arm one of those left,
# Choose); the SO-ARM101 the one left nearest it (TIAGo may bring it one: CRAM's plan fails out of its reach)
CUBES = [("panda", (-0.12, -0.2), 0.0),
         ("tiago", (TOWER[0] - 0.05, 0.32), 0.0),
         ("so101", (TOWER[0] - 0.17, 0.32), 0.0),
         ("panda", (TOWER[0] - 0.15, 0.2), 0.0),
         (None, (TOWER[0] - 0.29, 0.32), 0.0)]  # (left on the table)
STACK = 4                    # how many of them go on the tower, in CUBES' order of turns (the rest lie on the table)
THINGS = [(TABLE, 0.0, 0.0, 0.0), (TABLE, *TABLE2_AT, 0.0), (PANDA, *PANDA_AT, 0.0, TOP), (ARM, *SO101_AT, math.pi, TOP), (TIAGO, *TIAGO_AT, 0.0),
          *[(CUBE, x, y, yaw, TOP) for _, (x, y), yaw in CUBES]]
DROP = 0.008                 # m: a place puts the cube's bottom this far over the top of the one below (it is let go there)
# each arm's: grasp_height (m over the cube's bottom), fingers_still (its fingers moving less than this in a tick:
# still; m, a jaw: rad), tuning (CRAM's PickUpAction's and PlaceAction's parameters, over lobby_cram.ROBOTS'),
# pick_tcp and place_tcp (lobby_cram.scene_act's tcp, each tried in turn: as cram_duo_pick.py's). The SO-ARM101's
# place "level": the cube let go flat on the one below (else "any": however the arm gets there, the cube perhaps
# tipped). With 5 joints its jaws stay level, so it holds the cube level only pitched as at the pick: picked from
# above, only from above again, which it cannot reach the tower from; so it picks tilted (its jaws no more than 10
# degrees out of level: more, and they push the cube over rather than grip it). pick_params, place_params: a pick's
# and a place's own (CRAM's PickUpAction's, PlaceAction's): the SO-ARM101 lifts the cube 12 cm (over the tower's
# top before it gets there), and comes down onto the tower from 1 cm over its place (pitched as steeply as it picks,
# from higher up its wrist is past its limit: with the tower 34 cm from its pan's axis, at 3 cm from the 4th cube's)
ARMS = {"panda": {"grasp_height": 0.045, "fingers_still": 0.0003, "tuning": {"retreat_distance": 0.15},
                  "pick_tcp": None, "place_tcp": None, "pick_params": {}, "place_params": {}},
        "so101": {"grasp_height": 0.03, "fingers_still": 0.003, "tuning": {},
                  "pick_tcp": [["out:50", "-side"], ["out:50", "side"], ["out:30", "-side"], None],
                  "place_tcp": ["level", "any"], "pick_params": {"retreat_distance": 0.12}, "place_params": {"retreat_distance": 0.01}}}
NEAR = 0.02                  # m: the cube this near its target while the fingers still hold it: down there already (no slip)
STACKED = 0.02               # m: a place is done with the cube, at rest, this near the top of the one below (across)
LEVEL = 0.01                 # m: and its centre this near its height there (on it, not beside it, not tipped)
HELD = 0.04                  # m: the cube this near the TCP (between the fingers): held
MOVED = 0.02                 # m: the cube moved this far during a pick, before the fingers close: start again
REST = 0.002                 # m: the cube moving less than this in a tick (0.1 s) is at rest
STILL = 1.0                  # s (simulated): a cube TIAGo has put on the tower at rest this long: put down (let go)
ARRIVED = 0.008              # rad: the arm's joints this near CRAM's before the gripper moves
WAIT = 2.0                   # s (simulated): at most that long, for the cubes' rest or the arm
TICK = 0.1                   # s (simulated): how often the Behavior panel ticks the tree
LAG = 0.05                   # rad: the playback waits whenever the arm is this far behind CRAM's
GRIP = 0.3                   # s (simulated): after the gripper moved, the playback waits at least this long
NET = 0.03                   # s (wall): about how late a server's state arrives here, and a command there (networked)
SETTLE = 10                  # steps after the last for the arm to get there
TRIES = 100                  # picks, and picks-and-places, at most
NOSLIP = 10                  # the noslip post-pass's iterations (a held cube slips less)
TIMESTEP = 0.002             # s: the physics' step (a new one rebuilds the world)
CONE = "pyramidal"           # the friction cone
CHECK = True                 # each action's outcome checked (a pick held, a place on the tower; the cube watched while it plays):
                             # a failed one tried again; off: each action done once CRAM's plan has played
AVOID = 0.03                 # m: CRAM's collision avoidance, the distance the arms' links keep (None: off)
LIVE = True                  # CRAM's world shown live in the session's cramera viewer (its address printed); off: CRAM's world starts faster
SYNC = 60                    # a server's world: its states a second (World panel's Sync rate)
plan = {}                    # the lobby's names: "panda", "so101", "tiago", "table", "table2", "cubes" (CRAM's names "c1".. for them);
                             # "tower": the cubes on the tower, bottom first (CRAM's names); "chosen": each level's cube (Choose)
NAMES = [f"c{i + 1}" for i in range(len(CUBES))]  # the cubes in CRAM's world, bottom first


def cube(o):
    b = lobby.body(f'{plan["cubes"][o]}/cube')
    return [b["x"], b["y"], b["z"], *b["quat"]]


def cubes():
    return {o: cube(o) for o in NAMES}


def tcp(who):
    return lobby.ik_chains(plan[who])[0]["tip_pose"]["pos"]


def held(who, o):
    return math.dist(cube(o)[:3], tcp(who)) < HELD


def joints(who):
    return {j["name"].split("/")[-1]: j["qpos"] for bd in lobby.inspect(plan[who])["bodies"]
            for j in bd.get("joints", []) if isinstance(j.get("qpos"), (int, float))}  # (1-DoF joints)


def all_joints():
    return {who: joints(who) for who in (*ARMS, "tiago")}  # (TIAGo's: its base's too, CRAM's world following it)


def on_top():
    """Where the tower's next cube's centre goes (m, in the world): on the table at
    TOWER for the first, else on the tower's top cube as the lobby has it now."""
    if not plan["tower"]:
        return (*TOWER, TOP + SIZE / 2 + DROP)
    x, y, z = cube(plan["tower"][-1])[:3]
    return (x, y, z + SIZE + DROP)


def on_the_tower(c, below=None):
    """How far cube pose `c` is from standing on the tower's top cube (or on `below`):
    (across, up) in m."""
    x, y, z = cube(below or plan["tower"][-1])[:3]
    return math.dist(c[:2], (x, y)), c[2] - (z + SIZE)


class Ready(py_trees.behaviour.Behaviour):
    """Notes the arms, TIAGo and the cubes, sets noslip, the cone and the timestep (a
    server's world: the sync rate too, for everyone there), and switches the arms' IK
    off (their joints are CRAM's; TIAGo's controllers left as they are)."""

    def update(self):
        plan["table"], plan["table2"], plan["panda"], plan["so101"], plan["tiago"], *names = spawn.names
        plan["cubes"], plan["tower"] = dict(zip(NAMES, names)), []
        ph = lobby.physics()
        want = dict(noslip_iterations=NOSLIP, cone=CONE, timestep=TIMESTEP, **({"stateHz": SYNC} if lobby.networked() else {}))
        if any(ph.get(k) != v if isinstance(v, str) else abs((ph.get(k) or 0) - v) > 1e-9 for k, v in want.items()):
            lobby.physics(**want)
            self.feedback_message = "physics…"
            return Status.RUNNING  # (a new timestep rebuilds the world: looked at again next tick)
        ik = [who for who in ARMS if lobby.controllers(plan[who])["ik"]]
        for who in ik:
            lobby.set_controller(plan[who], "ik", False)
        if ik:
            self.feedback_message = "IK off…"
            return Status.RUNNING
        return Status.SUCCESS


def start_cell():
    """CRAM's world from the lobby's: both arms at their bases, the cubes, the tables,
    TIAGo at its spawn pose (TIAGO_AT: its base's joints from there)."""
    tables = [lobby.pose(plan[t]) for t in ("table", "table2")]
    robots = {who: [model, (p := lobby.pose(plan[who]))["x"], p["y"], TOP, p["yaw"]] for who, model in (("panda", PANDA), ("so101", ARM))}
    return lobby.cram_call("scene_start", robots, all_joints(), {o: CUBE for o in NAMES}, cubes(),
                           env=[[TABLE, t["x"], t["y"], 0.0, t["yaw"]] for t in tables], live=LIVE,
                           passive={"tiago": [TIAGO, TIAGO_AT[0], TIAGO_AT[1], 0.0, TIAGO_AT[2]]}, avoid=AVOID)


class Act(py_trees.behaviour.Behaviour):
    """One action of arm `who` ("panda", "so101") by CRAM, as cram_duo_pick.py's:
    planned from the lobby's state once the cubes are at rest, played back,
    watched while it plays, its outcome checked. obj: the cube picked or placed
    (CRAM's name); target: a place's (x, y, z), or a function returning it (called
    as the action starts); a place is checked as one on the tower (its cube at
    rest that near the target, the cubes below still under it)."""

    def __init__(self, who, action, obj=None, target=None, label=None):
        super().__init__(f"{who} {action}{' ' + (label or obj) if obj else ''}")
        self.who, self.action, self.obj_of, self.target_of = who, action, obj, target
        A = ARMS[who]
        self.tcp = A["pick_tcp"] if action == "pick" else A["place_tcp"] if action == "place" else None

    def initialise(self):
        self.obj = self.obj_of() if callable(self.obj_of) else self.obj_of  # (a function: the cube Choose chose)
        self.job = self.traj = self.t_out = None
        self.target = self.target_of() if callable(self.target_of) else self.target_of
        self.last, self.t_rest = cubes(), lobby.time()
        self.feedback_message = "waiting for the cubes to rest"

    def fail(self, why):
        self.feedback_message = why
        k = int(getattr(self, "k", 0) or 0)
        at = {o: [round(v, 3) for v in c[:3]] for o, c in cubes().items()}
        print(f"{self.name}: {why} (step {k}; the cubes at {at}, the TCP at {[round(v, 3) for v in tcp(self.who)]})")
        return Status.FAILURE

    def resting(self):
        """Whether the cubes moved less than REST since the last tick (or WAIT has passed)."""
        c = cubes()
        moving = any(math.dist(c[o][:3], self.last[o][:3]) > REST for o in c)
        self.last = c
        return not moving

    def update(self):
        o = self.obj
        if self.job is None:  # the cubes at rest first: then planned from the lobby's state
            if not self.resting() and lobby.time() - self.t_rest < WAIT:
                return Status.RUNNING
            self.held = bool(o) and held(self.who, o)
            self.cube0 = o and cube(o)
            if self.action == "place":
                self.target = self.target_of() if callable(self.target_of) else self.target_of  # (the tower as it is now)
            A = ARMS[self.who]
            self.job = lobby.cram_run(lobby.cram_call("scene_act", self.who, self.action, all_joints(), cubes(), obj=o,
                                                      held=self.held if o else None, target=self.target and list(self.target),
                                                      grasp_height=A["grasp_height"], tuning=A["tuning"], tcp=self.tcp,
                                                      params=A.get(f"{self.action}_params")))
            self.feedback_message = "planning"
            return Status.RUNNING
        if self.traj is None:  # waiting for CRAM's plan
            r = lobby.cram_result(self.job)
            if r is None:
                return Status.RUNNING
            v = r.get("value") if isinstance(r.get("value"), dict) else {}
            if not (r.get("ok") and v.get("ok")):
                return self.fail("CRAM: " + str(v.get("error") or r.get("error")).strip())
            self.traj, self.k, self.t, self.since, self.hold, self.fingers = v, 0.0, lobby.time(), lobby.time(), 0.0, None
            self.prev, self.iv = lobby.time(), TICK
            note = " (CRAM let go of the cube: the lobby's arm does not hold it)" if v.get("released") else ""
            tilt = f', {v["pitch"]} deg down' if v.get("pitch") else ""
            how = f', tcp {v["tcp"]}' if self.action == "place" and v.get("tcp") else ""
            print(f'{self.name}: {len(v["ctrl"])} steps, planned in {v["secs"]} s{tilt}{how}{note}')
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
        # the ticks' interval (s simulated; its recent longest): the ramps last a half more
        self.iv, self.prev = max(TICK, min(now - self.prev, 1.0), 0.9 * self.iv), now
        ramp, late = 1.5 * self.iv, 0.0
        if lobby.networked():  # how much earlier the arm we see had its commands (s simulated)
            ph = lobby.physics()
            late = ph["speed"] * (1 / ph.get("stateHz", 30) + 2 * NET) if ph.get("speed") else 2 * self.iv
        behind = round(late / t["dt"])  # (steps)

        def send(i):  # the targets of step i, reached by the next tick's command (ramped)
            lobby.set_actuators(plan[self.who], dict(zip(t["actuators"], ctrl[i])), ramp=ramp)

        def off(u):  # how far the arm is from step u's joint targets (rad; not the gripper's)
            return max(abs(q[j] - v / s) for i, ((j, s), v) in enumerate(zip(t["joints"], u)) if i != gi and j in q)
        # the next step: once the time for it has come and the arm is not far behind; where the
        # gripper changes, once the arm has got where CRAM has it
        gate = 0 < k < n - 1 and changes(k)
        if now - self.since < WAIT:
            q = joints(self.who)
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
        if CHECK and self.action == "pick" and opened(step[gi]) and math.dist(cube(o)[:3], self.cube0[:3]) > MOVED:
            return self.fail("the cube moved before the grasp")  # (fingers still open)
        if (CHECK and self.held and self.action == "place" and not opened(step[gi]) and not held(self.who, o)
                and math.dist(cube(o)[:3], self.target) > NEAR):  # (before the release; down on the target already: as good)
            return self.fail("the cube slipped out of the fingers")
        if not done:
            self.feedback_message = f"step {min(k + 1, n)} of {n}"
            return Status.RUNNING
        # its outcome
        if self.action == "pick":
            c, p, q = cube(o), tcp(self.who), joints(self.who)
            print(f"{self.name}: the cube {[round(a - b, 3) for a, b in zip(c[:3], p)]} from the TCP, tilted "
                  f"{math.degrees(math.acos(min(1, 1 - 2 * (c[4] ** 2 + c[5] ** 2)))):.0f} deg, {finger} {q.get(finger, 0):.3f}")
            if CHECK and not held(self.who, o):
                return self.fail("the grasp missed")
        if self.action == "place":  # once the cubes are at rest (let go over the tower, it falls)
            if self.t_out is None:
                self.t_out, self.last = now, cubes()
                self.feedback_message = "waiting for the cubes to rest"
                return Status.RUNNING
            if not self.resting() and now - self.t_out < WAIT:
                return Status.RUNNING
            c = cube(o)
            across, up = math.dist(c[:2], self.target[:2]), c[2] - (self.target[2] - DROP)
            level = len(plan["tower"])
            print(f"{self.name}: the cube {across * 100:.1f} cm across, {up * 100:+.1f} cm up from the tower's top "
                  f"(level {level + 1}), tilted {math.degrees(math.acos(min(1, 1 - 2 * (c[4] ** 2 + c[5] ** 2)))):.0f} deg")
            if CHECK:
                if held(self.who, o):
                    return self.fail("the cube still in the fingers")
                if across > STACKED or abs(up) > LEVEL:
                    return self.fail(f"the cube not on the tower ({across * 100:.1f} cm across, {up * 100:+.1f} cm up)")
                for j, name in enumerate(plan["tower"]):  # (the cubes below still standing, one on the other)
                    b = cube(name)
                    if abs(b[2] - (TOP + SIZE / 2 + j * SIZE)) > LEVEL or math.dist(b[:2], c[:2]) > STACKED * (level - j + 1):
                        return self.fail(f"the tower fell ({name} at {[round(v, 3) for v in b[:3]]})")
            plan["tower"].append(o)
        self.feedback_message = "done"
        return Status.SUCCESS


class WaitForCube(py_trees.behaviour.Behaviour):
    """Waits, as long as it takes, for someone (TIAGo, teleoperated) to put a cube
    on the tower: any cube not in it, at rest for STILL s on top of its top cube
    (STACKED across, LEVEL up). It joins the tower; what goes on next goes on it."""

    def initialise(self):
        self.last, self.since = cubes(), {}
        self.feedback_message = f"waiting for a cube on {plan['tower'][-1] if plan['tower'] else 'the table'} (TIAGo's)"

    def update(self):
        now, c = lobby.time(), cubes()
        for o in NAMES:
            if o in plan["tower"]:
                continue
            across, up = on_the_tower(c[o]) if plan["tower"] else (math.dist(c[o][:2], TOWER), c[o][2] - (TOP + SIZE / 2))
            on = across < STACKED and abs(up) < LEVEL
            if not on or math.dist(c[o][:3], self.last[o][:3]) > REST:
                self.since.pop(o, None)  # (not there, or still moving: in the hand)
            elif now - self.since.setdefault(o, now) >= STILL:
                print(f"{o} on the tower (level {len(plan['tower']) + 1}): {across * 100:.1f} cm across, {up * 100:+.1f} cm up")
                plan["tower"].append(o)
                self.feedback_message = f"{o} on the tower"
                return Status.SUCCESS
        self.last = c
        return Status.RUNNING


class Choose(py_trees.behaviour.Behaviour):
    """Chooses the cube for the tower's i-th place (plan["chosen"][i]): with `own`,
    its own (CUBES' i-th) if it is still on the table, not in the tower (TIAGo,
    teleoperated, takes whichever cubes it likes); else the one left nearest arm
    `who`'s base. None left: FAILURE."""

    def __init__(self, who, i, own=True):
        super().__init__(f"{who}: choose a cube left")
        self.who, self.i, self.own = who, i, own

    def update(self):
        c = cubes()
        left = [o for o in NAMES if o not in plan["tower"] and abs(c[o][2] - (TOP + SIZE / 2)) < LEVEL]  # (on the table)
        if not left:
            self.feedback_message = "no cube left on the table"
            return Status.FAILURE
        base = lobby.pose(plan[self.who])
        o = NAMES[self.i] if self.own and NAMES[self.i] in left else min(left, key=lambda o: math.dist(c[o][:2], (base["x"], base["y"])))
        plan.setdefault("chosen", {})[self.i] = o
        self.feedback_message = o
        print(f"{self.who}: {o} for the tower's level {self.i + 1}")
        return Status.SUCCESS


def stack(i):
    """The i-th cube put on the tower by its arm: chosen (Choose: what TIAGo left),
    picked up (again if it fails, parked first), put on top of the tower (all of it
    again if that fails), the arm parked; TIAGo's: waited for (WaitForCube)."""
    who = CUBES[i][0]
    if who == "tiago":
        return WaitForCube(f"TIAGo puts a cube on the tower (teleoperated)")
    o, what = (lambda: plan["chosen"][i]), f"level {i + 1}'s cube"
    pick = py_trees.composites.Sequence(f"{who}: park, pick", memory=True, children=[Act(who, "park"), Act(who, "pick", o, label=what)])
    return py_trees.composites.Sequence(f"{who} stacks level {i + 1}", memory=True, children=[
        Choose(who, i, own=who != "so101"),
        py_trees.decorators.Retry(f"{who}: pick and place", py_trees.composites.Sequence(f"{who}: onto the tower", memory=True, children=[
            py_trees.decorators.Retry(f"{who}: pick, again if it fails", pick, TRIES),
            Act(who, "place", o, on_top, label=what),
        ]), TRIES),
        Act(who, "park"),
    ])


spawn = lobby.Spawn("Panda, SO-ARM101, TIAGo and the cubes", THINGS)
root = py_trees.composites.Sequence(f"Stack {STACK} cubes by CRAM and TIAGo", memory=True, children=[
    spawn,
    lobby.Cram(restart=True),  # (a fresh CRAM kernel: what earlier runs built goes)
    Ready("Ready"),
    lobby.CramRun("CRAM's world", start_cell),
    Act("panda", "park"),
    Act("so101", "park"),
    *[stack(i) for i in range(STACK)],
])

# CRAM ticks, the lobby's physics steps, in lockstep: the Panda picks up a cube and
# puts it down elsewhere, as cram_panda_pick.py has it, but each action run the way
# coraplex's PhysicallySimulatedPlanExecutor runs a plan against MuJoCo (its montessori
# demo's mujoco_demo.py), with the lobby's physics as the MuJoCo. One tick of CRAM's
# controller (HZ a second of simulated time, in the CRAM kernel: lobby_cram.step_tick),
# its command the Panda's actuators' targets, one control period of the lobby's physics
# (held there till the next command: lobby.cram_step), the cube's pose back to CRAM,
# the next tick. The loop is closed every tick: nothing is put into CRAM's gripper,
# the cube is where the lobby's physics has it (a grasp that misses drops it; CRAM's
# goals follow it where it goes); the arm's joints are where CRAM commands them, its
# servos get them there (as coraplex's MuJoCo has it).
#
# Slower than real time: each tick waits for a round trip to the kernel (some 50 ms,
# the simulation at some 0.2x). Local physics only (not a server's world).
#
# After each action the tree waits for the arm to stop, then checks the outcome: the
# cube held after a pick, on the target after a place. A failed pick is tried again
# (parked first), a failed place starts again from the pick.
import math
import py_trees
from py_trees.common import Status
import lobby

PANDA = "mjcf_assets/robots/aicor/franka_emika_panda/franka_emika_panda.xml"  # (menagerie's, a stiffer hand)
CUBE = "mjcf_assets/objects/custom/cube/cube.xml"
TABLE = "mjcf_assets/environments/custom/white_table/white_table.xml"  # (80 x 80 cm)
TOP = 0.725                  # its top (m): the arm and the cube on it
ARM_AT = (-0.25, 0.0)        # the arm's base on the table (the table at the origin), reaching towards +x
THINGS = [(TABLE, 0.0, 0.0, 0.0), (PANDA, *ARM_AT, 0.0, TOP), (CUBE, ARM_AT[0] + 0.5, ARM_AT[1] + 0.0, 0.0, TOP)]
TARGET = (ARM_AT[0] + 0.45, ARM_AT[1] + 0.2, TOP + 0.025)  # where the cube's centre goes (m, in the world)
GRASP_HEIGHT = 0.045         # m over the cube's bottom (as cram_panda_pick.py's)
HZ = 100                     # CRAM's control rate (ticks a second of simulated time; coraplex's physics default)
NEAR = 0.02                  # m: a place is done with the cube this near TARGET
HELD = 0.04                  # m: the cube this near the TCP (between the fingers): held
REST = 0.002                 # m: the cube moving less than this in a tick (0.1 s) is at rest
STILL = 0.002                # rad: the arm's joints moving less than this in a tick (0.1 s): it stopped
WAIT = 2.0                   # s (simulated): at most that long, for the cube's rest or the arm's
TRIES = 3                    # picks, and picks-and-places, at most
NOSLIP = 10                  # the noslip post-pass's iterations (a held cube slips less)
CONE = "pyramidal"           # the friction cone
LIVE = True                  # CRAM's world shown live in the session's cramera viewer (its address printed); off: CRAM's world starts faster
plan = {}                    # the arm's and the cube's names


def cube():
    b = lobby.body(f'{plan["cube"]}/cube')
    return [b["x"], b["y"], b["z"], *b["quat"]]


def tcp():
    return lobby.ik_chains(plan["arm"])[0]["tip_pose"]["pos"]


def held():
    return math.dist(cube()[:3], tcp()) < HELD


def joints():
    return {j["name"].split("/")[-1]: j["qpos"] for bd in lobby.inspect(plan["arm"])["bodies"]
            for j in bd.get("joints", []) if isinstance(j.get("qpos"), (int, float))}  # (1-DoF joints)


class Ready(py_trees.behaviour.Behaviour):
    """Notes the Panda and the cube, sets noslip and the cone, and switches the
    Panda's IK off (its joints are CRAM's). A server's world: FAILURE (the lockstep
    needs the physics here)."""

    def update(self):
        if lobby.networked():
            self.feedback_message = "a server's world: lockstep needs the physics here"
            return Status.FAILURE
        plan["table"], plan["arm"], plan["cube"] = spawn.names
        ph = lobby.physics()
        want = dict(noslip_iterations=NOSLIP, cone=CONE)
        if any(ph.get(k) != v for k, v in want.items()):
            lobby.physics(**want)
        if lobby.controllers(plan["arm"])["ik"]:
            lobby.set_controller(plan["arm"], "ik", False)
            self.feedback_message = "IK off…"
            return Status.RUNNING
        return Status.SUCCESS


def start_cell():
    """CRAM's world from the lobby's: the Panda at its base, the cube, the table."""
    p, t = lobby.pose(plan["arm"]), lobby.pose(plan["table"])
    return lobby.cram_call("start", PANDA, [p["x"], p["y"], TOP, p["yaw"]], joints(), CUBE, cube(), grasp_height=GRASP_HEIGHT,
                           env=[[TABLE, t["x"], t["y"], 0.0, t["yaw"]]], live=LIVE)


class Step(py_trees.behaviour.Behaviour):
    """One action by CRAM, in lockstep with the physics: set up from the lobby's state
    once the cube is at rest, ticked till CRAM's plan is over, the arm let come to a
    stop, its outcome checked."""

    def __init__(self, action, target=None):
        super().__init__(action)
        self.action, self.target = action, target

    def initialise(self):
        self.job = self.step = None
        self.last, self.t_rest = cube(), lobby.time()
        self.feedback_message = "waiting for the cube to rest"

    def terminate(self, new_status):
        if self.step is not None and new_status == Status.INVALID:
            lobby.cram_step_stop(self.step)
        self.step = None

    def fail(self, why):
        self.feedback_message = why
        print(f"{self.action}: {why} (the cube at {[round(v, 3) for v in cube()[:3]]}, the TCP at {[round(v, 3) for v in tcp()]})")
        return Status.FAILURE

    def update(self):
        if self.job is None:  # the cube at rest first: then set up from the lobby's state
            c = cube()
            moving = math.dist(c[:3], self.last[:3]) > REST
            self.last = c
            if moving and lobby.time() - self.t_rest < WAIT:
                return Status.RUNNING
            self.job = lobby.cram_run(lobby.cram_call("step_start", self.action, joints(), c,
                                                      target=self.target and list(self.target), hz=HZ))
            self.feedback_message = "setting up"
            return Status.RUNNING
        if self.step is None:  # CRAM's action compiled: then ticked
            r = lobby.cram_result(self.job)
            if r is None:
                return Status.RUNNING
            v = r.get("value") if isinstance(r.get("value"), dict) else {}
            if not (r.get("ok") and v.get("ok")):
                return self.fail("CRAM: " + str(v.get("error") or r.get("error")).strip())
            self.step, self.q, self.t_stop = lobby.cram_step(plan["arm"], v, f'{plan["cube"]}/cube'), None, None
            self.feedback_message = "ticking"
            return Status.RUNNING
        s = lobby.cram_step_state(self.step)
        if s["phase"] == "running":
            rate = s["sim"] / s["wall"] if s["wall"] else 0
            self.feedback_message = f'tick {s["ticks"]} ({s["sim"]:.1f} s simulated, {rate:.2f}x real time)'
            return Status.RUNNING
        if s["phase"] != "done":
            return self.fail(f'the lockstep stopped: {s["error"]}')
        if self.t_stop is None:
            print(f'{self.action}: {s["ticks"]} ticks, {s["sim"]:.1f} s simulated in {s["wall"]:.1f} s'
                  + (f' (CRAM: {s["failure"]})' if s["failure"] else ''))
            if s["failure"]:
                return self.fail(f'CRAM: {s["failure"]}')
            self.t_stop = lobby.time()
        q = joints()  # the arm let come to a stop (CRAM's last command its targets)
        moving = self.q is None or max(abs(q[k] - self.q.get(k, q[k])) for k in q) > STILL
        self.q = q
        if moving and lobby.time() - self.t_stop < WAIT:
            self.feedback_message = "the arm coming to a stop"
            return Status.RUNNING
        if self.action == "pick" and not held():
            return self.fail("the grasp missed")
        if self.action == "place":
            off = math.dist(cube()[:3], self.target)
            if held() or off > NEAR:
                return self.fail(f"the cube {off * 100:.1f} cm from the target")
            print(f"place: the cube {off * 100:.1f} cm from the target")
        self.feedback_message = "done"
        return Status.SUCCESS


spawn = lobby.Spawn("Panda and cube", THINGS)
pick = py_trees.composites.Sequence("park, pick", memory=True, children=[Step("park"), Step("pick")])
root = py_trees.composites.Sequence("Pick and place by CRAM, in lockstep", memory=True, children=[
    spawn,
    lobby.Cram(restart=True),  # (a fresh CRAM kernel: what earlier runs built goes)
    Ready("Ready"),
    lobby.CramRun("CRAM's world", start_cell),
    py_trees.decorators.Retry("pick and place", py_trees.composites.Sequence("transport", memory=True, children=[
        py_trees.decorators.Retry("pick, again if it fails", pick, TRIES),
        Step("place", TARGET),
    ]), TRIES),
    Step("park"),
])

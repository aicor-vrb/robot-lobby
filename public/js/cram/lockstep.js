// One CRAM action ticked against the lobby's physics, as coraplex's
// PhysicallySimulatedPlanExecutor runs a plan against MuJoCo: CRAM's controller
// ticks (lobby_cram.step_tick, a cell in the CRAM kernel), its command becomes
// the robot's actuators' targets, the physics runs one control period (the
// app's hold: no further), the body CRAM follows (the object) is read back,
// the next tick. lobby_cram.step_start set the action up; its reply gives
// the actuators, the period and the targets to start from. Local physics only
// (a server's world steps on its own).
//
// new Lockstep(app, cram, robot, setup, body).run(): resolves once CRAM's
// plan is over; state(): {phase (running, done, failed, stopped), ticks,
// sim (s simulated), wall (s), failure (why CRAM's plan failed: null if it
// succeeded), error (why the loop stopped)}; stop(): it stops (the hold
// released).

import { every } from '../app/ticker.js';

// Resolves once `cond()` holds (looked at every ms, a hidden tab too).
const until = (cond) => new Promise((resolve) => {
  if (cond()) { resolve(); return; }
  const stop = every(1, () => { if (cond()) { stop(); resolve(); } });
});

export class Lockstep {
  constructor(app, cram, robot, setup, body) {
    this.app = app;
    this.cram = cram;
    this.robot = robot;
    this.dt = setup.dt;
    this.phase = 'running';
    this.ticks = 0;
    this.failure = null;
    this.error = null;
    this.stopped = false;
    const { mujoco, model } = app;
    this.acts = setup.actuators.map((a) => {
      const id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR.value, robot.prefix + a);
      if (id < 0) throw new Error(`${robot.prefix.slice(0, -1)} has no actuator ${a}`);
      return id;
    });
    this.body = -1;
    for (let i = 1; i < model.nbody && this.body < 0; i++) {
      const n = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY.value, i) ?? '';
      if (n === body || n.endsWith(`/${body}`)) this.body = i;
    }
    if (this.body < 0) throw new Error(`no body ${body}`);
    this.ctrl = setup.ctrl;
  }

  state() {
    return { phase: this.phase, ticks: this.ticks, sim: this.sim ?? 0, wall: this.wall ?? 0, failure: this.failure, error: this.error };
  }

  stop() { this.stopped = true; }

  apply(ctrl) {
    this.app.drive.jointCommand(this.robot, this.acts.map((a, i) => [a, ctrl[i]]));
  }

  // The body's pose now: [x, y, z, qw, qx, qy, qz].
  pose(d) {
    const b = this.body;
    return [...d.xpos.subarray(3 * b, 3 * b + 3), ...d.xquat.subarray(4 * b, 4 * b + 4)].map((v) => +v.toFixed(6));
  }

  async run() {
    const { app } = this, data = app.data, t0 = performance.now(), s0 = data.time;
    const swapped = () => app.data !== data;
    try {
      if (app.net) throw new Error('lockstep needs the physics here (not a server\'s world)');
      this.apply(this.ctrl);
      let hold = data.time + this.dt;
      app.hold = hold;
      for (;;) {
        await until(() => this.stopped || swapped() || data.time >= hold - 1e-9);
        if (this.stopped) { this.phase = 'stopped'; return; }
        if (swapped()) throw new Error('the world changed');
        const r = await this.cram.run(`step_tick(${JSON.stringify(this.pose(data))})`);
        const v = r.value && typeof r.value === 'object' ? r.value : {};
        if (!r.ok || !v.ok) throw new Error(`CRAM: ${v.error ?? r.error ?? 'no reply'}`);
        if (swapped()) throw new Error('the world changed');
        this.apply(v.ctrl);
        this.ticks = v.ticks;
        this.sim = data.time - s0;
        this.wall = (performance.now() - t0) / 1000;
        if (v.over) {
          this.failure = v.failure ?? null;
          this.phase = 'done';
          return;
        }
        hold += this.dt;
        app.hold = hold;
      }
    } catch (err) {
      this.error = err.message;
      this.phase = 'failed';
    } finally {
      app.hold = null;
      app.resync();
    }
  }
}

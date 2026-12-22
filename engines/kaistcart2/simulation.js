import { Vehicle } from './vehicle-physics.js';
import { PHYSICS_STEP as dt, resolveWalls, syncRacer, updateProgress } from './race-sim.js';
import { resolveCourseBarrier } from './course-barriers.js';
import { LapTracker } from './time-attack.js';
import { timingProgress } from './split-times.js';
import { ROLLOVER_RECOVERY_SECONDS, advanceRolloverTimer, recoverOverturned } from './rollover-recovery.js';
import { stabilizeVehicle } from './stabilize.js';

// A snapshot is created and restored only by the verifier. Physical parameters,
// map callbacks and immutable chassis geometry always come from this build.
const BODY_FIELDS = ['x', 'y', 'z', 'vx', 'vy', 'vz', 'q', 'angularVelocity', 'wheels',
  'load', 'contacts', 'airT', 'roof', 'steer', 'wallGripDelay', 'driftActive'];
const DRIVER_FIELDS = ['steer', 'prog', 'flipT', 'recoveryRetry', 'reverseHold'];

export class ReplaySimulation {
  constructor(world, saved = null) {
    this.world = world;
    const { W: { C }, gAt, surfAt, coursePos } = world;
    const body = new Vehicle({groundAt: gAt, surfaceAt: surfAt});
    this.driver = {body, steer: 0, prog: 0, flipT: 0, recoveryRetry: 0, reverseHold: 0};
    this.lap = new LapTracker(C.n);
    this.ticks = 0;
    this.raceT = 0;
    if (saved) {
      Object.assign(body, structuredClone(saved.body));
      Object.assign(this.driver, saved.driver);
      Object.assign(this.lap, structuredClone(saved.lap));
      this.ticks = saved.ticks;
      this.raceT = saved.raceT;
    } else {
      const start = coursePos(0, 0, {});
      body.reset(start.x, start.z, start.th);
      stabilizeVehicle(body);
    }
    syncRacer(this.driver);
  }

  step(mask, racing = true) {
    const p = this.driver, b = p.body, { W: { C }, surfAt } = this.world;
    const up = Boolean(mask & 1), down = Boolean(mask & 2);
    const turn = Number(Boolean(mask & 8)) - Number(Boolean(mask & 4));
    p.steer += (turn - p.steer) * (1 - Math.exp(-dt * 7));
    p.reverseHold = racing && down && Math.abs(b.vf) < .7 ? p.reverseHold + dt : 0;
    const reversing = p.reverseHold > .35 || (racing && down && b.vf < -.3);
    const previous = {x: b.x, z: b.z, q: [...b.q]};
    b.step(dt, {
      throttle: racing && up ? 1 : reversing ? -.45 : 0,
      brake: racing ? Number(down && !reversing) : 1,
      flip: racing && down,
      steer: p.steer, drift: racing && Boolean(mask & 16), handbrake: false,
    });
    resolveWalls(b, previous, surfAt);
    resolveCourseBarrier(b, previous, C, p.prog, dt);
    stabilizeVehicle(b);
    syncRacer(p);
    p.recoveryRetry = Math.max(0, p.recoveryRetry - dt);
    p.flipT = racing ? advanceRolloverTimer(b, p.flipT, dt) : 0;
    if (racing && p.flipT >= ROLLOVER_RECOVERY_SECONDS && !p.recoveryRetry) {
      if (recoverOverturned(b, C, p.prog, surfAt).recovered) {
        stabilizeVehicle(b);
        syncRacer(p);
        p.flipT = 0; p.steer = 0; p.reverseHold = 0;
      } else p.recoveryRetry = .25;
    }
    if (racing) {
      this.ticks++;
      this.raceT += dt;
      updateProgress(p, C);
      this.lap.advance(timingProgress(p, C), this.raceT * 1000);
    }
  }

  snapshot() {
    const p = this.driver, body = {};
    for (const key of BODY_FIELDS) body[key] = p.body[key];
    if (p.body.flight !== undefined) body.flight = p.body.flight;
    const driver = {};
    for (const key of DRIVER_FIELDS) driver[key] = p[key];
    const lap = this.lap;
    return structuredClone({body, driver, lap: {
      previousProgress: lap.previousProgress, previousElapsedMs: lap.previousElapsedMs,
      _checkpoints: lap.checkpoints, _splitsMs: lap.splitsMs,
      completed: lap.completed, invalidReason: lap.invalidReason,
    }, ticks: this.ticks, raceT: this.raceT});
  }
}

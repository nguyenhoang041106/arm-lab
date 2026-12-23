// Plays a timed trajectory in real time.
export class Player {
  constructor() {
    this.current = null;
  }

  get busy() {
    return this.current !== null;
  }

  /** onFrame(t) is called for each screen frame; resolves to false if stopped. */
  play(duration, onFrame, { rate = 1 } = {}) {
    this.stop();
    return new Promise((resolve) => {
      const run = { resolve, t: 0, last: null, frame: 0 };
      this.current = run;
      const tick = (now) => {
        if (this.current !== run) return;
        // Limit the jump after a background tab so the motion stays visible.
        if (run.last !== null) run.t = Math.min(duration, run.t + (Math.min(now - run.last, 100) / 1000) * rate);
        run.last = now;
        onFrame(run.t);
        if (run.t >= duration) {
          this.current = null;
          resolve(true);
        } else run.frame = requestAnimationFrame(tick);
      };
      run.frame = requestAnimationFrame(tick);
    });
  }

  stop() {
    if (!this.current) return;
    cancelAnimationFrame(this.current.frame);
    const { resolve } = this.current;
    this.current = null;
    resolve(false);
  }
}

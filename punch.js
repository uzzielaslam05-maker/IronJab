// Punch detection and scoring. All tuning numbers are in CONFIG.
export const CONFIG = {
  startExt: 0.68,      // wrist-shoulder distance / arm length that starts a punch
  guardExt: 0.62,      // below this the hand counts as back
  minPeakExt: 0.82,
  minElbow: 135,       // degrees; straight punches only (jab, cross)
  minSpeed: 1.0,       // m/s, wrist relative to shoulder
  maxOutMs: 600,       // slower extensions are not punches
  maxReturnMs: 900,
  minRise: 0.18,       // how much the arm must open
  maxDrop: 0.70,       // how steeply the arm points down (1 = hanging); more is not a punch
  headDrop: 0.20,      // arm pointing no lower than this is a head punch
  minVis: 0.5,
  speedZero: 1.0, speedFull: 4.5,
  elbowZero: 135, elbowFull: 168,
  returnFull: 280, returnZero: 800,
  turnFull: { jab: 10, cross: 25 },
  guardDrop: 0.22,     // metres below the nose before the other hand counts as down
  weights: { extension: 25, speed: 25, guard: 20, recovery: 20, rotation: 10 },
};

export const IDX = { nose: 0, left: { s: 11, e: 13, w: 15 }, right: { s: 12, e: 14, w: 16 } };
const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y, z: a.z - b.z });
const len = v => Math.hypot(v.x, v.y, v.z);
const clamp = v => Math.max(0, Math.min(1, v));
const ramp = (v, zero, full) => clamp((v - zero) / (full - zero));

export function elbowAngle(s, e, w) {
  const a = sub(s, e), b = sub(w, e);
  const c = (a.x * b.x + a.y * b.y + a.z * b.z) / (len(a) * len(b) || 1);
  return Math.acos(Math.max(-1, Math.min(1, c))) * 180 / Math.PI;
}
export const armLength = (lm, side) => {
  const i = IDX[side];
  return len(sub(lm[i.e], lm[i.s])) + len(sub(lm[i.w], lm[i.e]));
};
const shoulderYaw = lm => Math.atan2(lm[12].z - lm[11].z, lm[12].x - lm[11].x) * 180 / Math.PI;
const angleDiff = (a, b) => Math.abs(((a - b + 540) % 360) - 180);
export const armVisible = (lm, side) =>
  Object.values(IDX[side]).every(i => (lm[i].visibility ?? 1) >= CONFIG.minVis);

export class PunchDetector {
  constructor(stance = 'orthodox', arms = null) {
    this.stance = stance;
    this.arms = arms;            // calibrated {left, right} arm length in metres
    this.state = { left: this.fresh(), right: this.fresh() };
  }
  fresh() { return { phase: 'guard', prev: null, low: null }; }
  reset() { this.state = { left: this.fresh(), right: this.fresh() }; }

  // lm: MediaPipe world landmarks, t: milliseconds. Returns finished punches.
  update(lm, t) {
    const out = [];
    for (const side of ['left', 'right']) {
      const p = this.arm(side, lm, t);
      if (p) out.push(p);
    }
    return out;
  }

  arm(side, lm, t) {
    const st = this.state[side];
    if (!armVisible(lm, side)) { this.state[side] = this.fresh(); return null; }
    const i = IDX[side], other = IDX[side === 'left' ? 'right' : 'left'];
    const s = lm[i.s], w = lm[i.w];
    const L = this.arms?.[side] || armLength(lm, side);
    const rel = sub(w, s);
    const ext = len(rel) / L;
    const prev = st.prev;
    let speed = 0;
    if (prev && t > prev.t && t - prev.t < 200) speed = len(sub(rel, prev.rel)) / ((t - prev.t) / 1000);
    st.prev = { rel, t, ext };
    const yaw = shoulderYaw(lm);
    const guardUp = lm[other.w].y - lm[IDX.nose].y < CONFIG.guardDrop;

    if (st.phase === 'guard') {
      if (ext < CONFIG.startExt) { st.low = { ext, t, yaw }; return null; }
      if (!st.low) return null;
      Object.assign(st, { phase: 'out', start: st.low, peak: ext, peakT: t, elbow: 0,
        speed: 0, turn: 0, drop: 0, frames: 0, up: 0 });
    }

    st.frames++;
    if (guardUp) st.up++;
    st.speed = Math.max(st.speed, speed);
    st.turn = Math.max(st.turn, angleDiff(yaw, st.start.yaw));

    if (st.phase === 'out') {
      if (ext > st.peak + 0.005) { st.peak = ext; st.peakT = t; st.drop = rel.y / (len(rel) || 1); }
      st.elbow = Math.max(st.elbow, elbowAngle(s, lm[i.e], w));
      const falling = ext < st.peak - 0.08;
      const held = t - st.peakT > 250;
      if (falling || held) {
        const valid = st.peak >= CONFIG.minPeakExt && st.elbow >= CONFIG.minElbow &&
          st.speed >= CONFIG.minSpeed && st.peakT - st.start.t <= CONFIG.maxOutMs &&
          st.peak - st.start.ext >= CONFIG.minRise && st.drop <= CONFIG.maxDrop;
        if (!valid) { st.phase = 'wait'; return null; }
        st.phase = 'back';
      }
    }

    if (st.phase === 'back') {
      const back = ext <= CONFIG.guardExt;
      const late = t - st.peakT >= CONFIG.maxReturnMs;
      if (back || late) {
        const punch = this.score(side, st, back ? t - st.peakT : CONFIG.maxReturnMs, back);
        st.phase = back ? 'guard' : 'wait';
        st.low = back ? { ext, t, yaw } : null;
        return punch;
      }
    }

    if (st.phase === 'wait' && ext <= CONFIG.guardExt) { st.phase = 'guard'; st.low = { ext, t, yaw }; }
    return null;
  }

  score(side, st, returnMs, returned) {
    const lead = this.stance === 'orthodox' ? 'left' : 'right';
    const type = side === lead ? 'jab' : 'cross';
    const parts = {
      extension: ramp(st.elbow, CONFIG.elbowZero, CONFIG.elbowFull),
      speed: ramp(st.speed, CONFIG.speedZero, CONFIG.speedFull),
      guard: st.frames ? st.up / st.frames : 0,
      recovery: returned ? 1 - ramp(returnMs, CONFIG.returnFull, CONFIG.returnZero) : 0,
      rotation: clamp(st.turn / CONFIG.turnFull[type]),
    };
    const total = Math.round(Object.entries(CONFIG.weights).reduce((a, [k, w]) => a + w * parts[k], 0));
    const guardHand = side === 'left' ? 'right' : 'left';
    const tips = {
      extension: 'Extend your arm more',
      speed: 'Snap it out faster',
      guard: `Keep your ${guardHand} hand up`,
      recovery: 'Bring your hand back faster',
      rotation: type === 'cross' ? 'Turn your hips and shoulder' : 'Turn your shoulder in',
    };
    // the tip is the part that lost the most points
    const [worst, lost] = Object.entries(CONFIG.weights)
      .map(([k, w]) => [k, w * (1 - parts[k])]).sort((a, b) => b[1] - a[1])[0];
    return { side, type, score: total, parts, speed: st.speed, returnMs,
      height: st.drop <= CONFIG.headDrop ? 'head' : 'body',
      tip: lost < 4 ? 'Great punch' : tips[worst], issue: lost < 4 ? null : worst };
  }
}

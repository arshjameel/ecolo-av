//! The jerk-limited speed profile (2 Dec): the acceleration changes at most `jerk` m/s³.
//!
//! ```text
//!  speed │        ╭──────────╮               the baseline's corners (a jumps) are
//!        │      ╭─╯          ╰─╮             rounded: the push builds and eases at
//!        │    ╭─╯              ╰─╮           `jerk`, so the car never lurches
//!        │ ╭──╯                  ╰──╮
//!        └─┴────────────────────────┴──► s   ■ the stop: still reached, never later
//! ```
//!
//! **The method** is the online time-optimal, jerk-limited planner of Haschke, Weitnauer
//! and Ritter ("On-Line Planning of Time-Optimal, Jerk-Limited Trajectories", IROS 2008),
//! the idea behind Kröger's Reflexxes: step the car forward in time, and at each step take
//! the largest jerk (`+jerk`, `0`, or less) after which a jerk-limited brake (`-jerk` down
//! to `-decel`, hold, ease off at `+jerk`) still meets every speed limit ahead. Ideas only;
//! credited in `docs/acknowledgements.md`.
//!
//! | Rule | Why |
//! |---|---|
//! | the limits are met at the points, as the baseline's | the road ahead's limits are given there |
//! | only the points the brake can reach are checked | a lower limit takes longer to reach: farther than the brake to 0 is always met |
//! | between the hold and `-jerk`, the most jerk that still fits (bisection) | the brake follows its own curve, so a stop ends with the acceleration at 0 |
//! | **safety wins**: if not even `-jerk` fits, the acceleration jumps to the least braking that fits (at most `decel`) | a stop that comes too close (an obstacle) must still be met; a jerk limit never makes the car stop later |
//! | stepped at 20 ms, each point's time, speed and acceleration found inside its step exactly | the jerk between two points is never above `jerk` |

/// s: the time step.
const DT: f64 = 0.02;
/// s: the longest plan (a car creeping for ever is cut here).
const LONGEST: f64 = 120.0;
/// Halvings when looking for the most jerk (or the least jump) that fits.
const HALVINGS: usize = 12;
/// A hair, for rounding.
const HAIR: f64 = 1e-9;
/// m/s: how far over a limit a passed point may be from the 20 ms steps' rounding.
const SLACK: f64 = 1e-4;
/// s: how long the plan's own acceleration is kept step by step ([`Plan::early`]): longer
/// than the node's 0.1 s between plans, with room for a late one.
const EARLY: f64 = 1.0;
/// m/s: slower than this the car is as good as standing (the stop lines' own `still`):
/// it starts from rest, its last plan's braking dropped.
const STILL: f64 = 0.05;

/// The limits of the jerk-limited pass (all above 0).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Bounds {
    /// m/s² speeding up.
    pub accel: f64,
    /// m/s² slowing down.
    pub decel: f64,
    /// m/s³.
    pub jerk: f64,
}

/// The plan at one point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Sample {
    /// s from now.
    pub t: f64,
    /// m/s.
    pub v: f64,
    /// m/s².
    pub a: f64,
}

/// The plan: at each point it reaches, and its acceleration step by step early on.
#[derive(Debug, Clone, PartialEq, Default)]
pub(super) struct Plan {
    /// At each point reached.
    pub points: Vec<Sample>,
    /// (s, m/s²) at each 20 ms step of the first [`EARLY`] s (0 once standing): where
    /// the next plan starts from, a tick on. Between the points the acceleration is not
    /// linear (a push builds, then holds), so the points alone would read it short.
    pub early: Vec<(f64, f64)>,
}

/// The car's motion at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Kin {
    s: f64,
    v: f64,
    a: f64,
    t: f64,
}

impl Kin {
    /// After `dt` s at a constant `jerk`.
    fn after(self, jerk: f64, dt: f64) -> Kin {
        Kin {
            s: self.s + self.v * dt + self.a * dt * dt / 2.0 + jerk * dt.powi(3) / 6.0,
            v: self.v + self.a * dt + jerk * dt * dt / 2.0,
            a: self.a + jerk * dt,
            t: self.t + dt,
        }
    }
}

/// One step: where it starts (its acceleration possibly jumped), its jerk and length.
#[derive(Debug, Clone, Copy)]
struct Step {
    from: Kin,
    jerk: f64,
    dt: f64,
}

impl Step {
    fn end(&self) -> Kin {
        self.from.after(self.jerk, self.dt)
    }

    /// The same step, cut where the speed reaches 0 if it does (the car stands, not
    /// reverses).
    fn stopping(self) -> (Step, bool) {
        if self.end().v >= 0.0 {
            return (self, false);
        }
        let (mut lo, mut hi) = (0.0, self.dt);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self.from.after(self.jerk, mid).v > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (Step { dt: hi, ..self }, true)
    }

    /// The time inside the step (s) at which the car is at `s` m.
    fn time_at(&self, s: f64) -> f64 {
        let (mut lo, mut hi) = (0.0, self.dt);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self.from.after(self.jerk, mid).s < s {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }
}

/// m: from (v, a), braking as hard as the limits allow (jerk `-j` down to `-d`, then
/// easing off at `+j` to 0), how far until the speed is at `c` or below for good.
fn settle(v: f64, a: f64, c: f64, d: f64, j: f64) -> f64 {
    if a >= 0.0 {
        // Easing off now still peaks at v + a²/2j.
        if v + a * a / (2.0 * j) <= c {
            return 0.0;
        }
    } else {
        if v <= c {
            return 0.0;
        }
        if v - a * a / (2.0 * j) <= c {
            // Easing off now passes c on the way: the first time it does.
            let root = (a * a - 2.0 * j * (v - c)).max(0.0).sqrt();
            let tau = (-a - root) / j;
            return v * tau + a * tau * tau / 2.0 + j * tau.powi(3) / 6.0;
        }
    }
    // Down to a peak braking, then ease off, landing on c with no acceleration left.
    let triangle = (a * a / 2.0 + j * (v - c)).max(0.0).sqrt();
    let (peak, hold) = if triangle <= d {
        (-triangle, 0.0)
    } else {
        (-d, ((v - c) + (a * a - 2.0 * d * d) / (2.0 * j)) / d)
    };
    let down = Kin {
        s: 0.0,
        v,
        a,
        t: 0.0,
    }
    .after(-j, ((a - peak) / j).max(0.0));
    let held = Kin { a: peak, ..down }.after(0.0, hold.max(0.0));
    held.after(j, -peak / j).s
}

/// The planner along the points: where they are and their limits.
struct Planner<'a> {
    s: &'a [f64],
    cap: &'a [f64],
    b: Bounds,
}

impl Planner<'_> {
    /// Whether `step` keeps every limit: the points it passes, and the ones ahead its
    /// brake reaches.
    fn fits(&self, step: &Step, next: usize) -> bool {
        let end = step.end();
        if end.v < -HAIR {
            // It would reverse inside the step: it stands instead, which fits.
            return true;
        }
        let (d, j) = (self.b.decel, self.b.jerk);
        let reach = settle(end.v, end.a, 0.0, d, j);
        for (&s, &cap) in self.s.iter().zip(self.cap).skip(next) {
            let room = s - end.s;
            if room <= 0.0 {
                // Passed inside the step: its speed there must be within the limit.
                if step.from.after(step.jerk, step.time_at(s)).v > cap + SLACK {
                    return false;
                }
                continue;
            }
            if room > reach + HAIR {
                break;
            }
            if settle(end.v, end.a, cap, d, j) > room + HAIR {
                return false;
            }
        }
        true
    }

    /// m/s: the limits joined by straight lines, at `s` m (past the last, the last's).
    fn line_cap(&self, s: f64) -> f64 {
        let i = self.s.partition_point(|&p| p <= s);
        match (i.checked_sub(1), self.s.get(i)) {
            (Some(a), Some(&far)) => {
                let share = (s - self.s[a]) / (far - self.s[a]);
                self.cap[a] + (self.cap[a + 1] - self.cap[a]) * share
            }
            (Some(a), None) => self.cap[a],
            (None, _) => self.cap[0],
        }
    }

    /// Whether, after `step`, a push left (acceleration above 0) still peaks within the
    /// limits joined by straight lines, easing off at once: speeding up never pushes
    /// above them between points, so a car at its limit cruises (no jerk back and forth
    /// across it). Braking is free of it: a stop's limits fall to 0 in a straight line,
    /// which a car only reaches in endless time.
    fn under_the_line(&self, step: &Step) -> bool {
        let end = step.end();
        let top = if end.a > 0.0 {
            // Easing off at the jerk, and the last part-step that lands it on 0.
            end.v + end.a * end.a / (2.0 * self.b.jerk) + end.a * DT / 2.0
        } else if step.from.a > 0.0 && step.jerk < 0.0 {
            // The push ran out inside the step: its peak is there.
            step.from.v + step.from.a * step.from.a / (-2.0 * step.jerk)
        } else {
            return true;
        };
        top <= self.line_cap(end.s) + HAIR
    }

    /// Whether `step` may be taken: [`Self::under_the_line`] and [`Self::fits`].
    fn allowed(&self, step: &Step, next: usize) -> bool {
        self.under_the_line(step) && self.fits(step, next)
    }

    /// A step from `k` with this jerk, the acceleration kept within its limits.
    fn step(&self, k: Kin, jerk: f64) -> Step {
        let a = (k.a + jerk * DT).clamp(-self.b.decel, self.b.accel);
        Step {
            from: k,
            jerk: (a - k.a) / DT,
            dt: DT,
        }
    }

    /// The next step from `k`: the most jerk that fits; if none does, the least jump in
    /// the acceleration that does (safety first), or the full brake.
    fn choose(&self, k: Kin, next: usize) -> Step {
        let j = self.b.jerk;
        // The most jerk between `lo` (allowed) and `hi` (not).
        let most = |mut lo: f64, mut hi: f64| {
            for _ in 0..HALVINGS {
                let mid = 0.5 * (lo + hi);
                if self.allowed(&self.step(k, mid), next) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            self.step(k, lo)
        };
        let up = self.step(k, j);
        if self.allowed(&up, next) {
            return up;
        }
        if self.allowed(&self.step(k, 0.0), next) {
            // Up to the limit without a ripple: the most push that still fits.
            return most(0.0, j);
        }
        if k.a > 0.0 && k.a < j * DT {
            // The push ends inside this step: end it at 0, not past it (no ripple).
            let land = self.step(k, -k.a / DT);
            if self.allowed(&land, next) {
                return land;
            }
        }
        if self.allowed(&self.step(k, -j), next) {
            // Along the brake's own curve: the least braking that fits.
            return most(-j, 0.0);
        }
        // Not even -j: jump to the least braking that fits; the full brake if none.
        let jumped = |a: f64| Step {
            from: Kin { a, ..k },
            jerk: 0.0,
            dt: DT,
        };
        let full = -self.b.decel;
        let (mut lo, mut hi) = (full, (k.a - j * DT).max(full));
        if !self.fits(&jumped(lo), next) {
            return jumped(full);
        }
        for _ in 0..HALVINGS {
            let mid = 0.5 * (lo + hi);
            if self.fits(&jumped(mid), next) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        jumped(lo)
    }
}

/// The jerk-limited plan at each point it reaches: points `s` (m along, rising, the first
/// 0) with their limits `cap` (m/s), from speed `v0` and acceleration `a0` now.
///
/// Ends at the last point, or where the car stands (a stop): the point it stands short of
/// is added at 0 m/s, with the time it stands. Each point's acceleration is the plan's
/// there (0 at a stop).
pub(super) fn plan(s: &[f64], cap: &[f64], v0: f64, a0: f64, b: Bounds) -> Plan {
    let n = s.len().min(cap.len());
    if n == 0 {
        return Plan::default();
    }
    // Under STILL the car is as good as standing: a braking push left from the last plan
    // would stop it within millimetres, a plan standing all along (2 Dec).
    let a0 = if v0 > STILL {
        a0.clamp(-b.decel, b.accel)
    } else {
        a0.clamp(0.0, b.accel)
    };
    let planner = Planner { s, cap, b };
    let mut k = Kin {
        s: 0.0,
        v: v0,
        a: a0,
        t: 0.0,
    };
    let mut out = vec![Sample {
        t: 0.0,
        v: v0,
        a: a0,
    }];
    let mut early = vec![(0.0, a0)];
    let mut next = 1;
    while next < n && k.t < LONGEST {
        let (step, stopped) = planner.choose(k, next).stopping();
        let end = step.end();
        if end.t <= EARLY + HAIR {
            if step.from.a != k.a {
                // The safety rule's jump, at the step's start.
                early.push((k.t, step.from.a));
            }
            early.push((end.t, end.a));
        }
        while next < n && s[next] <= end.s {
            let at = step.from.after(step.jerk, step.time_at(s[next]));
            out.push(Sample {
                t: at.t,
                v: at.v.max(0.0),
                a: at.a,
            });
            next += 1;
        }
        let standing = stopped || (end.v <= 0.0 && end.a <= 0.0);
        k = Kin {
            v: end.v.max(0.0),
            ..end
        };
        if standing {
            if let Some(last) = early.last_mut() {
                last.1 = 0.0;
            }
            if let Some(last) = out.last_mut() {
                if last.v <= 0.0 {
                    last.a = 0.0;
                } else if next < n {
                    out.push(Sample {
                        t: k.t,
                        v: 0.0,
                        a: 0.0,
                    });
                }
            }
            break;
        }
    }
    Plan { points: out, early }
}

#[cfg(test)]
mod tests {
    use super::*;

    const B: Bounds = Bounds {
        accel: 1.0,
        decel: 2.0,
        jerk: 2.0,
    };

    /// The brake's distance by stepping it finely.
    fn settle_by_steps(v: f64, a: f64, c: f64) -> f64 {
        let (d, j, dt) = (B.decel, B.jerk, 1e-5);
        let mut k = Kin {
            s: 0.0,
            v,
            a,
            t: 0.0,
        };
        let mut last_above = 0.0;
        while k.v > 0.0 && (k.a < 0.0 || k.v > c) && k.t < 30.0 {
            if k.v > c {
                last_above = k.s;
            }
            // Ease off just in time to land on c; else brake harder down to -d.
            let ease = k.a < 0.0 && k.v - k.a * k.a / (2.0 * j) <= c;
            let jerk = if ease {
                j
            } else if k.a <= -d {
                0.0
            } else {
                -j
            };
            k = k.after(jerk, dt);
            k.a = k.a.max(-d);
        }
        last_above
    }

    #[test]
    fn the_brakes_distance_is_the_stepped_one() {
        for &(v, a, c) in &[
            (1.0, 0.0, 0.0),
            (2.0, 0.0, 0.5),
            (1.0, 0.8, 0.3),
            (1.5, -0.5, 0.0),
            (3.0, -1.9, 1.0),
            (0.4, -1.0, 0.2),
        ] {
            let exact = settle(v, a, c, B.decel, B.jerk);
            let stepped = settle_by_steps(v, a, c);
            assert!(
                (exact - stepped).abs() < 5e-3,
                "{v} {a} {c}: {exact} {stepped}"
            );
        }
        assert_eq!(settle(0.5, 0.0, 1.0, B.decel, B.jerk), 0.0);
        assert_eq!(settle(0.5, 0.5, 1.0, B.decel, B.jerk), 0.0);
        assert!(
            settle(0.9, 0.8, 1.0, B.decel, B.jerk) > 0.0,
            "it would overshoot"
        );
    }

    #[test]
    fn from_rest_the_push_builds_at_the_jerk() {
        let s: Vec<f64> = (0..41).map(|i| f64::from(i) * 0.5).collect();
        let cap = vec![1.0; 41];
        let p = plan(&s, &cap, 0.0, 0.0, B).points;
        assert_eq!(p.len(), 41);
        // The acceleration never rises faster than the jerk, from 0 at the start.
        for w in p.windows(2) {
            assert!(w[1].a - w[0].a <= B.jerk * (w[1].t - w[0].t) + 1e-9);
            assert!(w[1].v <= 1.0 + 1e-9, "{:?}", w);
        }
        assert!((p[40].v - 1.0).abs() < 1e-6, "cruising at the limit");
    }
}

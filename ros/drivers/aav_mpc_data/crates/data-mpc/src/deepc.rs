//! One DeePC problem: the windows of recorded driving stand in for the car's model, and a
//! QP picks the combination `g` of them whose future follows the path.
//!
//! Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
//! team deliverable, and nothing in the stack turns it on.
//!
//! Coulson, Lygeros and Dörfler (2019), with the squared regularisations of Berberich et
//! al. (2021):
//!
//! ```text
//!   minimise  sum_k |y_k - r_k|²_Q + |u_k|²_R + r_rate (steer_k - steer_k-1)²
//!             + lambda_g |g|² + lambda_y |sigma|²
//!   such that  U_p g = u_ini            the last `past` inputs, exactly
//!              Y_p g = y_ini + sigma    the last `past` outputs, up to the slack
//!              u_k = U_f g,  y_k = Y_f g
//!              |steer_k| <= full lock,  |steer_k - steer_k-1| <= rate * period
//!              -decel <= a_k <= accel,  0 <= set speed_k <= cruise
//! ```
//!
//! `u` and `y` are eliminated (`U_f g`, `Y_f g`): the QP's unknowns are `g` and `sigma`
//! only. Only the inputs are bounded, so the bounds hold for some `g` once the inputs
//! are rich (the rank check), whatever the outputs' slack.
//!
//! **The solver is clarabel** (Apache-2.0, an interior-point method in pure Rust), not
//! `aav_mpc_lag`'s ADMM: over `g` the rows are dense rows of data, badly conditioned, and
//! the ADMM did not converge in 4000 iterations on the bounds test below; clarabel takes
//! 10 to 20.

use std::fmt;

use clarabel::algebra::CscMatrix;
use clarabel::solver::{
    DefaultSettingsBuilder, DefaultSolver, IPSolver, SolverStatus, SupportedConeT,
    SupportedConeT::{NonnegativeConeT, ZeroConeT},
};

use crate::data::{Sample, INPUTS, OUTPUTS};

/// How many samples it looks back and ahead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Horizon {
    /// T_ini: the past samples that pin down where the car is now.
    pub past: usize,
    /// N: the samples planned.
    pub future: usize,
}

impl Horizon {
    /// L: a window's length, `past + future`.
    #[must_use]
    pub fn length(&self) -> usize {
        self.past + self.future
    }
}

/// The cost's weights.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Weights {
    /// On e_y (m), e_heading (rad), speed - its reference (m/s).
    pub q: [f64; OUTPUTS],
    /// On the steering beyond the bend's own (rad) and the acceleration (m/s²).
    pub r: [f64; INPUTS],
    /// On each sample's change of steering (rad).
    pub r_rate: f64,
    /// The last sample's output weights, this many times.
    pub terminal: f64,
    /// lambda_g, on |g|²: keeps the combination small, against noise and the car not
    /// being quite linear (Coulson et al.'s regularisation).
    pub lambda_g: f64,
    /// lambda_y, on |sigma|²: how dearly the past outputs may be missed.
    pub lambda_y: f64,
}

impl Default for Weights {
    fn default() -> Self {
        Weights {
            q: [1.0, 2.0, 0.5],
            r: [0.2, 0.05],
            r_rate: 5.0,
            terminal: 5.0,
            lambda_g: 0.05,
            lambda_y: 1.0e4,
        }
    }
}

/// What one sample's plan must keep to, and where it starts from.
#[derive(Debug, Clone, PartialEq)]
pub struct Problem<'a> {
    /// The last `past` samples of the current stretch, oldest first.
    pub past: &'a [Sample],
    /// `future` outputs wanted: `[0, 0, the speed limit there]`.
    pub reference: &'a [[f64; OUTPUTS]],
    /// rad, `future` of them: the bend's own steering, `atan(L kappa)`, at each sample.
    pub feed_forward: &'a [f64],
    /// rad: the steering sent last.
    pub last_steer: f64,
    /// m/s: the set speed sent last.
    pub set_speed: f64,
    /// rad: full lock.
    pub max_steer: f64,
    /// rad: the most the steering may change a sample (rate x period).
    pub steer_step: f64,
    /// m/s²: the most the set speed may rise.
    pub accel: f64,
    /// m/s²: the most it may fall.
    pub decel: f64,
    /// m/s: the most it may be.
    pub cruise: f64,
    /// s a sample.
    pub period: f64,
}

/// The QP's answer.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    /// The planned inputs, `future` of them.
    pub u: Vec<[f64; INPUTS]>,
    /// The outputs the data predicts for them.
    pub y: Vec<[f64; OUTPUTS]>,
    /// |sigma|: how far the past outputs were missed.
    pub slack: f64,
    /// |g|.
    pub g_norm: f64,
    /// The QP's iterations.
    pub iterations: usize,
    /// The solver reached its full accuracy (false: its best within `max_iter`).
    pub solved: bool,
}

/// Why a DeePC problem can't be made or solved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeepcError {
    /// No windows, or one of the wrong length.
    Windows,
    /// The problem's past, reference or feed-forward is the wrong length.
    Shape,
    /// The solver refused the problem, or found it infeasible or failed.
    Solver,
}

impl fmt::Display for DeepcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DeepcError::Windows => f.write_str("no windows, or one of the wrong length"),
            DeepcError::Shape => {
                f.write_str("the past, reference or feed-forward is the wrong length")
            }
            DeepcError::Solver => f.write_str("the QP solver found no answer"),
        }
    }
}

impl std::error::Error for DeepcError {}

/// The data's windows (the block-Hankel matrix's columns) and the cost.
#[derive(Debug, Clone)]
pub struct Deepc {
    windows: Vec<Vec<Sample>>,
    horizon: Horizon,
    weights: Weights,
}

/// A squared residual `weight (a' g - target)²`, `a` dense over g.
struct Residual {
    a: Vec<f64>,
    target: f64,
    weight: f64,
}

/// The constraints, as clarabel takes them: `A z + s = b`, the equalities' `s` zero and
/// the rest's `s` at least 0.
#[derive(Default)]
struct Rows {
    equal: Vec<(Vec<(usize, f64)>, f64)>,
    below: Vec<(Vec<(usize, f64)>, f64)>,
}

impl Rows {
    /// `a' z = b`.
    fn equal(&mut self, a: Vec<(usize, f64)>, b: f64) {
        self.equal.push((a, b));
    }

    /// `lo <= a' z <= hi`: two rows, `a' z <= hi` and `-a' z <= -lo`.
    fn between(&mut self, a: Vec<(usize, f64)>, lo: f64, hi: f64) {
        let negated = a.iter().map(|&(i, v)| (i, -v)).collect();
        self.below.push((a, hi));
        self.below.push((negated, -lo));
    }

    /// The matrix (CSC), b and the cones, for `n` unknowns.
    fn build(self, n: usize) -> (CscMatrix<f64>, Vec<f64>, Vec<SupportedConeT<f64>>) {
        let cones = vec![
            ZeroConeT(self.equal.len()),
            NonnegativeConeT(self.below.len()),
        ];
        let (mut rows, mut cols, mut vals, mut b) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for (r, (a, bound)) in self.equal.into_iter().chain(self.below).enumerate() {
            for (c, v) in a {
                if v != 0.0 {
                    rows.push(r);
                    cols.push(c);
                    vals.push(v);
                }
            }
            b.push(bound);
        }
        let m = b.len();
        (
            CscMatrix::new_from_triplets(m, n, rows, cols, vals),
            b,
            cones,
        )
    }
}

/// Every entry of a dense row over g, as (index, value).
fn dense(v: Vec<f64>) -> Vec<(usize, f64)> {
    v.into_iter().enumerate().collect()
}

impl Deepc {
    /// The windows, each `horizon.length()` samples (`Recorder::windows`).
    ///
    /// # Errors
    ///
    /// [`DeepcError::Windows`]: none, or one of another length.
    pub fn new(
        windows: Vec<Vec<Sample>>,
        horizon: Horizon,
        weights: Weights,
    ) -> Result<Self, DeepcError> {
        let length = horizon.length();
        if windows.is_empty() || horizon.future == 0 || windows.iter().any(|w| w.len() != length) {
            return Err(DeepcError::Windows);
        }
        Ok(Deepc {
            windows,
            horizon,
            weights,
        })
    }

    /// How many windows (g's size).
    #[must_use]
    pub fn columns(&self) -> usize {
        self.windows.len()
    }

    /// Row `t` of the input part, input `i`: each window's value.
    fn u_row(&self, t: usize, i: usize) -> Vec<f64> {
        self.windows.iter().map(|w| w[t].u[i]).collect()
    }

    /// Row `t` of the output part, output `i`.
    fn y_row(&self, t: usize, i: usize) -> Vec<f64> {
        self.windows.iter().map(|w| w[t].y[i]).collect()
    }

    /// Solve one problem, at most `max_iter` interior-point iterations.
    ///
    /// # Errors
    ///
    /// [`DeepcError::Shape`] for a problem of the wrong lengths; [`DeepcError::Solver`]
    /// if the solver refuses it or finds no answer.
    pub fn solve(&self, problem: &Problem<'_>, max_iter: u32) -> Result<Plan, DeepcError> {
        let Horizon { past, future } = self.horizon;
        if problem.past.len() != past
            || problem.reference.len() != future
            || problem.feed_forward.len() != future
        {
            return Err(DeepcError::Shape);
        }
        let c = self.columns();
        let n = c + OUTPUTS * past;
        let w = &self.weights;

        // The cost, as squared residuals over g.
        let mut residuals = Vec::new();
        for k in 0..future {
            let t = past + k;
            let end = if k + 1 == future { w.terminal } else { 1.0 };
            for (i, (&q, &target)) in w.q.iter().zip(&problem.reference[k]).enumerate() {
                residuals.push(Residual {
                    a: self.y_row(t, i),
                    target,
                    weight: q * end,
                });
            }
            for (i, &weight) in w.r.iter().enumerate() {
                residuals.push(Residual {
                    a: self.u_row(t, i),
                    target: 0.0,
                    weight,
                });
            }
            // steer_k - steer_k-1 = (u_k - u_k-1) + (ff_k - ff_k-1); the first from the
            // steering sent last.
            let (a, target) = if k == 0 {
                (
                    self.u_row(t, 0),
                    problem.last_steer - problem.feed_forward[0],
                )
            } else {
                let now = self.u_row(t, 0);
                let before = self.u_row(t - 1, 0);
                (
                    now.iter().zip(&before).map(|(a, b)| a - b).collect(),
                    problem.feed_forward[k - 1] - problem.feed_forward[k],
                )
            };
            residuals.push(Residual {
                a,
                target,
                weight: w.r_rate,
            });
        }
        // 1/2 z' P z + q' z: P's upper triangle only, as clarabel takes it.
        let mut p = vec![0.0; n * n];
        let mut q = vec![0.0; n];
        for res in &residuals {
            let two_w = 2.0 * res.weight;
            for (i, ai) in res.a.iter().enumerate().filter(|(_, a)| **a != 0.0) {
                q[i] -= two_w * res.target * ai;
                for (pij, aj) in p[i * n + i..i * n + c].iter_mut().zip(&res.a[i..]) {
                    *pij += two_w * ai * aj;
                }
            }
        }
        for i in 0..n {
            p[i * n + i] += 2.0 * if i < c { w.lambda_g } else { w.lambda_y };
        }
        let (mut pr, mut pc, mut pv) = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..n {
            for j in i..n {
                let v = p[i * n + j];
                if v != 0.0 {
                    pr.push(i);
                    pc.push(j);
                    pv.push(v);
                }
            }
        }
        let p = CscMatrix::new_from_triplets(n, n, pr, pc, pv);

        // The constraints.
        let mut rows = Rows::default();
        for (t, s) in problem.past.iter().enumerate() {
            for (i, &u) in s.u.iter().enumerate() {
                rows.equal(dense(self.u_row(t, i)), u);
            }
            for (i, &y) in s.y.iter().enumerate() {
                let mut a = dense(self.y_row(t, i));
                a.push((c + t * OUTPUTS + i, -1.0));
                rows.equal(a, y);
            }
        }
        let step = problem.steer_step;
        let v = problem.set_speed.min(problem.cruise);
        let mut sum_a = vec![0.0; c];
        for k in 0..future {
            let t = past + k;
            let ff = problem.feed_forward[k];
            let u0 = self.u_row(t, 0);
            rows.between(
                dense(u0.clone()),
                -problem.max_steer - ff,
                problem.max_steer - ff,
            );
            if k == 0 {
                let from = problem.last_steer - ff;
                rows.between(dense(u0), from - step, from + step);
            } else {
                let before = self.u_row(t - 1, 0);
                let d_ff = ff - problem.feed_forward[k - 1];
                let diff = u0.iter().zip(&before).map(|(a, b)| a - b).collect();
                rows.between(dense(diff), -step - d_ff, step - d_ff);
            }
            let accel = self.u_row(t, 1);
            for (s, a) in sum_a.iter_mut().zip(&accel) {
                *s += a;
            }
            rows.between(dense(accel), -problem.decel, problem.accel);
            // 0 <= set speed + period * (a_0 + ... + a_k) <= cruise.
            rows.between(
                dense(sum_a.clone()),
                -v / problem.period,
                (problem.cruise - v) / problem.period,
            );
        }
        let (a, b, cones) = rows.build(n);
        let settings = DefaultSettingsBuilder::default()
            .verbose(false)
            .max_iter(max_iter)
            .build()
            .map_err(|_| DeepcError::Solver)?;
        let mut solver =
            DefaultSolver::new(&p, &q, &a, &b, &cones, settings).map_err(|_| DeepcError::Solver)?;
        solver.solve();
        let solution = &solver.solution;
        let solved = match solution.status {
            SolverStatus::Solved => true,
            SolverStatus::AlmostSolved | SolverStatus::MaxIterations | SolverStatus::MaxTime => {
                false
            }
            _ => return Err(DeepcError::Solver),
        };
        let z = &solution.x;
        if !z.iter().all(|v| v.is_finite()) {
            return Err(DeepcError::Solver);
        }
        let g = &z[..c];
        let dot = |r: Vec<f64>| r.iter().zip(g).map(|(a, b)| a * b).sum::<f64>();
        let plan_u = (past..past + future)
            .map(|t| [dot(self.u_row(t, 0)), dot(self.u_row(t, 1))])
            .collect();
        let plan_y = (past..past + future)
            .map(|t| {
                [
                    dot(self.y_row(t, 0)),
                    dot(self.y_row(t, 1)),
                    dot(self.y_row(t, 2)),
                ]
            })
            .collect();
        let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        Ok(Plan {
            u: plan_u,
            y: plan_y,
            slack: norm(&z[c..]),
            g_norm: norm(g),
            iterations: solution.iterations as usize,
            solved,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A small pseudo-random sequence in [-1, 1] (xorshift), the same every run.
    fn noise(seed: &mut u64) -> f64 {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        (*seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }

    /// A known linear system, the error dynamics at 2 m/s with dt 0.1 (wheelbase 1.5):
    /// e_y += v dt e_h, e_h += v dt / L u0, v += dt u1. Outputs one step after the input.
    fn simulate(us: &[[f64; 2]], x0: [f64; 3]) -> Vec<Sample> {
        let (dt, v0, l) = (0.1, 2.0, 1.5);
        let mut x = x0;
        us.iter()
            .map(|u| {
                x = [
                    x[0] + v0 * dt * x[1],
                    x[1] + v0 * dt / l * u[0],
                    x[2] + dt * u[1],
                ];
                Sample { u: *u, y: x }
            })
            .collect()
    }

    fn data() -> Vec<Sample> {
        let mut seed = 11;
        let us: Vec<[f64; 2]> = (0..150)
            .map(|_| [0.05 * noise(&mut seed), 0.3 * noise(&mut seed)])
            .collect();
        simulate(&us, [0.3, 0.0, 2.0])
    }

    fn problem<'a>(past: &'a [Sample], r: &'a [[f64; 3]], ff: &'a [f64]) -> Problem<'a> {
        Problem {
            past,
            reference: r,
            feed_forward: ff,
            last_steer: past[past.len() - 1].u[0],
            set_speed: 2.0,
            max_steer: 0.5,
            steer_step: 0.06,
            accel: 1.0,
            decel: 2.0,
            cruise: 3.0,
            period: 0.1,
        }
    }

    #[test]
    fn on_a_linear_system_it_predicts_exactly_and_brings_the_error_back() {
        let samples = data();
        let horizon = Horizon {
            past: 4,
            future: 15,
        };
        let windows: Vec<Vec<Sample>> = samples
            .windows(horizon.length())
            .map(<[Sample]>::to_vec)
            .collect();
        let weights = Weights {
            lambda_g: 1e-4,
            ..Weights::default()
        };
        let deepc = Deepc::new(windows, horizon, weights).unwrap();
        // The car 0.5 m left of the path, going straight at 2 m/s.
        let past = simulate(&[[0.0, 0.0]; 4], [0.5, 0.0, 2.0]);
        let r = vec![[0.0, 0.0, 2.0]; 15];
        let ff = vec![0.0; 15];
        let plan = deepc.solve(&problem(&past, &r, &ff), 100).unwrap();
        // The plan's outputs are what the system does with its inputs.
        let x0 = past[3].y;
        let real = simulate(&plan.u, x0);
        for (p, s) in plan.y.iter().zip(&real) {
            for (a, b) in p.iter().zip(&s.y) {
                assert!((a - b).abs() < 2e-3, "predicted {p:?}, real {:?}", s.y);
            }
        }
        // It steers right, toward the path, and ends nearer it.
        assert!(plan.u[0][0] < 0.0, "{:?}", plan.u[0]);
        assert!(plan.y[14][0].abs() < 0.25, "{:?}", plan.y[14]);
        assert!(plan.slack < 1e-3);
    }

    #[test]
    fn its_inputs_keep_every_bound() {
        let samples = data();
        let horizon = Horizon {
            past: 4,
            future: 15,
        };
        let windows: Vec<Vec<Sample>> = samples
            .windows(horizon.length())
            .map(<[Sample]>::to_vec)
            .collect();
        let deepc = Deepc::new(windows, horizon, Weights::default()).unwrap();
        // Far off the path and much too slow: it wants full lock and full throttle.
        let past = simulate(&[[0.0, 0.0]; 4], [3.0, 0.3, 0.5]);
        let r = vec![[0.0, 0.0, 3.0]; 15];
        let ff = vec![0.1; 15];
        let mut pr = problem(&past, &r, &ff);
        pr.set_speed = 0.5;
        let plan = deepc.solve(&pr, 100).unwrap();
        let tol = 1e-3;
        assert!(plan.solved, "{} iterations", plan.iterations);
        assert!(plan.iterations < 50);
        let mut steer = pr.last_steer;
        let mut v = pr.set_speed;
        for (k, u) in plan.u.iter().enumerate() {
            let s = u[0] + ff[k];
            assert!(s.abs() <= 0.5 + tol, "{k}: {s}");
            assert!((s - steer).abs() <= 0.06 + tol, "{k}: {s} from {steer}");
            assert!((-2.0 - tol..=1.0 + tol).contains(&u[1]), "{k}: {}", u[1]);
            v += 0.1 * u[1];
            assert!((-tol..=3.0 + tol).contains(&v));
            steer = s;
        }
    }

    #[test]
    fn bad_shapes_are_refused() {
        let h = Horizon { past: 2, future: 3 };
        assert_eq!(
            Deepc::new(Vec::new(), h, Weights::default()).unwrap_err(),
            DeepcError::Windows
        );
        let w = vec![vec![Sample::default(); 4]];
        assert_eq!(
            Deepc::new(w, h, Weights::default()).unwrap_err(),
            DeepcError::Windows
        );
        let d = Deepc::new(vec![vec![Sample::default(); 5]], h, Weights::default()).unwrap();
        let past = [Sample::default(); 2];
        let r = [[0.0; 3]; 2];
        let e = d.solve(&problem(&past, &r, &[0.0; 3]), 100).unwrap_err();
        assert_eq!(e, DeepcError::Shape);
    }
}

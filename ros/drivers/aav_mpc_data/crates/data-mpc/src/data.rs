//! The car's recent driving, as samples in stretches, and the check that it is rich
//! enough to stand in for a model.
//!
//! Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
//! team deliverable, and nothing in the stack turns it on.
//!
//! Willems' fundamental lemma (Willems, Rapisarda, Markovsky and De Moor 2005): for a
//! linear system, if the inputs are **persistently exciting of order L + n** (their block
//! Hankel matrix of depth L + n has full row rank), every L-long trajectory of the system
//! is a combination of the L-long windows of the data. van Waarde et al. (2020) show the
//! windows may come from several separate stretches, so a stop or a new path only starts
//! a new stretch; it doesn't throw the old ones away.
//!
//! ```text
//!   samples   ─[ stretch 1 ]─ gap ─[ stretch 2 ]──────────▶ newest
//!   windows    |··L··|                |··L··|
//!               |··L··|                 |··L··|   (never across a gap)
//! ```

use std::collections::VecDeque;

/// Inputs a sample: the steering beyond the bend's own (rad), the acceleration (m/s²).
pub const INPUTS: usize = 2;
/// Outputs a sample: off the path (m, + left), the heading error (rad), the speed (m/s).
pub const OUTPUTS: usize = 3;

/// One sample: the input sent, and the outputs measured one period after it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Sample {
    /// `[steer - atan(L kappa), acceleration]`: rad, m/s².
    pub u: [f64; INPUTS],
    /// `[e_y, e_heading, v]`: m, rad, m/s.
    pub y: [f64; OUTPUTS],
}

impl Sample {
    /// Every number finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.u.iter().chain(&self.y).all(|v| v.is_finite())
    }
}

/// How rich the inputs are: the rank check of Willems' lemma.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Excitation {
    /// The windows of the depth checked (the Hankel matrix's columns).
    pub columns: usize,
    /// The Hankel matrix's rows: `INPUTS * depth`.
    pub rows: usize,
    /// The smallest pivot over the largest, of the inputs' Gram matrix (each input
    /// scaled to RMS 1): 0 = rank deficient, 1 = perfectly spread. The square of the
    /// smallest singular value's share.
    pub ratio: f64,
}

impl Excitation {
    /// Full row rank, with every direction at least `min_ratio` of the strongest.
    #[must_use]
    pub fn rich(&self, min_ratio: f64) -> bool {
        self.columns >= self.rows && self.ratio > 0.0 && self.ratio >= min_ratio
    }
}

/// The recent samples, oldest first, each in a numbered stretch.
#[derive(Debug, Clone)]
pub struct Recorder {
    samples: VecDeque<(u64, Sample)>,
    capacity: usize,
    stretch: u64,
}

impl Recorder {
    /// Keep the newest `capacity` samples.
    #[must_use]
    pub fn new(capacity: usize) -> Self {
        Recorder {
            samples: VecDeque::with_capacity(capacity),
            capacity: capacity.max(1),
            stretch: 0,
        }
    }

    /// Add the newest sample to the current stretch (the oldest drops out when full).
    pub fn push(&mut self, sample: Sample) {
        if self.samples.len() == self.capacity {
            self.samples.pop_front();
        }
        self.samples.push_back((self.stretch, sample));
    }

    /// The next sample starts a new stretch: windows never span the gap.
    pub fn split(&mut self) {
        if self
            .samples
            .back()
            .is_some_and(|&(stretch, _)| stretch == self.stretch)
        {
            self.stretch += 1;
        }
    }

    /// Forget everything.
    pub fn clear(&mut self) {
        self.samples.clear();
        self.stretch += 1;
    }

    /// How many samples.
    #[must_use]
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    /// No samples.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// How many of the newest samples are in the current stretch.
    #[must_use]
    pub fn current(&self) -> usize {
        self.samples
            .iter()
            .rev()
            .take_while(|&&(stretch, _)| stretch == self.stretch)
            .count()
    }

    /// The newest `n` samples of the current stretch, oldest first; `None` if it is shorter.
    #[must_use]
    pub fn latest(&self, n: usize) -> Option<Vec<Sample>> {
        if self.current() < n {
            return None;
        }
        Some(
            self.samples
                .iter()
                .skip(self.samples.len() - n)
                .map(|&(_, s)| s)
                .collect(),
        )
    }

    /// Every window of `depth` samples inside one stretch, oldest first: each a column of
    /// the block-Hankel matrix (van Waarde et al.'s mosaic of the stretches).
    #[must_use]
    pub fn windows(&self, depth: usize) -> Vec<Vec<Sample>> {
        if depth == 0 || self.samples.len() < depth {
            return Vec::new();
        }
        let all: Vec<(u64, Sample)> = self.samples.iter().copied().collect();
        all.windows(depth)
            .filter(|w| w[0].0 == w[depth - 1].0)
            .map(|w| w.iter().map(|&(_, s)| s).collect())
            .collect()
    }

    /// The rank check at `depth` (L + n): the inputs' block-Hankel matrix, each input
    /// scaled to RMS 1 over the samples, by a pivoted Cholesky of its Gram matrix.
    #[must_use]
    pub fn excitation(&self, depth: usize) -> Excitation {
        let windows = self.windows(depth);
        let rows = INPUTS * depth;
        let mut rms = [0.0; INPUTS];
        for (_, s) in &self.samples {
            for (r, u) in rms.iter_mut().zip(s.u) {
                *r += u * u;
            }
        }
        let n = self.samples.len().max(1) as f64;
        let rms = rms.map(|r| (r / n).sqrt());
        let none = Excitation {
            columns: windows.len(),
            rows,
            ratio: 0.0,
        };
        if windows.len() < rows || rms.iter().any(|&r| r < 1e-9) {
            return none;
        }
        // Each column: the window's inputs, stacked, scaled.
        let columns: Vec<Vec<f64>> = windows
            .iter()
            .map(|w| {
                w.iter()
                    .flat_map(|s| s.u.iter().zip(rms).map(|(u, r)| u / r))
                    .collect()
            })
            .collect();
        let mut gram = vec![0.0; rows * rows];
        for c in &columns {
            for (i, ci) in c.iter().enumerate() {
                for (j, cj) in c.iter().enumerate().skip(i) {
                    gram[i * rows + j] += ci * cj;
                }
            }
        }
        for i in 0..rows {
            for j in 0..i {
                gram[i * rows + j] = gram[j * rows + i];
            }
        }
        Excitation {
            ratio: pivot_ratio(gram, rows),
            ..none
        }
    }
}

/// The smallest pivot over the largest of a pivoted Cholesky of the symmetric positive
/// semidefinite `m` (n x n, row-major): how near it is to losing rank.
fn pivot_ratio(mut m: Vec<f64>, n: usize) -> f64 {
    let mut order: Vec<usize> = (0..n).collect();
    let mut largest: f64 = 0.0;
    let mut smallest = f64::INFINITY;
    for k in 0..n {
        // The largest remaining diagonal is the next pivot.
        let Some(p) = (k..n)
            .max_by(|&a, &b| m[order[a] * n + order[a]].total_cmp(&m[order[b] * n + order[b]]))
        else {
            break;
        };
        order.swap(k, p);
        let pk = order[k];
        let d = m[pk * n + pk];
        if k == 0 {
            largest = d;
        }
        smallest = smallest.min(d);
        if d <= largest * 1e-14 || d <= 0.0 {
            return 0.0;
        }
        // The Schur complement of the pivot, on the rows and columns still left.
        let rest: Vec<usize> = order[k + 1..].to_vec();
        let col: Vec<f64> = rest.iter().map(|&i| m[i * n + pk]).collect();
        for (a, &i) in rest.iter().enumerate() {
            for (b, &j) in rest.iter().enumerate() {
                m[i * n + j] -= col[a] * col[b] / d;
            }
        }
    }
    if largest > 0.0 {
        smallest / largest
    } else {
        0.0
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

    fn recorder(u: impl Fn(usize) -> [f64; 2], n: usize) -> Recorder {
        let mut r = Recorder::new(n);
        for k in 0..n {
            r.push(Sample {
                u: u(k),
                y: [0.0; 3],
            });
        }
        r
    }

    #[test]
    fn random_inputs_are_rich() {
        let mut seed = 7;
        let mut u = Vec::new();
        for _ in 0..120 {
            u.push([0.02 * noise(&mut seed), 0.2 * noise(&mut seed)]);
        }
        let r = recorder(|k| u[k], 120);
        let e = r.excitation(25);
        assert_eq!((e.columns, e.rows), (96, 50));
        assert!(e.rich(1e-4), "{e:?}");
    }

    #[test]
    fn a_constant_input_is_not() {
        let r = recorder(|_| [0.01, 0.1], 120);
        let e = r.excitation(25);
        assert!(!e.rich(1e-6), "{e:?}");
        assert!(e.ratio < 1e-10);
    }

    #[test]
    fn one_sine_wave_is_not_either() {
        // A sine excites two directions an input, not 25: rank 4 of 50.
        let r = recorder(
            |k| {
                let t = k as f64 * 0.1;
                [0.02 * t.sin(), 0.2 * (0.5 * t).cos()]
            },
            120,
        );
        assert!(!r.excitation(25).rich(1e-6));
    }

    #[test]
    fn a_still_input_is_not_and_too_few_samples_are_not() {
        assert!(!recorder(|_| [0.0, 0.0], 120).excitation(25).rich(0.0));
        let mut seed = 3;
        let mut u = Vec::new();
        for _ in 0..60 {
            u.push([noise(&mut seed), noise(&mut seed)]);
        }
        let e = recorder(|k| u[k], 60).excitation(25);
        assert_eq!(e.columns, 36);
        assert!(!e.rich(0.0), "36 columns can't span 50 rows");
    }

    #[test]
    fn windows_never_cross_a_gap() {
        let mut r = Recorder::new(100);
        for k in 0..10 {
            r.push(Sample {
                u: [k as f64, 0.0],
                y: [0.0; 3],
            });
        }
        r.split();
        r.split(); // twice changes nothing
        for k in 10..16 {
            r.push(Sample {
                u: [k as f64, 0.0],
                y: [0.0; 3],
            });
        }
        // depth 4: 7 in the first stretch, 3 in the second.
        let w = r.windows(4);
        assert_eq!(w.len(), 10);
        assert!(w.iter().all(|w| w[3].u[0] - w[0].u[0] == 3.0));
        assert_eq!(r.current(), 6);
        assert_eq!(r.latest(3).unwrap()[2].u[0], 15.0);
        assert!(r.latest(7).is_none());
        r.clear();
        assert!(r.is_empty() && r.current() == 0);
    }

    #[test]
    fn the_oldest_drops_out() {
        let mut r = Recorder::new(5);
        for k in 0..8 {
            r.push(Sample {
                u: [k as f64, 0.0],
                y: [0.0; 3],
            });
        }
        assert_eq!(r.len(), 5);
        assert_eq!(r.windows(5)[0][0].u[0], 3.0);
    }
}

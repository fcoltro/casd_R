use std::f64::consts::TAU;

use kernel_math::DVec3;

use crate::solver::{Assembly, Mate3D};

/// Pure-Rust deterministic **Xoshiro256++** pseudo-random number generator (zero external crates).
#[derive(Debug, Clone)]
pub struct Xoshiro256PlusPlus {
    s: [u64; 4],
}

impl Xoshiro256PlusPlus {
    /// Seeds the PRNG via SplitMix64 expansion of `seed`.
    pub fn from_seed(mut seed: u64) -> Self {
        let mut next_sm64 = || -> u64 {
            seed = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = seed;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        };
        Self {
            s: [next_sm64(), next_sm64(), next_sm64(), next_sm64()],
        }
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        let res = (self.s[0].wrapping_add(self.s[3]))
            .rotate_left(23)
            .wrapping_add(self.s[0]);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        res
    }

    /// Uniform double in `(0.0, 1.0)`.
    #[inline]
    pub fn next_unit_f64(&mut self) -> f64 {
        let u = (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        u.clamp(1e-15, 1.0 - 1e-15)
    }

    /// Exact **Box–Muller** standard normal `N(0, 1)` sample.
    #[inline]
    pub fn next_normal(&mut self) -> f64 {
        let u1 = self.next_unit_f64();
        let u2 = self.next_unit_f64();
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }
}

/// One contributing component dimension in a 1D/linearized GD&T tolerance stack-up loop.
#[derive(Debug, Clone)]
pub struct ToleranceDimension {
    pub name: String,
    pub nominal: f64,
    /// Upper bilateral deviation (`>= 0`, e.g., `+0.05`).
    pub plus_tol: f64,
    /// Lower bilateral deviation (`>= 0`, e.g., `0.05` meaning `-0.05`).
    pub minus_tol: f64,
    /// Loop directional sensitivity (`+1.0` opens gap, `-1.0` closes gap, or arbitrary Jacobian `∂g/∂x_i`).
    pub sensitivity: f64,
    /// Manufacturing process sigma level spanned by the half-tolerance band (default `3.0` -> ±3σ).
    pub sigma_level: f64,
}

impl ToleranceDimension {
    /// Symmetric tolerance `nominal ± half_tol` with sensitivity `sens` at 3σ process capability.
    pub fn symmetric(name: impl Into<String>, nominal: f64, half_tol: f64, sens: f64) -> Self {
        Self {
            name: name.into(),
            nominal,
            plus_tol: half_tol.abs(),
            minus_tol: half_tol.abs(),
            sensitivity: sens,
            sigma_level: 3.0,
        }
    }
}

/// Complete statistical tolerance stack-up report combining **Worst-Case**, **RSS (±3σ)**,
/// and **Monte-Carlo** simulation with process capability index `Cpk` and predicted assembly yield.
#[derive(Debug, Clone)]
pub struct ToleranceStackReport {
    pub nominal_gap: f64,
    pub mean_shift_gap: f64,
    pub worst_case_min: f64,
    pub worst_case_max: f64,
    pub rss_3sigma_min: f64,
    pub rss_3sigma_max: f64,
    pub rss_std_dev: f64,
    pub mc_samples: usize,
    pub mc_mean: f64,
    pub mc_std_dev: f64,
    pub mc_min: f64,
    pub mc_max: f64,
    pub cpk: Option<f64>,
    pub yield_pct: f64,
}

/// Performs combined **Worst-Case**, **Root-Sum-of-Squares (RSS)**, and **Xoshiro256++ Monte-Carlo**
/// tolerance stack-up analysis over a GD&T dimension loop.
pub fn analyze_tolerance_stack(
    dims: &[ToleranceDimension],
    spec_limits: Option<(f64, f64)>,
    mc_samples: usize,
    seed: u64,
) -> ToleranceStackReport {
    let mut nominal_gap = 0.0;
    let mut mean_gap = 0.0;
    let mut wc_half = 0.0;
    let mut var_sum = 0.0;

    // Precompute per-dimension midpoint & standard deviation
    let mut params = Vec::with_capacity(dims.len());
    for d in dims {
        nominal_gap += d.sensitivity * d.nominal;
        let mid = d.nominal + 0.5 * (d.plus_tol - d.minus_tol);
        let half = 0.5 * (d.plus_tol + d.minus_tol);
        let sig = half / d.sigma_level.max(0.5);
        mean_gap += d.sensitivity * mid;
        wc_half += d.sensitivity.abs() * half;
        var_sum += (d.sensitivity * sig).powi(2);
        params.push((mid, sig, d.sensitivity));
    }

    let rss_std = var_sum.sqrt();
    let n = mc_samples.max(100);
    let mut rng = Xoshiro256PlusPlus::from_seed(seed);

    let mut samples = Vec::with_capacity(n);
    let mut sum = 0.0;
    let mut mc_min = f64::INFINITY;
    let mut mc_max = f64::NEG_INFINITY;
    let mut in_spec = 0usize;

    for _ in 0..n {
        let mut g = 0.0;
        for &(mid, sig, sens) in &params {
            g += sens * (mid + sig * rng.next_normal());
        }
        sum += g;
        mc_min = mc_min.min(g);
        mc_max = mc_max.max(g);
        if let Some((lsl, usl)) = spec_limits {
            if g >= lsl && g <= usl {
                in_spec += 1;
            }
        } else {
            in_spec += 1;
        }
        samples.push(g);
    }

    let mc_mean = sum / (n as f64);
    let mc_var = samples
        .iter()
        .map(|&x| (x - mc_mean).powi(2))
        .sum::<f64>()
        / ((n - 1).max(1) as f64);
    let mc_std = mc_var.sqrt();

    let cpk = spec_limits.map(|(lsl, usl)| {
        if mc_std <= 1e-15 {
            f64::INFINITY
        } else {
            let cpu = (usl - mc_mean) / (3.0 * mc_std);
            let cpl = (mc_mean - lsl) / (3.0 * mc_std);
            cpu.min(cpl)
        }
    });

    ToleranceStackReport {
        nominal_gap,
        mean_shift_gap: mean_gap,
        worst_case_min: mean_gap - wc_half,
        worst_case_max: mean_gap + wc_half,
        rss_3sigma_min: mean_gap - 3.0 * rss_std,
        rss_3sigma_max: mean_gap + 3.0 * rss_std,
        rss_std_dev: rss_std,
        mc_samples: n,
        mc_mean,
        mc_std_dev: mc_std,
        mc_min,
        mc_max,
        cpk,
        yield_pct: 100.0 * (in_spec as f64) / (n as f64),
    }
}

/// Perturbation specification targeting one `Mate3D` inside a live 3D [`Assembly`] for Monte-Carlo
/// nonlinear 3D tolerance stack-up analysis.
#[derive(Debug, Clone, Copy)]
pub enum MatePerturbation {
    /// Perturbs `CoincidentPlanes::offset` or `DistancePoints::distance` by `N(0, sigma_offset)`.
    ScalarOffset { mate_index: usize, sigma_offset: f64 },
    /// Perturbs `CoincidentPoints::pt_a` along `axis` by `N(0, sigma_mm)`.
    PointAxisShift {
        mate_index: usize,
        axis: DVec3,
        sigma_mm: f64,
    },
    /// Perturbs `DriveAngle::angle_rad` (e.g., actuator backlash / encoder noise) by `N(0, sigma_rad)`.
    DriveAngleShift { mate_index: usize, sigma_rad: f64 },
}

/// Nonlinear 3D Assembly Monte-Carlo tolerance result produced by re-solving SE(3) mates across
/// randomized trials.
#[derive(Debug, Clone)]
pub struct AssemblyMonteCarloReport {
    pub trials_run: usize,
    pub converged_trials: usize,
    pub mean: f64,
    pub std_dev: f64,
    pub min: f64,
    pub max: f64,
}

/// Runs a full nonlinear **3D Assembly Monte-Carlo Tolerance Stack-Up**: clones `asm`, perturbs
/// specified `Mate3D` parameters according to Gaussian distributions, re-solves the SE(3) mate
/// solver for each trial, and aggregates the statistical distribution of `measure_fn(&solved_asm)`.
pub fn run_assembly_mate_monte_carlo<F>(
    asm: &Assembly,
    perturbations: &[MatePerturbation],
    measure_fn: F,
    trials: usize,
    seed: u64,
) -> AssemblyMonteCarloReport
where
    F: Fn(&Assembly) -> f64,
{
    let n = trials.max(10);
    let mut rng = Xoshiro256PlusPlus::from_seed(seed);
    let mut vals = Vec::with_capacity(n);

    for _ in 0..n {
        let mut trial = asm.clone();
        for &pert in perturbations {
            match pert {
                MatePerturbation::ScalarOffset {
                    mate_index,
                    sigma_offset,
                } => {
                    if let Some(m) = trial.mates.get_mut(mate_index) {
                        let delta = sigma_offset * rng.next_normal();
                        match m {
                            Mate3D::CoincidentPlanes { offset, .. } => *offset += delta,
                            Mate3D::DistancePoints { distance, .. } => *distance += delta,
                            _ => {}
                        }
                    }
                }
                MatePerturbation::PointAxisShift {
                    mate_index,
                    axis,
                    sigma_mm,
                } => {
                    if let Some(Mate3D::CoincidentPoints { pt_a, .. }) =
                        trial.mates.get_mut(mate_index)
                    {
                        let u = axis.normalize();
                        *pt_a += u * (sigma_mm * rng.next_normal());
                    }
                }
                MatePerturbation::DriveAngleShift {
                    mate_index,
                    sigma_rad,
                } => {
                    if let Some(Mate3D::DriveAngle { angle_rad, .. }) =
                        trial.mates.get_mut(mate_index)
                    {
                        *angle_rad += sigma_rad * rng.next_normal();
                    }
                }
            }
        }
        let rep = trial.solve(60, 1e-10);
        if rep.converged {
            vals.push(measure_fn(&trial));
        }
    }

    let converged_trials = vals.len();
    if converged_trials == 0 {
        return AssemblyMonteCarloReport {
            trials_run: n,
            converged_trials: 0,
            mean: 0.0,
            std_dev: 0.0,
            min: 0.0,
            max: 0.0,
        };
    }

    let mean = vals.iter().sum::<f64>() / (converged_trials as f64);
    let var = vals.iter().map(|&v| (v - mean).powi(2)).sum::<f64>()
        / ((converged_trials - 1).max(1) as f64);
    let min = vals.iter().copied().fold(f64::INFINITY, f64::min);
    let max = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    AssemblyMonteCarloReport {
        trials_run: n,
        converged_trials,
        mean,
        std_dev: var.sqrt(),
        min,
        max,
    }
}

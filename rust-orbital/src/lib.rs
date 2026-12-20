//! AetherLab orbital physics kernel.
//!
//! Pure `std` Rust compiled both natively (for `cargo test`) and to
//! `wasm32-unknown-unknown` (for the 60 FPS browser engine). No external
//! dependencies, no wasm-bindgen: the wasm exports use a plain C ABI with
//! caller-allocated buffers.

pub const MU_EARTH: f64 = 398_600.4418;
pub const R_EARTH: f64 = 6_378.137;
pub const J2: f64 = 1.082_626_68e-3;
pub const TAU: f64 = std::f64::consts::TAU;

#[inline]
pub fn normalize_angle(angle: f64) -> f64 {
    let a = angle % TAU;
    if a < 0.0 {
        a + TAU
    } else {
        a
    }
}

/// Solve Kepler's equation `M = E - e sin E` with Newton-Raphson.
#[inline]
pub fn solve_kepler(mean_anomaly: f64, eccentricity: f64) -> f64 {
    let m = normalize_angle(mean_anomaly);
    let e = eccentricity.clamp(0.0, 0.999_999);
    let mut ecc = if e < 0.8 { m + e * m.sin() } else { std::f64::consts::PI };
    for _ in 0..60 {
        let f = ecc - e * ecc.sin() - m;
        let fp = 1.0 - e * ecc.cos();
        let delta = f / fp;
        ecc -= delta;
        if delta.abs() < 1e-12 {
            break;
        }
    }
    normalize_angle(ecc)
}

/// Cartesian position and velocity from classical elements.
pub fn state_from_elements(
    a: f64,
    e: f64,
    i: f64,
    raan: f64,
    argp: f64,
    mean_anomaly: f64,
) -> ([f64; 3], [f64; 3]) {
    let ea = solve_kepler(mean_anomaly, e);
    let nu = ((1.0 - e * e).sqrt() * ea.sin()).atan2(ea.cos() - e);
    let p = a * (1.0 - e * e);
    let r = p / (1.0 + e * nu.cos());
    let sqrt_mu_p = (MU_EARTH / p).sqrt();

    let xp = r * nu.cos();
    let yp = r * nu.sin();
    let vxp = -sqrt_mu_p * nu.sin();
    let vyp = sqrt_mu_p * (e + nu.cos());

    let (cos_o, sin_o) = (raan.cos(), raan.sin());
    let (cos_i, sin_i) = (i.cos(), i.sin());
    let (cos_w, sin_w) = (argp.cos(), argp.sin());

    let rotate = |x: f64, y: f64| -> [f64; 3] {
        let x1 = x * cos_w - y * sin_w;
        let y1 = x * sin_w + y * cos_w;
        [x1 * cos_o - y1 * cos_i * sin_o, x1 * sin_o + y1 * cos_i * cos_o, y1 * sin_i]
    };

    (rotate(xp, yp), rotate(vxp, vyp))
}

/// Specific orbital energy (km^2/s^2).
#[inline]
pub fn specific_energy(r: [f64; 3], v: [f64; 3]) -> f64 {
    let rr = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
    let vv = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    vv / 2.0 - MU_EARTH / rr
}

/// Secular J2 rates: (raan_dot, argp_dot) in rad/s.
pub fn j2_rates(a: f64, e: f64, i: f64) -> (f64, f64) {
    let n = (MU_EARTH / (a * a * a)).sqrt();
    let p = a * (1.0 - e * e);
    let factor = 1.5 * J2 * n * (R_EARTH / p).powi(2);
    let raan_dot = -factor * i.cos();
    let argp_dot = 0.5 * factor * (5.0 * i.cos() * i.cos() - 1.0);
    (raan_dot, argp_dot)
}

/// Exponential upper-atmosphere drag semimajor-axis decay (km/s).
pub fn drag_decay_rate(a: f64) -> f64 {
    let altitude = a - R_EARTH;
    if altitude < 120.0 {
        return 4e-5;
    }
    let t = ((altitude - 200.0) / 800.0).clamp(0.0, 1.0);
    let scale_height = 60.0 + t * 90.0;
    3.2e-5 * (-(altitude - 250.0) / scale_height).exp()
}

/// Segment/sphere intersection used for laser line-of-sight occlusion.
pub fn segment_hits_sphere(p: [f64; 3], q: [f64; 3], radius: f64) -> bool {
    let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
    let a = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    if a < 1e-12 {
        return false;
    }
    let b = 2.0 * (p[0] * d[0] + p[1] * d[1] + p[2] * d[2]);
    let c = p[0] * p[0] + p[1] * p[1] + p[2] * p[2] - radius * radius;
    let disc = b * b - 4.0 * a * c;
    if disc <= 0.0 {
        return false;
    }
    let sd = disc.sqrt();
    let t1 = (-b - sd) / (2.0 * a);
    let t2 = (-b + sd) / (2.0 * a);
    let t_enter = 0.0f64.max(t1.min(t2));
    let t_exit = 1.0f64.min(t1.max(t2));
    if t_exit - t_enter > 0.02 {
        return true;
    }
    let mid = [p[0] + d[0] / 2.0, p[1] + d[1] / 2.0, p[2] + d[2] / 2.0];
    mid[0] * mid[0] + mid[1] * mid[1] + mid[2] * mid[2] < radius * radius
}

#[inline]
fn lcg(state: &mut u64) -> f64 {
    *state = state
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    ((*state >> 11) as f64) / ((1u64 << 53) as f64)
}

/// Zero-mean fragment velocity offsets: the cloud conserves linear momentum.
pub fn breakup_velocity_offsets(count: usize, seed: u64) -> Vec<[f64; 3]> {
    let mut state = seed;
    let mut offsets = Vec::with_capacity(count);
    let mut mean = [0.0f64; 3];
    for _ in 0..count {
        let z = lcg(&mut state) * 2.0 - 1.0;
        let phi = lcg(&mut state) * TAU;
        let ring = (1.0 - z * z).max(0.0).sqrt();
        let speed = 0.02 + lcg(&mut state) * 0.35;
        let offset = [ring * phi.cos() * speed, ring * phi.sin() * speed, z * speed];
        mean[0] += offset[0] / count as f64;
        mean[1] += offset[1] / count as f64;
        mean[2] += offset[2] / count as f64;
        offsets.push(offset);
    }
    for offset in offsets.iter_mut() {
        offset[0] -= mean[0];
        offset[1] -= mean[1];
        offset[2] -= mean[2];
    }
    offsets
}

// --------------------------- wasm C ABI ---------------------------

/// Allocate `count` f64 values for the wasm caller.
#[no_mangle]
pub extern "C" fn aether_alloc_f64(count: usize) -> *mut f64 {
    let mut buffer = vec![0.0f64; count];
    let ptr = buffer.as_mut_ptr();
    std::mem::forget(buffer);
    ptr
}

/// Free a buffer previously returned by `aether_alloc_f64`.
#[no_mangle]
pub extern "C" fn aether_dealloc_f64(ptr: *mut f64, count: usize) {
    if ptr.is_null() || count == 0 {
        return;
    }
    unsafe {
        let _ = Vec::from_raw_parts(ptr, count, count);
    }
}

/// Solve Kepler's equation for a single body.
#[no_mangle]
pub extern "C" fn aether_solve_kepler(mean_anomaly: f64, eccentricity: f64) -> f64 {
    solve_kepler(mean_anomaly, eccentricity)
}

/// Solve Kepler for `count` (mean anomaly, eccentricity) pairs.
#[no_mangle]
pub extern "C" fn aether_solve_kepler_batch(
    mean_ptr: *const f64,
    ecc_ptr: *const f64,
    out_ptr: *mut f64,
    count: usize,
) -> usize {
    if mean_ptr.is_null() || ecc_ptr.is_null() || out_ptr.is_null() || count == 0 {
        return 0;
    }
    unsafe {
        let means = std::slice::from_raw_parts(mean_ptr, count);
        let eccs = std::slice::from_raw_parts(ecc_ptr, count);
        let out = std::slice::from_raw_parts_mut(out_ptr, count);
        for k in 0..count {
            out[k] = solve_kepler(means[k], eccs[k]);
        }
    }
    count
}

/// J2 nodal precession rate (rad/s).
#[no_mangle]
pub extern "C" fn aether_j2_raan_rate(a: f64, e: f64, i: f64) -> f64 {
    j2_rates(a, e, i).0
}

/// J2 apsidal rotation rate (rad/s).
#[no_mangle]
pub extern "C" fn aether_j2_argp_rate(a: f64, e: f64, i: f64) -> f64 {
    j2_rates(a, e, i).1
}

/// Atmospheric drag semimajor-axis decay (km/s).
#[no_mangle]
pub extern "C" fn aether_drag_decay(a: f64) -> f64 {
    drag_decay_rate(a)
}

/// 1 when the segment is Earth-occluded, 0 otherwise.
#[no_mangle]
pub extern "C" fn aether_segment_occluded(
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    radius: f64,
) -> u32 {
    segment_hits_sphere([ax, ay, az], [bx, by, bz], radius) as u32
}

// --------------------------- tests ---------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kepler_solver_accuracy_below_1e9_radians() {
        let eccentricities = [0.0, 0.01, 0.2, 0.5, 0.8, 0.9, 0.97, 0.99];
        let anomalies = [0.0, 0.1, 1.0, std::f64::consts::PI, 4.2, TAU - 0.01];
        for &e in &eccentricities {
            for &m in &anomalies {
                let ea = solve_kepler(m, e);
                let residual = normalize_angle(ea - e * ea.sin()) - normalize_angle(m);
                let wrapped = (residual + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
                assert!(wrapped.abs() < 1e-9, "e={e} m={m} residual={wrapped}");
            }
        }
    }

    #[test]
    fn energy_is_conserved_along_an_orbit() {
        let (a, e, i, raan, argp) = (8000.0, 0.2, 0.6, 0.3, 1.1);
        let energy_at = |m: f64| {
            let (r, v) = state_from_elements(a, e, i, raan, argp, m);
            specific_energy(r, v)
        };
        let e0 = energy_at(0.3);
        for m in [0.0, 1.0, 2.5, 4.0, 6.0] {
            assert!((energy_at(m) - e0).abs() / e0.abs() < 1e-10);
        }
    }

    #[test]
    fn j2_precesses_raan_retrograde_for_prograde_orbits() {
        let (raan_dot, argp_dot) = j2_rates(R_EARTH + 550.0, 0.001, 0.9);
        assert!(raan_dot < 0.0, "raan should regress for prograde orbit");
        assert!(argp_dot.is_finite());
        let (raan_polar, _) = j2_rates(R_EARTH + 550.0, 0.001, std::f64::consts::FRAC_PI_2);
        assert!(raan_polar.abs() < 1e-12);
    }

    #[test]
    fn drag_decay_grows_toward_the_atmosphere() {
        let high = drag_decay_rate(R_EARTH + 800.0);
        let low = drag_decay_rate(R_EARTH + 300.0);
        assert!(low > high);
        assert!(high > 0.0);
    }

    #[test]
    fn ray_sphere_occlusion() {
        assert!(segment_hits_sphere([0.0, 7000.0, 0.0], [0.0, -7000.0, 0.0], R_EARTH));
        assert!(!segment_hits_sphere([7000.0, 7000.0, 0.0], [-7000.0, 7000.0, 0.0], R_EARTH));
        assert!(!segment_hits_sphere([-7000.0, 7000.0, 0.0], [7000.0, 7000.0, 0.0], R_EARTH));
    }

    #[test]
    fn breakup_offsets_conserve_momentum() {
        let offsets = breakup_velocity_offsets(512, 7);
        let mut sum = [0.0f64; 3];
        for o in &offsets {
            sum[0] += o[0];
            sum[1] += o[1];
            sum[2] += o[2];
        }
        assert!((sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt() < 1e-12);
    }

    #[test]
    fn wasm_batch_entrypoint_matches_scalar_solver() {
        let means = [0.0, 0.5, 2.0, 5.0];
        let eccs = [0.0, 0.1, 0.7, 0.93];
        let mut out = [0.0f64; 4];
        let written = aether_solve_kepler_batch(means.as_ptr(), eccs.as_ptr(), out.as_mut_ptr(), 4);
        assert_eq!(written, 4);
        for k in 0..4 {
            assert!((out[k] - solve_kepler(means[k], eccs[k])).abs() < 1e-15);
        }
    }
}

// =====================================================================
// Level 2 GNC extensions: symplectic integration, CR3BP, Lambert, attitude
// =====================================================================

#[inline]
fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// Stumpff C(z) with a series expansion near zero.
pub fn stumpff_c(z: f64) -> f64 {
    if z > 1e-8 {
        (1.0 - z.sqrt().cos()) / z
    } else if z < -1e-8 {
        ((-z).sqrt().cosh() - 1.0) / -z
    } else {
        0.5 - z / 24.0 + z * z / 720.0
    }
}

/// Stumpff S(z) with a series expansion near zero.
pub fn stumpff_s(z: f64) -> f64 {
    if z > 1e-8 {
        let s = z.sqrt();
        (s - s.sin()) / (s * s * s)
    } else if z < -1e-8 {
        let s = (-z).sqrt();
        (s.sinh() - s) / (s * s * s)
    } else {
        1.0 / 6.0 - z / 120.0 + z * z / 5040.0
    }
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn two_body_accel(r: [f64; 3], mu: f64) -> [f64; 3] {
    let rr = norm3(r).max(1e-9);
    let k = -mu / (rr * rr * rr);
    [r[0] * k, r[1] * k, r[2] * k]
}

/// One velocity-Verlet step in Cartesian two-body motion.
pub fn verlet_step(r: [f64; 3], v: [f64; 3], dt: f64, mu: f64) -> ([f64; 3], [f64; 3]) {
    let a0 = two_body_accel(r, mu);
    let r1 = [
        r[0] + v[0] * dt + 0.5 * a0[0] * dt * dt,
        r[1] + v[1] * dt + 0.5 * a0[1] * dt * dt,
        r[2] + v[2] * dt + 0.5 * a0[2] * dt * dt,
    ];
    let a1 = two_body_accel(r1, mu);
    let v1 = [
        v[0] + 0.5 * (a0[0] + a1[0]) * dt,
        v[1] + 0.5 * (a0[1] + a1[1]) * dt,
        v[2] + 0.5 * (a0[2] + a1[2]) * dt,
    ];
    (r1, v1)
}

/// One explicit Euler step (the drift baseline shown in the UI).
pub fn euler_step(r: [f64; 3], v: [f64; 3], dt: f64, mu: f64) -> ([f64; 3], [f64; 3]) {
    let a = two_body_accel(r, mu);
    (
        [r[0] + v[0] * dt, r[1] + v[1] * dt, r[2] + v[2] * dt],
        [v[0] + a[0] * dt, v[1] + a[1] * dt, v[2] + a[2] * dt],
    )
}

/// Relative energy drift for a circular orbit after `steps` steps.
pub fn energy_drift(a: f64, steps: usize, dt: f64, symplectic: bool) -> f64 {
    let v_circ = (MU_EARTH / a).sqrt();
    let mut r = [a, 0.0, 0.0];
    let mut v = [0.0, v_circ, 0.0];
    let energy = |r: [f64; 3], v: [f64; 3]| {
        0.5 * dot3(v, v) - MU_EARTH / norm3(r).max(1e-9)
    };
    let e0 = energy(r, v);
    for _ in 0..steps {
        let next = if symplectic { verlet_step(r, v, dt, MU_EARTH) } else { euler_step(r, v, dt, MU_EARTH) };
        r = next.0;
        v = next.1;
    }
    (energy(r, v) - e0) / e0.abs()
}

/// Classical 4th-order Runge-Kutta step for a general first-order system.
pub fn rk4_step<F: Fn(f64, &[f64]) -> Vec<f64>>(f: F, t: f64, y: &[f64], dt: f64) -> Vec<f64> {
    let k1 = f(t, y);
    let y2: Vec<f64> = y.iter().zip(&k1).map(|(v, k)| v + 0.5 * dt * k).collect();
    let k2 = f(t + dt / 2.0, &y2);
    let y3: Vec<f64> = y.iter().zip(&k2).map(|(v, k)| v + 0.5 * dt * k).collect();
    let k3 = f(t + dt / 2.0, &y3);
    let y4: Vec<f64> = y.iter().zip(&k3).map(|(v, k)| v + dt * k).collect();
    let k4 = f(t + dt, &y4);
    y.iter()
        .enumerate()
        .map(|(i, v)| v + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]))
        .collect()
}

/// CR3BP equations of motion in the Earth-Moon rotating frame.
pub fn cr3bp_derivative(y: &[f64], mu: f64) -> Vec<f64> {
    let (x, yy, z, vx, vy, vz) = (y[0], y[1], y[2], y[3], y[4], y[5]);
    let r1 = ((x + mu).powi(2) + yy * yy + z * z).sqrt().max(1e-9);
    let r2 = ((x - 1.0 + mu).powi(2) + yy * yy + z * z).sqrt().max(1e-9);
    let r1c = r1 * r1 * r1;
    let r2c = r2 * r2 * r2;
    vec![
        vx,
        vy,
        vz,
        2.0 * vy + x - (1.0 - mu) * (x + mu) / r1c - mu * (x - 1.0 + mu) / r2c,
        -2.0 * vx + yy - (1.0 - mu) * yy / r1c - mu * yy / r2c,
        -(1.0 - mu) * z / r1c - mu * z / r2c,
    ]
}

/// Jacobi constant of the CR3BP.
pub fn jacobi_constant(y: &[f64], mu: f64) -> f64 {
    let (x, yy, z, vx, vy, vz) = (y[0], y[1], y[2], y[3], y[4], y[5]);
    let r1 = ((x + mu).powi(2) + yy * yy + z * z).sqrt().max(1e-9);
    let r2 = ((x - 1.0 + mu).powi(2) + yy * yy + z * z).sqrt().max(1e-9);
    let omega = (x * x + yy * yy) / 2.0 + (1.0 - mu) / r1 + mu / r2;
    2.0 * omega - (vx * vx + vy * vy + vz * vz)
}

/// Universal-variable two-body propagation (km, km/s, seconds).
pub fn propagate_two_body(r0: [f64; 3], v0: [f64; 3], dt: f64, mu: f64) -> ([f64; 3], [f64; 3]) {
    let r0m = norm3(r0);
    let v0m = norm3(v0);
    let vr0 = dot3(r0, v0) / r0m;
    let alpha = 2.0 / r0m - v0m * v0m / mu;
    let sqrt_mu = mu.sqrt();
    let mut chi = if alpha > 1e-9 {
        sqrt_mu * dt * alpha
    } else {
        sqrt_mu * dt / r0m
    };
    let mut z = 0.0;
    let mut c = 0.5;
    let mut s = 1.0 / 6.0;
    for _ in 0..100 {
        z = alpha * chi * chi;
        c = stumpff_c(z);
        s = stumpff_s(z);
        let f = (r0m * vr0 / sqrt_mu) * chi * chi * c
            + (1.0 - alpha * r0m) * chi * chi * chi * s
            + r0m * chi
            - sqrt_mu * dt;
        let df = (r0m * vr0 / sqrt_mu) * chi * (1.0 - z * s)
            + (1.0 - alpha * r0m) * chi * chi * c
            + r0m;
        let delta = f / df;
        chi -= delta;
        if delta.abs() < 1e-11 {
            break;
        }
    }
    z = alpha * chi * chi;
    c = stumpff_c(z);
    s = stumpff_s(z);
    let f = 1.0 - (chi * chi / r0m) * c;
    let g = dt - (chi * chi * chi / sqrt_mu) * s;
    let r = [f * r0[0] + g * v0[0], f * r0[1] + g * v0[1], f * r0[2] + g * v0[2]];
    let r1m = norm3(r).max(1e-9);
    let fdot = (sqrt_mu / (r0m * r1m)) * (alpha * chi * chi * chi * s - chi);
    let gdot = 1.0 - (chi * chi / r1m) * c;
    let v = [
        fdot * r0[0] + gdot * v0[0],
        fdot * r0[1] + gdot * v0[1],
        fdot * r0[2] + gdot * v0[2],
    ];
    (r, v)
}

/// Universal-variable Lambert solver (returns departure and arrival velocities).
pub fn lambert(
    r1: [f64; 3],
    r2: [f64; 3],
    dt: f64,
    mu: f64,
    prograde: bool,
) -> Option<([f64; 3], [f64; 3])> {
    let r1m = norm3(r1);
    let r2m = norm3(r2);
    if r1m < 1.0 || r2m < 1.0 || dt <= 0.0 {
        return None;
    }
    let cos_theta = (dot3(r1, r2) / (r1m * r2m)).clamp(-1.0, 1.0);
    let mut theta = cos_theta.acos();
    let cross_z = r1[0] * r2[1] - r1[1] * r2[0];
    let is_short = if prograde { cross_z >= 0.0 } else { cross_z < 0.0 };
    if !is_short {
        theta = TAU - theta;
    }
    if (theta - std::f64::consts::PI).abs() < 1e-6 {
        return None;
    }
    let a_coef = theta.sin() * ((r1m * r2m) / (1.0 - cos_theta)).sqrt();
    let sqrt_mu = mu.sqrt();
    let y_of_z = |z: f64| -> f64 {
        let c = stumpff_c(z);
        let s = stumpff_s(z);
        r1m + r2m + a_coef * (z * s - 1.0) / c.sqrt()
    };
    let f_of_z = |z: f64| -> f64 {
        let y = y_of_z(z);
        if y < 0.0 {
            return f64::NAN;
        }
        let c = stumpff_c(z);
        let s = stumpff_s(z);
        (y / c).powf(1.5) * s + a_coef * y.sqrt() - sqrt_mu * dt
    };
    let mut lo = -4.0 * std::f64::consts::PI * std::f64::consts::PI;
    let mut hi = 4.0 * std::f64::consts::PI * std::f64::consts::PI;
    while y_of_z(lo) < 0.0 {
        lo += std::f64::consts::PI * std::f64::consts::PI / 2.0;
    }
    while hi > lo + 1e-6 && !(f_of_z(hi).is_finite() && y_of_z(hi).is_finite()) {
        hi *= 0.92;
    }
    let mut flo = f_of_z(lo);
    let fhi = f_of_z(hi);
    if !flo.is_finite() || !fhi.is_finite() || flo * fhi > 0.0 {
        return None;
    }
    let mut z = 0.0;
    for _ in 0..120 {
        z = (lo + hi) / 2.0;
        let fz = f_of_z(z);
        if !fz.is_finite() {
            hi = z;
            continue;
        }
        if fz.abs() < 1e-10 || hi - lo < 1e-11 {
            break;
        }
        if flo * fz <= 0.0 {
            hi = z;
        } else {
            lo = z;
            flo = fz;
        }
    }
    let y = y_of_z(z);
    if !(y > 0.0) {
        return None;
    }
    let f = 1.0 - y / r1m;
    let g = a_coef * (y / mu).sqrt();
    let gdot = 1.0 - y / r2m;
    if g.abs() < 1e-12 {
        return None;
    }
    let v1 = [(r2[0] - f * r1[0]) / g, (r2[1] - f * r1[1]) / g, (r2[2] - f * r1[2]) / g];
    let v2 = [(gdot * r2[0] - r1[0]) / g, (gdot * r2[1] - r1[1]) / g, (gdot * r2[2] - r1[2]) / g];
    Some((v1, v2))
}

/// Lyapunov function V = Â½ Ï‰áµ€IÏ‰ + kq[(1-q0)Â² + qváµ€qv].
pub fn lyapunov_energy(q: [f64; 4], omega: [f64; 3], inertia: [f64; 3], kq: f64) -> f64 {
    let qn = quat_normalize(q);
    let q0 = qn[0].abs();
    let qv2 = qn[1] * qn[1] + qn[2] * qn[2] + qn[3] * qn[3];
    let kinetic = 0.5 * (inertia[0] * omega[0] * omega[0] + inertia[1] * omega[1] * omega[1] + inertia[2] * omega[2] * omega[2]);
    kinetic + kq * ((1.0 - q0) * (1.0 - q0) + qv2)
}

pub fn quat_normalize(q: [f64; 4]) -> [f64; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt().max(1e-12);
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

fn quat_multiply(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

/// One rigid-body attitude step with gravity-gradient torque and quaternion feedback.
pub fn attitude_step(
    q: [f64; 4],
    omega: [f64; 3],
    dt: f64,
    inertia: [f64; 3],
    n: f64,
    kq: f64,
    kw: f64,
) -> ([f64; 4], [f64; 3]) {
    let qn = quat_normalize(q);
    let sign = if qn[0] < 0.0 { -1.0 } else { 1.0 };
    let qv = [qn[1] * sign, qn[2] * sign, qn[3] * sign];
    let w = qn[0];
    let (x, y, z) = (qn[1], qn[2], qn[3]);
    let rot = [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ];
    let nadir = [0.0, 0.0, -1.0];
    let o = [
        rot[0][0] * nadir[0] + rot[1][0] * nadir[1] + rot[2][0] * nadir[2],
        rot[0][1] * nadir[0] + rot[1][1] * nadir[1] + rot[2][1] * nadir[2],
        rot[0][2] * nadir[0] + rot[1][2] * nadir[1] + rot[2][2] * nadir[2],
    ];
    let io = [inertia[0] * o[0], inertia[1] * o[1], inertia[2] * o[2]];
    let gg = 3.0 * n * n;
    let tau_gg = [
        gg * (o[1] * io[2] - o[2] * io[1]),
        gg * (o[2] * io[0] - o[0] * io[2]),
        gg * (o[0] * io[1] - o[1] * io[0]),
    ];
    let torque = [
        tau_gg[0] - kq * qv[0] - kw * omega[0],
        tau_gg[1] - kq * qv[1] - kw * omega[1],
        tau_gg[2] - kq * qv[2] - kw * omega[2],
    ];
    let iw = [inertia[0] * omega[0], inertia[1] * omega[1], inertia[2] * omega[2]];
    let gyro = [
        omega[1] * iw[2] - omega[2] * iw[1],
        omega[2] * iw[0] - omega[0] * iw[2],
        omega[0] * iw[1] - omega[1] * iw[0],
    ];
    let omega_dot = [
        (torque[0] - gyro[0]) / inertia[0],
        (torque[1] - gyro[1]) / inertia[1],
        (torque[2] - gyro[2]) / inertia[2],
    ];
    let next_omega = [
        omega[0] + omega_dot[0] * dt,
        omega[1] + omega_dot[1] * dt,
        omega[2] + omega_dot[2] * dt,
    ];
    let q_dot = quat_multiply(qn, [0.0, next_omega[0], next_omega[1], next_omega[2]]);
    let next_q = quat_normalize([
        qn[0] + 0.5 * q_dot[0] * dt,
        qn[1] + 0.5 * q_dot[1] * dt,
        qn[2] + 0.5 * q_dot[2] * dt,
        qn[3] + 0.5 * q_dot[3] * dt,
    ]);
    (next_q, next_omega)
}

/// Exported wasm helper: relative energy drift for a circular orbit.
#[no_mangle]
pub extern "C" fn aether_energy_drift(a: f64, steps: u32, dt: f64, symplectic: u32) -> f64 {
    energy_drift(a, steps as usize, dt, symplectic != 0)
}

/// Exported wasm helper: CR3BP Jacobi constant.
#[no_mangle]
pub extern "C" fn aether_cr3bp_jacobi(
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    mu: f64,
) -> f64 {
    jacobi_constant(&[x, y, z, vx, vy, vz], mu)
}

// --------------------------- Level 2 tests ---------------------------

#[cfg(test)]
mod gnc_tests {
    use super::*;

    #[test]
    fn verlet_conserves_energy_below_1e8() {
        let drift = energy_drift(7000.0, 40000, 0.5, true);
        assert!(drift.abs() < 1e-8, "verlet drift {drift}");
    }

    #[test]
    fn euler_drifts_far_worse_than_verlet() {
        let verlet = energy_drift(7000.0, 4000, 0.5, true).abs();
        let euler = energy_drift(7000.0, 4000, 0.5, false).abs();
        assert!(euler > verlet * 100.0, "euler {euler} verlet {verlet}");
    }

    #[test]
    fn rk4_conserves_two_body_energy() {
        let mu = MU_EARTH;
        let rhs = |_t: f64, y: &[f64]| -> Vec<f64> {
            let a = two_body_accel([y[0], y[1], y[2]], mu);
            vec![y[3], y[4], y[5], a[0], a[1], a[2]]
        };
        let mut y = vec![7000.0, 0.0, 0.0, 0.0, 7.5459, 0.0];
        let energy = |y: &[f64]| 0.5 * (y[3] * y[3] + y[4] * y[4] + y[5] * y[5]) - mu / norm3([y[0], y[1], y[2]]);
        let e0 = energy(&y);
        let mut t = 0.0;
        for _ in 0..4000 {
            y = rk4_step(rhs, t, &y, 1.0);
            t += 1.0;
        }
        assert!(((energy(&y) - e0) / e0).abs() < 1e-10);
    }

    #[test]
    fn cr3bp_jacobi_constant_is_conserved_by_rk4() {
        let mu = 0.0121505856;
        let x0 = -mu + (R_EARTH + 200.0) / 384400.0;
        let vy = 10.8936 / (384400.0 / 375190.0) - x0;
        let mut y = vec![x0, 0.0, 0.0, 0.0, vy, 0.0];
        let c0 = jacobi_constant(&y, mu);
        let dt = 2e-5;
        let steps = 75000;
        for k in 0..steps {
            y = rk4_step(|_t, s| cr3bp_derivative(s, mu), k as f64 * dt, &y, dt);
        }
        let c1 = jacobi_constant(&y, mu);
        assert!(((c1 - c0) / c0).abs() < 1e-6, "jacobi drift {}", ((c1 - c0) / c0).abs());
    }

    #[test]
    fn universal_propagation_matches_circular_orbit() {
        let mu = MU_EARTH;
        let period = TAU * (7000.0f64.powi(3) / mu).sqrt();
        let (r, v) = propagate_two_body([7000.0, 0.0, 0.0], [0.0, (mu / 7000.0).sqrt(), 0.0], period, mu);
        assert!((r[0] - 7000.0).abs() < 1e-6);
        assert!(r[1].abs() < 1e-6);
        assert!((v[1] - (mu / 7000.0).sqrt()).abs() < 1e-9);
    }

    #[test]
    fn lambert_converges_to_the_target_position() {
        let mu = MU_EARTH;
        let r1 = [7000.0, 0.0, 0.0];
        let r2 = [0.0, 9000.0, 0.0];
        let dt = 2400.0;
        let solution = lambert(r1, r2, dt, mu, true);
        assert!(solution.is_some());
        if let Some((v1, _v2)) = solution {
            let (r, _v) = propagate_two_body(r1, v1, dt, mu);
            let err = ((r[0] - r2[0]).powi(2) + (r[1] - r2[1]).powi(2) + (r[2] - r2[2]).powi(2)).sqrt();
            assert!(err < 1e-4, "lambert position error {err}");
        }
    }

    #[test]
    fn stumpff_functions_are_continuous_at_zero() {
        assert!((stumpff_c(0.0) - 0.5).abs() < 1e-12);
        assert!((stumpff_s(0.0) - 1.0 / 6.0).abs() < 1e-12);
        assert!((stumpff_c(1e-9) - stumpff_c(0.0)).abs() < 1e-8);
    }

    #[test]
    fn lyapunov_energy_decreases_under_feedback() {
        let inertia = [1000.0, 900.0, 700.0];
        let angle = 0.3f64;
        let mut q = [angle.cos(), angle.sin() * 0.6, angle.sin() * 0.8, 0.0];
        let mut omega = [0.012, -0.008, 0.01];
        let v0 = lyapunov_energy(q, omega, inertia, 1.2);
        let mut prev = v0;
        let mut violations = 0;
        for _ in 0..3000 {
            let next = attitude_step(q, omega, 1.0, inertia, 0.0011, 1.2, 3.5);
            q = next.0;
            omega = next.1;
            let v = lyapunov_energy(q, omega, inertia, 1.2);
            if v > prev + 1e-9 {
                violations += 1;
            }
            prev = v;
        }
        assert_eq!(violations, 0);
        assert!(prev < v0 * 1e-4, "final {prev} initial {v0}");
    }
}

// ---------------- adaptive Dormand-Prince RK45 ----------------

const DP_C: [f64; 7] = [0.0, 1.0 / 5.0, 3.0 / 10.0, 4.0 / 5.0, 8.0 / 9.0, 1.0, 1.0];

/// One Dormand-Prince 5(4) step: returns the 5th-order state and the
/// tolerance-normalized error estimate.
pub fn dp_step<F: Fn(f64, &[f64]) -> Vec<f64>>(f: &F, t: f64, y: &[f64], dt: f64, tolerance: f64) -> (Vec<f64>, f64) {
    const A: [[f64; 6]; 7] = [
        [0.0; 6],
        [1.0 / 5.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [3.0 / 40.0, 9.0 / 40.0, 0.0, 0.0, 0.0, 0.0],
        [44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0, 0.0, 0.0, 0.0],
        [19372.0 / 6561.0, -25360.0 / 2187.0, 64448.0 / 6561.0, -212.0 / 729.0, 0.0, 0.0],
        [9017.0 / 3168.0, -355.0 / 33.0, 46732.0 / 5247.0, 49.0 / 176.0, -5103.0 / 18656.0, 0.0],
        [35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0],
    ];
    const B: [f64; 7] = [35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0, 0.0];
    const B_ERR: [f64; 7] = [
        35.0 / 384.0 - 5179.0 / 57600.0,
        0.0,
        500.0 / 1113.0 - 7571.0 / 16695.0,
        125.0 / 192.0 - 393.0 / 640.0,
        -2187.0 / 6784.0 + 92097.0 / 339200.0,
        11.0 / 84.0 - 187.0 / 2100.0,
        -1.0 / 40.0,
    ];
    let mut k: Vec<Vec<f64>> = Vec::with_capacity(7);
    for stage in 0..7 {
        let yi: Vec<f64> = y
            .iter()
            .enumerate()
            .map(|(j, value)| {
                let sum: f64 = (0..stage).map(|s| A[stage][s] * k[s][j]).sum();
                value + dt * sum
            })
            .collect();
        k.push(f(t + DP_C[stage] * dt, &yi));
    }
    let n = y.len();
    let mut next = vec![0.0f64; n];
    let mut error_sq = 0.0;
    for j in 0..n {
        let mut sum5 = 0.0;
        let mut sum_err = 0.0;
        for s in 0..7 {
            sum5 += B[s] * k[s][j];
            sum_err += B_ERR[s] * k[s][j];
        }
        next[j] = y[j] + dt * sum5;
        let scale = tolerance * (1.0 + y[j].abs());
        error_sq += ((dt * sum_err) / scale).powi(2);
    }
    (next, (error_sq / n as f64).sqrt())
}

pub struct Rk45Outcome {
    pub y: Vec<f64>,
    pub steps: usize,
    pub rejected: usize,
}

/// Adaptive Dormand-Prince integration from t0 to t1 (t1 > t0).
pub fn integrate_rk45<F: Fn(f64, &[f64]) -> Vec<f64>>(
    f: F,
    y0: &[f64],
    t0: f64,
    t1: f64,
    tolerance: f64,
    max_step: f64,
) -> Rk45Outcome {
    let mut t = t0;
    let mut y = y0.to_vec();
    let mut dt = max_step.min(t1 - t0).max(1e-12);
    let mut steps = 0usize;
    let mut rejected = 0usize;
    while t < t1 - 1e-14 && steps < 500_000 {
        if t + dt > t1 {
            dt = t1 - t;
        }
        let (candidate, error) = dp_step(&f, t, &y, dt, tolerance);
        steps += 1;
        if error > 1.0 {
            rejected += 1;
            dt *= (0.9 * error.powf(-0.2)).clamp(0.2, 0.5);
            if dt < 1e-12 {
                break;
            }
            continue;
        }
        t += dt;
        y = candidate;
        let factor = (0.9 * error.max(1e-12).powf(-0.2)).clamp(0.2, 5.0);
        dt = (dt * factor).min(max_step);
    }
    Rk45Outcome { y, steps, rejected }
}

/// Exported wasm helper: integrate a CR3BP state in place with adaptive RK45.
#[no_mangle]
pub extern "C" fn aether_rk45_cr3bp(y_ptr: *mut f64, t_end: f64, tolerance: f64, max_step: f64) -> u32 {
    if y_ptr.is_null() {
        return 0;
    }
    let y0 = unsafe { std::slice::from_raw_parts(y_ptr, 6).to_vec() };
    let outcome = integrate_rk45(
        |_t, y| cr3bp_derivative(y, 0.0121505856),
        &y0,
        0.0,
        t_end,
        tolerance,
        max_step,
    );
    unsafe { std::slice::from_raw_parts_mut(y_ptr, 6).copy_from_slice(&outcome.y) };
    outcome.steps as u32
}

#[cfg(test)]
mod adaptive_tests {
    use super::*;

    fn cr3bp_initial() -> Vec<f64> {
        let mu = 0.0121505856;
        let x0 = -mu + (R_EARTH + 200.0) / 384400.0;
        let vy = 10.8936 / (384400.0 / 375190.0) - x0;
        vec![x0, 0.0, 0.0, 0.0, vy, 0.0]
    }

    #[test]
    fn rk45_conserves_the_jacobi_constant() {
        let mu = 0.0121505856;
        let y0 = cr3bp_initial();
        let c0 = jacobi_constant(&y0, mu);
        let result = integrate_rk45(|_t, y| cr3bp_derivative(y, mu), &y0, 0.0, 1.5, 1e-10, 0.01);
        let c1 = jacobi_constant(&result.y, mu);
        assert!(((c1 - c0) / c0).abs() < 1e-8, "jacobi drift {}", ((c1 - c0) / c0).abs());
        assert!(result.steps > 10);
    }

    #[test]
    fn rk45_tighter_tolerance_takes_more_steps() {
        let mu = 0.0121505856;
        let y0 = cr3bp_initial();
        let loose = integrate_rk45(|_t, y| cr3bp_derivative(y, mu), &y0, 0.0, 0.5, 1e-6, 0.05);
        let tight = integrate_rk45(|_t, y| cr3bp_derivative(y, mu), &y0, 0.0, 0.5, 1e-11, 0.05);
        assert!(tight.steps >= loose.steps, "tight {} loose {}", tight.steps, loose.steps);
    }

    #[test]
    fn dp_step_is_far_more_accurate_than_euler() {
        // y' = y, exact y(t) = e^t
        let f = |_t: f64, y: &[f64]| vec![y[0]];
        let (rk, _) = dp_step(&f, 0.0, &[1.0], 1.0, 1e-9);
        let euler = 1.0 + 1.0;
        let exact = std::f64::consts::E;
        assert!((rk[0] - exact).abs() < (euler - exact).abs() * 1e-3);
    }
}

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

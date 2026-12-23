//! RTN conjunction screening and avoidance kernels (Rust parity surface).
//!
//! Mirrors src/sim/rtnConjunction.ts against
//! shared/rtn-conjunction-vectors.json: the instantaneous RTN frame with the
//! transport-theorem relative velocity, Brent TCA on SGP4/SDP4 arcs, 3D B-plane
//! covariance projection with Gauss-Legendre collision probability, and a
//! minimum-delta-v Clohessy-Wiltshire avoidance burn.
//!
//! Units: km, km/s, s, rad.

use crate::sgp4::Vec3;

/// Earth rotation rate used by the transport theorem, rad/s.
pub const EARTH_ROTATION_RAD_S: f64 = 7.292115e-5;

const QUADRATURE_ORDER: usize = 32;

#[derive(Clone, Copy, Debug, Default)]
pub struct TcaResult {
    pub tca_s: f64,
    pub miss_km: f64,
    pub relative_velocity_km_s: [f64; 3],
    pub iterations: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BPlane {
    pub xi_km: f64,
    pub zeta_km: f64,
    pub miss_km: f64,
    pub covariance: [f64; 3],
    pub major_sigma_km: f64,
    pub minor_sigma_km: f64,
    pub angle_rad: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CwBurn {
    pub lead_s: f64,
    pub delta_v_km_s: [f64; 3],
    pub delta_v_magnitude_km_s: f64,
    pub miss_before_km: f64,
    pub miss_after_km: f64,
    pub probability_before: f64,
    pub probability_after: f64,
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z }
}

fn scale(a: Vec3, s: f64) -> Vec3 {
    Vec3 { x: a.x * s, y: a.y * s, z: a.z * s }
}

fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

fn unit(a: Vec3) -> Vec3 {
    let n = norm(a);
    if n > 1e-12 {
        scale(a, 1.0 / n)
    } else {
        Vec3::default()
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn to_arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// Instantaneous orthonormal RTN basis: R = r/|r|, N = r x v, T = N x R.
pub fn rtn_basis(r: Vec3, v: Vec3) -> (Vec3, Vec3, Vec3) {
    let radial = unit(r);
    let normal = unit(cross(r, v));
    let transverse = cross(normal, radial);
    (radial, transverse, normal)
}

/// Express an ECI vector in the RTN frame.
pub fn eci_to_rtn(basis: (Vec3, Vec3, Vec3), vector: Vec3) -> [f64; 3] {
    [dot(vector, basis.0), dot(vector, basis.1), dot(vector, basis.2)]
}

/// Relative state in the rotating RTN frame (transport theorem).
pub fn relative_rtn_state(r: Vec3, v: Vec3, delta_r: Vec3, delta_v: Vec3, omega_rad_s: f64) -> ([f64; 3], [f64; 3]) {
    let basis = rtn_basis(r, v);
    let transported = Vec3 {
        x: delta_v.x + omega_rad_s * delta_r.y,
        y: delta_v.y - omega_rad_s * delta_r.x,
        z: delta_v.z,
    };
    (eci_to_rtn(basis, delta_r), eci_to_rtn(basis, transported))
}

/// Brent root finding on a bracketed continuous function.
pub fn brent_root<F: FnMut(f64) -> f64>(mut f: F, lo: f64, hi: f64, tolerance: f64, max_iterations: usize) -> (f64, f64, usize) {
    let (mut a, mut b) = (lo, hi);
    let (mut fa, mut fb) = (f(a), f(b));
    if fa * fb > 0.0 {
        return if fa == 0.0 { (a, fa, 0) } else { (f64::NAN, fb, 0) };
    }
    if fa.abs() < fb.abs() {
        std::mem::swap(&mut a, &mut b);
        std::mem::swap(&mut fa, &mut fb);
    }
    let mut c = a;
    let mut fc = fa;
    let mut d = b - a;
    let mut e = d;
    for iteration in 1..=max_iterations {
        if fb.abs() < tolerance || (b - a).abs() < tolerance {
            return (b, fb, iteration);
        }
        if fb * fc > 0.0 {
            c = a;
            fc = fa;
            d = b - a;
            e = d;
        }
        if fc.abs() < fb.abs() {
            let (old_b, old_c) = (b, c);
            a = old_b;
            b = old_c;
            c = old_b;
            let (old_fb, old_fc) = (fb, fc);
            fa = old_fb;
            fb = old_fc;
            fc = old_fb;
        }
        let tol = 1e-12 * b.abs() + tolerance;
        let m = 0.5 * (c - b);
        if m.abs() <= tol {
            return (b, fb, iteration);
        }
        if e.abs() >= tol && fa.abs() > fb.abs() {
            let s = fb / fa;
            let (p, q);
            if a == c {
                let p_local = 2.0 * m * s;
                let q_local = 1.0 - s;
                p = p_local;
                q = q_local;
            } else {
                let qa = fa / fc;
                let r = fb / fc;
                let p_local = s * (2.0 * m * qa * (qa - r) - (b - a) * (r - 1.0));
                let q_local = (qa - 1.0) * (r - 1.0) * (s - 1.0);
                p = p_local;
                q = q_local;
            }
            let (p, q) = if p > 0.0 { (p, -q) } else { (p, q) };
            let p = p.abs();
            if 2.0 * p < (3.0 * m * q - (tol * q).abs()).min((e * q).abs()) {
                e = d;
                d = p / q;
            } else {
                d = m;
                e = m;
            }
        } else {
            d = m;
            e = m;
        }
        a = b;
        fa = fb;
        b += if d.abs() > tol { d } else if m > 0.0 { tol } else { -tol };
        fb = f(b);
    }
    (b, fb, max_iterations)
}

/// Refine TCA between two propagators via the range-rate root.
pub fn refine_tca<A, B>(mut a: A, mut b: B, lo: f64, hi: f64, samples: usize) -> Option<TcaResult>
where
    A: FnMut(f64) -> Option<(Vec3, Vec3)>,
    B: FnMut(f64) -> Option<(Vec3, Vec3)>,
{
    let range_rate = |time_s: f64, a: &mut A, b: &mut B| -> f64 {
        match (a(time_s), b(time_s)) {
            (Some((ra, va)), Some((rb, vb))) => {
                let dr = sub(rb, ra);
                let dv = sub(vb, va);
                let range = norm(dr);
                if range > 1e-12 {
                    dot(dr, dv) / range
                } else {
                    0.0
                }
            }
            _ => f64::NAN,
        }
    };
    let step = (hi - lo) / samples as f64;
    let mut bracket = None;
    let mut previous = range_rate(lo, &mut a, &mut b);
    for index in 1..=samples {
        let time_s = lo + index as f64 * step;
        let value = range_rate(time_s, &mut a, &mut b);
        if previous.is_finite() && value.is_finite() && previous < 0.0 && value >= 0.0 {
            bracket = Some((time_s - step, time_s));
            break;
        }
        previous = value;
    }
    let (bracket_lo, bracket_hi) = bracket?;
    let (root, _, iterations) = brent_root(
        |time_s| range_rate(time_s, &mut a, &mut b),
        bracket_lo,
        bracket_hi,
        1e-9,
        80,
    );
    if !root.is_finite() {
        return None;
    }
    let (sa_r, sa_v) = a(root)?;
    let (sb_r, sb_v) = b(root)?;
    let dr = sub(sb_r, sa_r);
    let dv = sub(sb_v, sa_v);
    Some(TcaResult { tca_s: root, miss_km: norm(dr), relative_velocity_km_s: to_arr(dv), iterations })
}

/// Gauss-Legendre nodes and weights on [-1, 1] via Newton on Legendre P_n.
pub fn gauss_legendre(n: usize) -> (Vec<f64>, Vec<f64>) {
    let mut nodes = vec![0.0; n];
    let mut weights = vec![0.0; n];
    for i in 0..n {
        let mut x = (std::f64::consts::PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        for _ in 0..20 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n {
                let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
                p0 = p1;
                p1 = p2;
            }
            let derivative = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let next = x - p1 / derivative;
            if (next - x).abs() < 1e-15 {
                x = next;
                break;
            }
            x = next;
        }
        let (mut p0, mut p1) = (1.0, x);
        for k in 2..=n {
            let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
            p0 = p1;
            p1 = p2;
        }
        let derivative = n as f64 * (x * p1 - p0) / (x * x - 1.0);
        nodes[i] = x;
        weights[i] = 2.0 / ((1.0 - x * x) * derivative * derivative);
    }
    (nodes, weights)
}

/// 2D Gaussian collision probability over the hard-body disk (Gauss-Legendre).
pub fn collision_probability(xi_km: f64, zeta_km: f64, covariance: [f64; 3], hard_body_km: f64) -> f64 {
    let [cxx, cxz, czz] = covariance;
    let determinant = cxx * czz - cxz * cxz;
    if !(determinant > 0.0) || hard_body_km <= 0.0 {
        return 0.0;
    }
    let inv = [czz / determinant, -cxz / determinant, cxx / determinant];
    let density = |x: f64, z: f64| {
        let dx = x - xi_km;
        let dz = z - zeta_km;
        let quadratic = inv[0] * dx * dx + 2.0 * inv[1] * dx * dz + inv[2] * dz * dz;
        (-0.5 * quadratic).exp() / (2.0 * std::f64::consts::PI * determinant.sqrt())
    };
    let (nodes, weights) = gauss_legendre(QUADRATURE_ORDER);
    let mut total = 0.0;
    for (i, node_r) in nodes.iter().enumerate() {
        let rho = 0.5 * hard_body_km * (node_r + 1.0);
        let wr = 0.5 * hard_body_km * weights[i];
        for (j, node_phi) in nodes.iter().enumerate() {
            let phi = std::f64::consts::PI * (node_phi + 1.0);
            total += wr * std::f64::consts::PI * weights[j] * rho * density(rho * phi.cos(), rho * phi.sin());
        }
    }
    total
}

/// Project the combined covariance onto the B-plane perpendicular to v_rel.
pub fn project_b_plane(relative_position_km: Vec3, relative_velocity_km_s: Vec3, covariance_a: [[f64; 3]; 3], covariance_b: [[f64; 3]; 3]) -> BPlane {
    let speed = norm(relative_velocity_km_s);
    let velocity_hat = if speed > 1e-9 { scale(relative_velocity_km_s, 1.0 / speed) } else { unit(relative_position_km) };
    let mut xi_axis = unit(cross(relative_position_km, relative_velocity_km_s));
    if norm(xi_axis) < 1e-9 {
        let fallback = if velocity_hat.z.abs() < 0.9 { Vec3 { x: 0.0, y: 0.0, z: 1.0 } } else { Vec3 { x: 1.0, y: 0.0, z: 0.0 } };
        xi_axis = unit(cross(velocity_hat, fallback));
    }
    let zeta_axis = unit(cross(velocity_hat, xi_axis));
    let miss_perp = sub(relative_position_km, scale(velocity_hat, dot(relative_position_km, velocity_hat)));
    let mut combined = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            combined[i][j] = covariance_a[i][j] + covariance_b[i][j];
        }
    }
    let project = |axis: Vec3| -> Vec3 {
        Vec3 {
            x: axis.x * combined[0][0] + axis.y * combined[1][0] + axis.z * combined[2][0],
            y: axis.x * combined[0][1] + axis.y * combined[1][1] + axis.z * combined[2][1],
            z: axis.x * combined[0][2] + axis.y * combined[1][2] + axis.z * combined[2][2],
        }
    };
    let row_xi = project(xi_axis);
    let row_zeta = project(zeta_axis);
    let cxx = dot(row_xi, xi_axis);
    let cxz = dot(row_xi, zeta_axis);
    let czz = dot(row_zeta, zeta_axis);
    let trace = cxx + czz;
    let discriminant = (((cxx - czz) / 2.0).powi(2) + cxz * cxz).max(0.0).sqrt();
    BPlane {
        xi_km: dot(miss_perp, xi_axis),
        zeta_km: dot(miss_perp, zeta_axis),
        miss_km: norm(miss_perp),
        covariance: [cxx, cxz, czz],
        major_sigma_km: (trace / 2.0 + discriminant).max(0.0).sqrt(),
        minor_sigma_km: (trace / 2.0 - discriminant).max(0.0).sqrt(),
        angle_rad: 0.5 * (2.0 * cxz).atan2(cxx - czz),
    }
}

/// Rotate diagonal RTN 1-sigma uncertainties into an ECI 3x3 covariance.
pub fn covariance_eci_km2(sigma_rtn_km: [f64; 3], r: Vec3, v: Vec3) -> [[f64; 3]; 3] {
    let (radial, transverse, normal) = rtn_basis(r, v);
    let axes = [radial, transverse, normal];
    let mut covariance = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut sum = 0.0;
            for k in 0..3 {
                let axis = to_arr(axes[k]);
                sum += axis[i] * sigma_rtn_km[k] * sigma_rtn_km[k] * axis[j];
            }
            covariance[i][j] = sum;
        }
    }
    covariance
}

/// Clohessy-Wiltshire state transition matrix (RTN, circular orbit).
pub fn cw_state_transition(dt_s: f64, mean_motion_rad_s: f64) -> [[f64; 6]; 6] {
    let n = mean_motion_rad_s;
    let nt = n * dt_s;
    let c = nt.cos();
    let s = nt.sin();
    [
        [4.0 - 3.0 * c, 0.0, 0.0, s / n, 2.0 * (1.0 - c) / n, 0.0],
        [6.0 * (s - nt), 1.0, 0.0, -2.0 * (1.0 - c) / n, (4.0 * s - 3.0 * nt) / n, 0.0],
        [0.0, 0.0, c, 0.0, 0.0, s / n],
        [3.0 * n * s, 0.0, 0.0, c, 2.0 * s, 0.0],
        [6.0 * n * (c - 1.0), 0.0, 0.0, -2.0 * s, 4.0 * c - 3.0, 0.0],
        [0.0, 0.0, -n * s, 0.0, 0.0, c],
    ]
}

fn inverse3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let (a, b, c) = (m[0][0], m[0][1], m[0][2]);
    let (d, e, f) = (m[1][0], m[1][1], m[1][2]);
    let (g, h, i) = (m[2][0], m[2][1], m[2][2]);
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    if det.abs() < 1e-18 {
        return [[0.0; 3]; 3];
    }
    [
        [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
        [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
        [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
    ]
}

/// Minimum-norm impulsive CAM in the CW model for a target miss distance.
pub fn plan_cw_avoidance(
    relative_position_km: [f64; 3],
    relative_velocity_km_s: [f64; 3],
    mean_motion_rad_s: f64,
    lead_s: f64,
    target_miss_km: f64,
    covariance: [f64; 3],
    hard_body_km: f64,
) -> CwBurn {
    let stm = cw_state_transition(lead_s, mean_motion_rad_s);
    let mut phi_rr = [[0.0; 3]; 3];
    let mut phi_rv = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            phi_rr[i][j] = stm[i][j];
            phi_rv[i][j] = stm[i][3 + j];
        }
    }
    let state = [relative_position_km[0], relative_position_km[1], relative_position_km[2], relative_velocity_km_s[0], relative_velocity_km_s[1], relative_velocity_km_s[2]];
    let mut miss0 = [0.0; 3];
    for i in 0..3 {
        for j in 0..3 {
            miss0[i] += phi_rr[i][j] * state[j] + phi_rv[i][j] * state[3 + j];
        }
    }
    let miss0_norm = norm3(miss0);
    let mut gram = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            for k in 0..3 {
                gram[i][j] += phi_rv[i][k] * phi_rv[j][k];
            }
        }
    }
    let gram_inverse = inverse3(gram);
    let shift = if miss0_norm >= target_miss_km {
        [0.0; 3]
    } else {
        scale3(miss0, (target_miss_km - miss0_norm) / miss0_norm.max(1e-9))
    };
    let mut lambda = [0.0; 3];
    for i in 0..3 {
        for j in 0..3 {
            lambda[i] += gram_inverse[i][j] * shift[j];
        }
    }
    let mut delta_v = [0.0; 3];
    for i in 0..3 {
        for k in 0..3 {
            delta_v[i] += phi_rv[k][i] * lambda[k];
        }
    }
    let mut miss1 = [0.0; 3];
    for i in 0..3 {
        miss1[i] = miss0[i] + phi_rv[i][0] * delta_v[0] + phi_rv[i][1] * delta_v[1] + phi_rv[i][2] * delta_v[2];
    }
    CwBurn {
        lead_s,
        delta_v_km_s: delta_v,
        delta_v_magnitude_km_s: norm3(delta_v),
        miss_before_km: miss0_norm,
        miss_after_km: norm3(miss1),
        probability_before: collision_probability(miss0[2], miss0[0], covariance, hard_body_km),
        probability_after: collision_probability(miss1[2], miss1[0], covariance, hard_body_km),
    }
}

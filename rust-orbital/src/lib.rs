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

pub mod sgp4;
pub mod rtn_conjunction;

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

// ----------------------- 6-DOF powered descent kernels -----------------------

/// Standard gravity (m/s^2) for specific-impulse mass flow.
pub const DESCENT_G0: f64 = 9.80665;

/// Damped lateral propellant-slosh model.
#[derive(Clone, Copy, Debug)]
pub struct SloshModel {
    pub frequency_rad_s: f64,
    pub damping_ratio: f64,
    pub mass_fraction: f64,
    pub lever_m: f64,
    pub active_damping_gain: f64,
}

/// Rigid-body plant used by the 6-DOF descent kernels.
#[derive(Clone, Copy, Debug)]
pub struct DescentPlant {
    pub inertia: [f64; 3],
    pub gimbal_lever_m: f64,
    pub isp_s: f64,
    pub gravity: f64,
    pub dry_mass_kg: f64,
    pub torque_max_nm: f64,
    pub slosh: SloshModel,
}

/// Unit dual quaternion: rotation plus translation.
#[derive(Clone, Copy, Debug)]
pub struct DualQuat {
    pub real: [f64; 4],
    pub dual: [f64; 4],
}

/// Terrain keep-out volume from the LiDAR/DEM hazard map.
#[derive(Clone, Copy, Debug)]
pub enum TerrainHazard {
    Cylinder { center_xy: [f64; 2], radius_m: f64, top_m: f64 },
    Cone { center_xy: [f64; 2], base_radius_m: f64, height_m: f64, slope: f64 },
}

pub fn quat_conjugate(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

pub fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let qn = quat_normalize(q);
    let (w, x, y, z) = (qn[0], qn[1], qn[2], qn[3]);
    let tx = 2.0 * (y * v[2] - z * v[1]);
    let ty = 2.0 * (z * v[0] - x * v[2]);
    let tz = 2.0 * (x * v[1] - y * v[0]);
    [
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    ]
}

pub fn quat_from_rotation_vector(rv: [f64; 3]) -> [f64; 4] {
    let angle = (rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]).sqrt();
    if angle < 1e-12 {
        return quat_normalize([1.0, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]]);
    }
    let half = 0.5 * angle;
    let s = half.sin() / angle;
    [half.cos(), rv[0] * s, rv[1] * s, rv[2] * s]
}

pub fn quat_from_vertical(direction: [f64; 3]) -> [f64; 4] {
    let n = norm3(direction);
    if n < 1e-12 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let d = [direction[0] / n, direction[1] / n, direction[2] / n];
    let dot = d[2].clamp(-1.0, 1.0);
    if dot > 1.0 - 1e-12 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    if dot < -1.0 + 1e-12 {
        return [0.0, 1.0, 0.0, 0.0];
    }
    let axis = [-d[1], d[0], 0.0];
    let axis_norm = norm3(axis);
    let angle = dot.acos();
    let s = (0.5 * angle).sin() / axis_norm;
    quat_normalize([(0.5 * angle).cos(), axis[0] * s, axis[1] * s, axis[2] * s])
}

pub fn quat_tilt_cos(q: [f64; 4]) -> f64 {
    let qn = quat_normalize(q);
    1.0 - 2.0 * (qn[1] * qn[1] + qn[2] * qn[2])
}

pub fn dual_quat_from_pose(q: [f64; 4], translation: [f64; 3]) -> DualQuat {
    let real = quat_normalize(q);
    let half_t = [0.0, 0.5 * translation[0], 0.5 * translation[1], 0.5 * translation[2]];
    DualQuat { real, dual: quat_multiply(half_t, real) }
}

pub fn dual_quat_multiply(a: DualQuat, b: DualQuat) -> DualQuat {
    let first = quat_multiply(a.real, b.dual);
    let second = quat_multiply(a.dual, b.real);
    DualQuat {
        real: quat_multiply(a.real, b.real),
        dual: [first[0] + second[0], first[1] + second[1], first[2] + second[2], first[3] + second[3]],
    }
}

pub fn dual_quat_normalize(dq: DualQuat) -> DualQuat {
    let n = (dq.real[0] * dq.real[0] + dq.real[1] * dq.real[1] + dq.real[2] * dq.real[2] + dq.real[3] * dq.real[3]).sqrt().max(1e-12);
    let real = [dq.real[0] / n, dq.real[1] / n, dq.real[2] / n, dq.real[3] / n];
    let dot = real[0] * dq.dual[0] + real[1] * dq.dual[1] + real[2] * dq.dual[2] + real[3] * dq.dual[3];
    let dual = [
        (dq.dual[0] - dot * real[0]) / n,
        (dq.dual[1] - dot * real[1]) / n,
        (dq.dual[2] - dot * real[2]) / n,
        (dq.dual[3] - dot * real[3]) / n,
    ];
    DualQuat { real, dual }
}

pub fn dual_quat_to_pose(dq: DualQuat) -> ([f64; 4], [f64; 3]) {
    let unit = dual_quat_normalize(dq);
    let translation = quat_multiply(unit.dual, quat_conjugate(unit.real));
    (unit.real, [2.0 * translation[1], 2.0 * translation[2], 2.0 * translation[3]])
}

pub fn dual_quat_transform_point(dq: DualQuat, point: [f64; 3]) -> [f64; 3] {
    let (attitude, position) = dual_quat_to_pose(dq);
    let rotated = quat_rotate(attitude, point);
    [rotated[0] + position[0], rotated[1] + position[1], rotated[2] + position[2]]
}

pub fn dual_quat_pose_error(a: DualQuat, b: DualQuat) -> ([f64; 3], f64) {
    let inverse_a = DualQuat { real: quat_conjugate(a.real), dual: quat_conjugate(a.dual) };
    let relative = dual_quat_normalize(dual_quat_multiply(inverse_a, b));
    let translation = quat_multiply(relative.dual, quat_conjugate(relative.real));
    let w = relative.real[0].abs().min(1.0);
    ([2.0 * translation[1], 2.0 * translation[2], 2.0 * translation[3]], 2.0 * w.acos())
}

pub fn hazard_clearance(position: [f64; 3], hazard: TerrainHazard) -> f64 {
    match hazard {
        TerrainHazard::Cylinder { center_xy, radius_m, top_m } => {
            if position[2] > top_m {
                return f64::INFINITY;
            }
            ((position[0] - center_xy[0]).hypot(position[1] - center_xy[1])) - radius_m
        }
        TerrainHazard::Cone { center_xy, base_radius_m, height_m, slope } => {
            if position[2] > height_m {
                return f64::INFINITY;
            }
            let local_radius = base_radius_m + (height_m - position[2]) * slope;
            ((position[0] - center_xy[0]).hypot(position[1] - center_xy[1])) - local_radius
        }
    }
}

pub fn min_hazard_clearance(position: [f64; 3], hazards: &[TerrainHazard]) -> f64 {
    let mut best = f64::INFINITY;
    for hazard in hazards {
        best = best.min(hazard_clearance(position, *hazard));
    }
    best
}

pub fn hazard_gradient(position: [f64; 3], hazard: TerrainHazard) -> [f64; 3] {
    let (center, slope) = match hazard {
        TerrainHazard::Cylinder { center_xy, .. } => (center_xy, 0.0),
        TerrainHazard::Cone { center_xy, slope, .. } => (center_xy, slope),
    };
    let dx = position[0] - center[0];
    let dy = position[1] - center[1];
    let lateral = dx.hypot(dy);
    let (nx, ny) = if lateral > 1e-9 { (dx / lateral, dy / lateral) } else { (1.0, 0.0) };
    [nx, ny, slope]
}

pub fn project_hazard(position: [f64; 3], hazard: TerrainHazard, margin_m: f64) -> [f64; 3] {
    let clearance = hazard_clearance(position, hazard) - margin_m;
    if !(clearance < 0.0) || !clearance.is_finite() {
        return position;
    }
    let gradient = hazard_gradient(position, hazard);
    let norm_sq = gradient[0] * gradient[0] + gradient[1] * gradient[1] + gradient[2] * gradient[2];
    if norm_sq < 1e-18 {
        return position;
    }
    let step = -clearance / norm_sq;
    [position[0] + step * gradient[0], position[1] + step * gradient[1], position[2] + step * gradient[2]]
}

pub fn project_hazards(position: [f64; 3], hazards: &[TerrainHazard], margin_m: f64) -> [f64; 3] {
    let mut projected = position;
    for _sweep in 0..2 {
        for hazard in hazards {
            projected = project_hazard(projected, *hazard, margin_m);
        }
    }
    projected
}

pub fn slosh_step(state: [f64; 4], lateral_accel: [f64; 2], h: f64, model: &SloshModel) -> [f64; 4] {
    let w = model.frequency_rad_s;
    let zeta = model.damping_ratio;
    let wd = w * (1.0 - zeta * zeta).max(1e-12).sqrt();
    let decay = (-zeta * w * h).exp();
    let cos = (wd * h).cos();
    let sin = (wd * h).sin();
    let a00 = decay * (cos + (zeta * w * sin) / wd);
    let a01 = decay * (sin / wd);
    let a10 = -decay * ((w * w * sin) / wd);
    let a11 = decay * (cos - (zeta * w * sin) / wd);
    let mut out = [0.0; 4];
    for axis in 0..2 {
        let steady = -lateral_accel[axis] / (w * w);
        let d0 = state[axis] - steady;
        let d1 = state[2 + axis];
        out[axis] = steady + a00 * d0 + a01 * d1;
        out[2 + axis] = a10 * d0 + a11 * d1;
    }
    out
}

pub fn rigid_body_derivative(x: &[f64; 18], c: &[f64; 7], plant: &DescentPlant) -> [f64; 18] {
    let q = quat_normalize([x[6], x[7], x[8], x[9]]);
    let w = [x[10], x[11], x[12]];
    let mass = x[13];
    let u = [c[0], c[1], c[2]];
    let gamma = c[3];
    let tau_rcs = [c[4], c[5], c[6]];
    let inertia = plant.inertia;
    let slosh = plant.slosh;

    let thrust_body = [mass * u[0], mass * u[1], mass * u[2]];
    let tau_gimbal = [plant.gimbal_lever_m * thrust_body[1], -plant.gimbal_lever_m * thrust_body[0], 0.0];
    let slosh_mass = slosh.mass_fraction * (mass - plant.dry_mass_kg).max(0.0);
    let ks = slosh_mass * slosh.frequency_rad_s * slosh.frequency_rad_s;
    let force_slosh = [ks * x[14], ks * x[15], 0.0];
    let tau_slosh = [
        -slosh.lever_m * force_slosh[1] - slosh.active_damping_gain * x[17],
        slosh.lever_m * force_slosh[0] - slosh.active_damping_gain * x[16],
        0.0,
    ];
    let jw = [inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2]];
    let gyro = [w[1] * jw[2] - w[2] * jw[1], w[2] * jw[0] - w[0] * jw[2], w[0] * jw[1] - w[1] * jw[0]];
    let tau_total = [
        tau_gimbal[0] + tau_rcs[0] + tau_slosh[0],
        tau_gimbal[1] + tau_rcs[1] + tau_slosh[1],
        tau_gimbal[2] + tau_rcs[2] + tau_slosh[2],
    ];
    let w_dot = [
        (tau_total[0] - gyro[0]) / inertia[0],
        (tau_total[1] - gyro[1]) / inertia[1],
        (tau_total[2] - gyro[2]) / inertia[2],
    ];
    let thrust_inertial = quat_rotate(q, u);
    let a_inertial = [thrust_inertial[0], thrust_inertial[1], thrust_inertial[2] - plant.gravity];
    let q_omega = quat_multiply(q, [0.0, w[0], w[1], w[2]]);
    let a_body = quat_rotate(quat_conjugate(q), a_inertial);
    let mass_dot = (-mass * gamma) / (plant.isp_s * DESCENT_G0);
    let ws = slosh.frequency_rad_s;
    let zeta = slosh.damping_ratio;
    let slosh_accel = [
        -ws * ws * x[14] - 2.0 * zeta * ws * x[16] - a_body[0],
        -ws * ws * x[15] - 2.0 * zeta * ws * x[17] - a_body[1],
    ];
    [
        x[3], x[4], x[5],
        a_inertial[0], a_inertial[1], a_inertial[2],
        0.5 * q_omega[0], 0.5 * q_omega[1], 0.5 * q_omega[2], 0.5 * q_omega[3],
        w_dot[0], w_dot[1], w_dot[2],
        mass_dot,
        x[16], x[17],
        slosh_accel[0], slosh_accel[1],
    ]
}

fn integration_derivative(x: &[f64; 18], c: &[f64; 7], plant: &DescentPlant) -> [f64; 18] {
    let mut derivative = rigid_body_derivative(x, c, plant);
    derivative[14] = 0.0;
    derivative[15] = 0.0;
    derivative[16] = 0.0;
    derivative[17] = 0.0;
    derivative
}

pub fn descent_rk4_step(x: &[f64; 18], c: &[f64; 7], dt: f64, plant: &DescentPlant, substeps: usize) -> [f64; 18] {
    let steps = substeps.max(1);
    let h = dt / steps as f64;
    let mut state = *x;
    for _s in 0..steps {
        let k1 = integration_derivative(&state, c, plant);
        let mut probe = state;
        for i in 0..18 { probe[i] += 0.5 * h * k1[i]; }
        let k2 = integration_derivative(&probe, c, plant);
        for i in 0..18 { probe[i] = state[i] + 0.5 * h * k2[i]; }
        let k3 = integration_derivative(&probe, c, plant);
        for i in 0..18 { probe[i] = state[i] + h * k3[i]; }
        let k4 = integration_derivative(&probe, c, plant);
        for i in 0..18 {
            state[i] += (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        let q = quat_normalize([state[6], state[7], state[8], state[9]]);
        state[6] = q[0]; state[7] = q[1]; state[8] = q[2]; state[9] = q[3];
        if !(state[13] > plant.dry_mass_kg) {
            state[13] = plant.dry_mass_kg;
        }
        for a in 0..3 {
            let rate = state[10 + a];
            state[10 + a] = if rate.is_finite() { rate.clamp(-10.0, 10.0) } else { 0.0 };
        }
        let u = [c[0], c[1], c[2]];
        let thrust_inertial = quat_rotate(q, u);
        let a_body = quat_rotate(quat_conjugate(q), [thrust_inertial[0], thrust_inertial[1], thrust_inertial[2] - plant.gravity]);
        let slosh = slosh_step([state[14], state[15], state[16], state[17]], [a_body[0], a_body[1]], h, &plant.slosh);
        state[14] = slosh[0]; state[15] = slosh[1]; state[16] = slosh[2]; state[17] = slosh[3];
    }
    state
}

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

/// Lyapunov function V = ½ ωᵀIω + kq[(1-q0)² + qvᵀqv].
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

// =====================================================================
// Level 3 astrodynamics: DOP853 8th order + CR3BP variational STM
// =====================================================================

const DOP_C: [f64; 12] = [
    0.0,
    0.526001519587677318785587544488e-1,
    0.789002279381515978178381316732e-1,
    0.118350341907227396726757197510,
    0.281649658092772603273242802490,
    0.333333333333333333333333333333,
    0.25,
    0.307692307692307692307692307692,
    0.651282051282051282051282051282,
    0.6,
    0.857142857142857142857142857142,
    1.0,
];

const DOP_A: [[f64; 12]; 12] = [
    [0.0; 12],
    [5.26001519587677318785587544488e-2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [1.97250569845378994544595329183e-2, 5.91751709536136983633785987549e-2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [2.95875854768068491816892993775e-2, 0.0, 8.87627564304205475450678981324e-2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [2.41365134159266685502369798665e-1, 0.0, -8.84549479328286085344864962717e-1, 9.24834003261792003115737966543e-1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.7037037037037037037037037037e-2, 0.0, 0.0, 1.70828608729473871279604482173e-1, 1.25467687566822425016691814123e-1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.7109375e-2, 0.0, 0.0, 1.70252211019544039314978060272e-1, 6.02165389804559606850219397283e-2, -1.7578125e-2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.70920001185047927108779319836e-2, 0.0, 0.0, 1.70383925712239993810214054705e-1, 1.07262030446373284651809199168e-1, -1.53194377486244017527936158236e-2, 8.27378916381402288758473766002e-3, 0.0, 0.0, 0.0, 0.0, 0.0],
    [6.24110958716075717114429577812e-1, 0.0, 0.0, -3.36089262944694129406857109825, -8.68219346841726006818189891453e-1, 2.75920996994467083049415600797e1, 2.01540675504778934086186788979e1, -4.34898841810699588477366255144e1, 0.0, 0.0, 0.0, 0.0],
    [4.77662536438264365890433908527e-1, 0.0, 0.0, -2.48811461997166764192642586468, -5.90290826836842996371446475743e-1, 2.12300514481811942347288949897e1, 1.52792336328824235832596922938e1, -3.32882109689848629194453265587e1, -2.03312017085086261358222928593e-2, 0.0, 0.0, 0.0],
    [-9.3714243008598732571704021658e-1, 0.0, 0.0, 5.18637242884406370830023853209, 1.09143734899672957818500254654, -8.14978701074692612513997267357, -1.85200656599969598641566180701e1, 2.27394870993505042818970056734e1, 2.49360555267965238987089396762, -3.0467644718982195003823669022, 0.0, 0.0],
    [2.27331014751653820792359768449, 0.0, 0.0, -1.05344954667372501984066689879e1, -2.00087205822486249909675718444, -1.79589318631187989172765950534e1, 2.79488845294199600508499808837e1, -2.85899827713502369474065508674, -8.87285693353062954433549289258, 1.23605671757943030647266201528e1, 6.43392746015763530355970484046e-1, 0.0],
];

const DOP_B: [f64; 12] = [
    5.42937341165687622380535766363e-2,
    0.0,
    0.0,
    0.0,
    0.0,
    4.45031289275240888144113950566,
    1.89151789931450038304281599044,
    -5.8012039600105847814672114227,
    3.1116436695781989440891606237e-1,
    -1.52160949662516078556178806805e-1,
    2.01365400804030348374776537501e-1,
    4.47106157277725905176885569043e-2,
];

const DOP_E5: [f64; 12] = [
    0.1312004499419488073250102996e-1,
    0.0,
    0.0,
    0.0,
    0.0,
    -0.1225156446376204440720569753e1,
    -0.4957589496572501915214079952,
    0.1664377182454986536961530415e1,
    -0.350328848749973681688648729,
    0.3341791187130174790297318841,
    0.8192320648511571246570742613e-1,
    -0.2235530786388629525884427845e-1,
];

/// One adaptive Dormand-Prince 8(5,3) step: (state, error norm, next step).
pub fn dop853_step<F: Fn(f64, &[f64]) -> Vec<f64>>(
    f: F,
    t: f64,
    y: &[f64],
    h: f64,
    tolerance: f64,
) -> (Vec<f64>, f64, f64) {
    let n = y.len();
    let mut k: Vec<Vec<f64>> = Vec::with_capacity(12);
    for stage in 0..12 {
        let mut yi = vec![0.0f64; n];
        for j in 0..n {
            let mut sum = 0.0;
            for s in 0..stage {
                let a = DOP_A[stage][s];
                if a != 0.0 {
                    sum += a * k[s][j];
                }
            }
            yi[j] = y[j] + h * sum;
        }
        k.push(f(t + DOP_C[stage] * h, &yi));
    }
    let mut next = vec![0.0f64; n];
    let mut error_sq = 0.0;
    for j in 0..n {
        let mut sum = 0.0;
        let mut err = 0.0;
        for s in 0..12 {
            sum += DOP_B[s] * k[s][j];
            err += DOP_E5[s] * k[s][j];
        }
        next[j] = y[j] + h * sum;
        let scale = tolerance * (1.0 + y[j].abs());
        error_sq += ((h * err) / scale).powi(2);
    }
    let error = (error_sq / n as f64).sqrt();
    let factor = if error == 0.0 { 10.0 } else { (0.9 * error.powf(-0.125)).clamp(0.2, 10.0) };
    (next, error, h * factor)
}

/// Adaptive 8th-order integration returning every accepted step.
pub fn integrate_dop853_samples<F: Fn(f64, &[f64]) -> Vec<f64>>(
    f: F,
    y0: &[f64],
    t0: f64,
    t1: f64,
    tolerance: f64,
    max_step: f64,
) -> Vec<(f64, Vec<f64>)> {
    let mut t = t0;
    let mut y = y0.to_vec();
    let span = (t1 - t0).abs();
    let direction = if t1 >= t0 { 1.0 } else { -1.0 };
    let mut h = max_step.min(span) * direction;
    let mut samples = vec![(t, y.clone())];
    let mut steps = 0usize;
    while (t1 - t) * direction > 1e-15 && steps < 500_000 {
        if (t + h - t1) * direction > 0.0 {
            h = t1 - t;
        }
        let (candidate, error, h_next) = dop853_step(&f, t, &y, h, tolerance);
        steps += 1;
        if error > 1.0 && h.abs() > 1e-13 {
            h = h_next;
            continue;
        }
        t += h;
        y = candidate;
        samples.push((t, y.clone()));
        h = h_next;
        if (t1 - t) * direction < h.abs() {
            h = t1 - t;
        }
    }
    samples
}

/// Adaptive 8th-order integration returning the final state.
pub fn integrate_dop853<F: Fn(f64, &[f64]) -> Vec<f64>>(
    f: F,
    y0: &[f64],
    t0: f64,
    t1: f64,
    tolerance: f64,
    max_step: f64,
) -> Vec<f64> {
    integrate_dop853_samples(f, y0, t0, t1, tolerance, max_step)
        .pop()
        .map(|(_, y)| y)
        .unwrap_or_else(|| y0.to_vec())
}

/// 6x6 Jacobian of the CR3BP vector field.
pub fn cr3bp_jacobian(state: &[f64], mu: f64) -> [[f64; 6]; 6] {
    let (x, y, z) = (state[0], state[1], state[2]);
    let r1 = ((x + mu).powi(2) + y * y + z * z).sqrt().max(1e-12);
    let r2 = ((x - 1.0 + mu).powi(2) + y * y + z * z).sqrt().max(1e-12);
    let r1c = r1.powi(3);
    let r2c = r2.powi(3);
    let r1f = r1.powi(5);
    let r2f = r2.powi(5);
    let base = -(1.0 - mu) / r1c - mu / r2c;
    let oxx = base + 1.0 + 3.0 * (1.0 - mu) * (x + mu).powi(2) / r1f + 3.0 * mu * (x - 1.0 + mu).powi(2) / r2f;
    let oyy = base + 1.0 + 3.0 * (1.0 - mu) * y * y / r1f + 3.0 * mu * y * y / r2f;
    let ozz = base + 3.0 * (1.0 - mu) * z * z / r1f + 3.0 * mu * z * z / r2f;
    let oxy = 3.0 * (1.0 - mu) * (x + mu) * y / r1f + 3.0 * mu * (x - 1.0 + mu) * y / r2f;
    let oxz = 3.0 * (1.0 - mu) * (x + mu) * z / r1f + 3.0 * mu * (x - 1.0 + mu) * z / r2f;
    let oyz = 3.0 * (1.0 - mu) * y * z / r1f + 3.0 * mu * y * z / r2f;
    [
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        [oxx, oxy, oxz, 0.0, 2.0, 0.0],
        [oxy, oyy, oyz, -2.0, 0.0, 0.0],
        [oxz, oyz, ozz, 0.0, 0.0, 0.0],
    ]
}

/// Variational equations for [state(6); Phi(36) row-major].
pub fn cr3bp_variational_derivative(y: &[f64], mu: f64) -> Vec<f64> {
    let state = &y[0..6];
    let mut out = cr3bp_derivative(state, mu);
    let a = cr3bp_jacobian(state, mu);
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += a[i][k] * y[6 + k * 6 + j];
            }
            out.push(sum);
        }
    }
    out
}

/// Final (state, STM) after propagating the variational equations.
pub fn cr3bp_stm(state0: &[f64], mu: f64, t_end: f64, tolerance: f64, max_step: f64) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut y0 = state0.to_vec();
    for i in 0..6 {
        for j in 0..6 {
            y0.push(if i == j { 1.0 } else { 0.0 });
        }
    }
    let final_y = integrate_dop853(|_t, y| cr3bp_variational_derivative(y, mu), &y0, 0.0, t_end, tolerance, max_step);
    let mut state = [0.0f64; 6];
    let mut stm = [[0.0f64; 6]; 6];
    for i in 0..6 {
        state[i] = final_y[i];
        for j in 0..6 {
            stm[i][j] = final_y[6 + i * 6 + j];
        }
    }
    (state, stm)
}

/// Symplectic defect in canonical coordinates p = v + A(r), A = (-y, x, 0).
pub fn canonical_symplectic_defect(stm: &[[f64; 6]; 6]) -> f64 {
    let c = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 0.0]];
    let mut t_shear = [[0.0f64; 6]; 6];
    let mut t_inverse = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            if i < 3 {
                t_shear[i][j] = if i == j { 1.0 } else { 0.0 };
                t_inverse[i][j] = if i == j { 1.0 } else { 0.0 };
            } else {
                let k = i - 3;
                t_shear[i][j] = if j < 3 { c[k][j] } else if i == j { 1.0 } else { 0.0 };
                t_inverse[i][j] = if j < 3 { -c[k][j] } else if i == j { 1.0 } else { 0.0 };
            }
        }
    }
    let mut tmp = [[0.0f64; 6]; 6];
    let mut phi_p = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            for k in 0..6 {
                tmp[i][j] += t_shear[i][k] * stm[k][j];
            }
        }
    }
    for i in 0..6 {
        for j in 0..6 {
            for k in 0..6 {
                phi_p[i][j] += tmp[i][k] * t_inverse[k][j];
            }
        }
    }
    let mut j_mat = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            if i < 3 && j == i + 3 {
                j_mat[i][j] = 1.0;
            } else if i >= 3 && j == i - 3 {
                j_mat[i][j] = -1.0;
            }
        }
    }
    let phi_t: [[f64; 6]; 6] = std::array::from_fn(|i| std::array::from_fn(|j| phi_p[j][i]));
    let mut product = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            for k in 0..6 {
                for l in 0..6 {
                    product[i][j] += phi_t[i][k] * j_mat[k][l] * phi_p[l][j];
                }
            }
        }
    }
    let mut defect = 0.0f64;
    for i in 0..6 {
        for j in 0..6 {
            defect = defect.max((product[i][j] - j_mat[i][j]).abs());
        }
    }
    defect
}

fn hermite_value(y0: f64, y1: f64, d0: f64, d1: f64, dt: f64, theta: f64) -> f64 {
    let t2 = theta * theta;
    let t3 = t2 * theta;
    (2.0 * t3 - 3.0 * t2 + 1.0) * y0
        + (t3 - 2.0 * t2 + theta) * dt * d0
        + (-2.0 * t3 + 3.0 * t2) * y1
        + (t3 - t2) * dt * d1
}

fn hermite_slope(y0: f64, y1: f64, d0: f64, d1: f64, dt: f64, theta: f64) -> f64 {
    let t2 = theta * theta;
    (6.0 * t2 - 6.0 * theta) * y0
        + (3.0 * t2 - 4.0 * theta + 1.0) * dt * d0
        + (-6.0 * t2 + 6.0 * theta) * y1
        + (3.0 * t2 - 2.0 * theta) * dt * d1
}

/// First y = 0 crossing with the STM carried through the event.
pub fn half_period_stm(state0: &[f64], mu: f64, max_t: f64, tolerance: f64) -> Option<([f64; 6], [[f64; 6]; 6], f64)> {
    let chunk = 0.25;
    let mut state = state0.to_vec();
    let mut t = 0.0;
    let mut phi_acc = [[0.0f64; 6]; 6];
    for i in 0..6 {
        phi_acc[i][i] = 1.0;
    }
    let chunks = (max_t / chunk).ceil() as usize;
    for _ in 0..chunks {
        let mut y0 = state.clone();
        for i in 0..6 {
            for j in 0..6 {
                y0.push(if i == j { 1.0 } else { 0.0 });
            }
        }
        let samples = integrate_dop853_samples(
            |_t, y| cr3bp_variational_derivative(y, mu),
            &y0,
            t,
            t + chunk,
            tolerance,
            chunk / 8.0,
        );
        for s in 1..samples.len() {
            let (tp, yp) = &samples[s - 1];
            let (tc, yc) = &samples[s];
            if yp[1] == 0.0 {
                continue;
            }
            if yp[1] * yc[1] < 0.0 && *tc > 1e-6 {
                let dt = tc - tp;
                let fp = cr3bp_variational_derivative(yp, mu);
                let fc = cr3bp_variational_derivative(yc, mu);
                let mut theta = yp[1] / (yp[1] - yc[1]);
                for _ in 0..8 {
                    let value = hermite_value(yp[1], yc[1], fp[1], fc[1], dt, theta);
                    let slope = hermite_slope(yp[1], yc[1], fp[1], fc[1], dt, theta);
                    if slope.abs() < 1e-14 {
                        break;
                    }
                    theta = (theta - value / slope).clamp(0.0, 1.0);
                }
                let mut crossing = [0.0f64; 6];
                for j in 0..6 {
                    crossing[j] = hermite_value(yp[j], yc[j], fp[j], fc[j], dt, theta);
                }
                let mut phi_chunk = [[0.0f64; 6]; 6];
                for i in 0..6 {
                    for j in 0..6 {
                        phi_chunk[i][j] = yp[6 + i * 6 + j] + (yc[6 + i * 6 + j] - yp[6 + i * 6 + j]) * theta;
                    }
                }
                let mut stm = [[0.0f64; 6]; 6];
                for i in 0..6 {
                    for j in 0..6 {
                        for k in 0..6 {
                            stm[i][j] += phi_chunk[i][k] * phi_acc[k][j];
                        }
                    }
                }
                return Some((crossing, stm, tp + dt * theta));
            }
        }
        let (_, last) = samples.last()?;
        let mut phi_chunk = [[0.0f64; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                phi_chunk[i][j] = last[6 + i * 6 + j];
            }
        }
        let mut next_acc = [[0.0f64; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                for k in 0..6 {
                    next_acc[i][j] += phi_chunk[i][k] * phi_acc[k][j];
                }
            }
        }
        phi_acc = next_acc;
        state = last[0..6].to_vec();
        t += chunk;
    }
    None
}

fn solve2(m: [[f64; 2]; 2], b: [f64; 2]) -> Option<[f64; 2]> {
    let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    if det.abs() < 1e-18 {
        return None;
    }
    Some([
        (m[1][1] * b[0] - m[0][1] * b[1]) / det,
        (-m[1][0] * b[0] + m[0][0] * b[1]) / det,
    ])
}

/// Symmetric halo differential correction using the variational STM.
pub fn correct_halo_stm(mu: f64, z0: f64, x0: f64, vy0: f64, tolerance: f64) -> Option<([f64; 6], f64, f64)> {
    let mut x = x0;
    let mut vy = vy0;
    for _ in 0..40 {
        let seed = [x, 0.0, z0, 0.0, vy, 0.0];
        let (crossing, stm, t_half) = half_period_stm(&seed, mu, 4.0, tolerance)?;
        let residual = (crossing[3] * crossing[3] + crossing[5] * crossing[5]).sqrt();
        if residual < 1e-9 {
            return Some((seed, 2.0 * t_half, residual));
        }
        let accel = cr3bp_derivative(&crossing, mu);
        let vy_cross = crossing[4];
        let row = |index: usize| -> [f64; 2] {
            let mut out = [0.0; 2];
            for (slot, column) in [0usize, 4usize].iter().enumerate() {
                out[slot] = stm[index][*column] - (accel[index] / vy_cross) * stm[1][*column];
            }
            out
        };
        let j0 = row(3);
        let j1 = row(5);
        let delta = solve2([[j0[0], j0[1]], [j1[0], j1[1]]], [crossing[3], crossing[5]])?;
        let mut step = 1.0;
        let mut accepted = false;
        while step > 1e-4 {
            let trial_x = x - step * delta[0];
            let trial_v = vy - step * delta[1];
            if trial_x > -mu && trial_x < 2.0 && trial_v.abs() < 3.0 {
                if let Some((trial, _, _)) = half_period_stm(&[trial_x, 0.0, z0, 0.0, trial_v, 0.0], mu, 4.0, tolerance) {
                    let trial_residual = (trial[3] * trial[3] + trial[5] * trial[5]).sqrt();
                    if trial_residual < residual {
                        x = trial_x;
                        vy = trial_v;
                        accepted = true;
                        break;
                    }
                }
            }
            step *= 0.5;
        }
        if !accepted {
            return None;
        }
    }
    None
}

#[cfg(test)]
mod extreme_astrodynamics_tests {
    use super::*;

    const MU: f64 = 0.0121505856;
    const NRHO_SEED: [f64; 2] = [1.0190961989535632, -0.09679466503305346];

    #[test]
    fn dop853_tableau_is_consistent() {
        for stage in 1..12 {
            let sum: f64 = DOP_A[stage].iter().sum();
            assert!((sum - DOP_C[stage]).abs() < 1e-12, "stage {stage} sum {sum} c {}", DOP_C[stage]);
        }
    }

    #[test]
    fn dop853_converges_at_eighth_order() {
        // y' = y^2, exact y = 1/(1-t): local error is O(h^9).
        let f = |_t: f64, y: &[f64]| vec![y[0] * y[0]];
        let local = |h: f64| {
            let (next, _, _) = dop853_step(&f, 0.0, &[1.0], h, 1e-15);
            (next[0] - 1.0 / (1.0 - h)).abs()
        };
        let ratio = local(0.1) / local(0.05);
        assert!(ratio > 300.0 && ratio < 700.0, "ratio {ratio}");
    }

    #[test]
    fn jacobi_constant_conserved_below_1e11() {
        let y0 = [NRHO_SEED[0], 0.0, 0.18, 0.0, NRHO_SEED[1], 0.0];
        let c0 = jacobi_constant(&y0, MU);
        let y1 = integrate_dop853(|_t, y| cr3bp_derivative(y, MU), &y0, 0.0, 1.2, 1e-12, 0.02);
        let c1 = jacobi_constant(&y1, MU);
        assert!((c1 - c0).abs() < 1e-11, "jacobi drift {}", (c1 - c0).abs());
    }

    #[test]
    fn stm_is_symplectic_in_canonical_coordinates() {
        let state = [NRHO_SEED[0], 0.0, 0.18, 0.0, NRHO_SEED[1], 0.0];
        let (_, stm) = cr3bp_stm(&state, MU, 0.3, 1e-13, 0.02);
        let defect = canonical_symplectic_defect(&stm);
        assert!(defect < 1e-8, "canonical symplectic defect {defect}");
    }

    #[test]
    fn halo_differential_correction_converges() {
        let result = correct_halo_stm(MU, 0.18, NRHO_SEED[0], NRHO_SEED[1], 1e-12);
        assert!(result.is_some(), "corrector failed");
        let (state, period, residual) = result.unwrap();
        assert!(residual < 1e-9, "residual {residual}");
        assert!(period > 1.0 && period < 2.0, "period {period}");
        assert!(state[4] < 0.0);
    }

    #[test]
    fn cr3bp_stm_matches_finite_difference_jacobian() {
        let state = [NRHO_SEED[0], 0.0, 0.18, 0.0, NRHO_SEED[1], 0.0];
        let span = 0.1;
        let (_, stm) = cr3bp_stm(&state, MU, span, 1e-13, 0.02);
        let h = 1e-6;
        for j in 0..6 {
            let mut plus = state;
            let mut minus = state;
            plus[j] += h;
            minus[j] -= h;
            let yp = integrate_dop853(|_t, y| cr3bp_derivative(y, MU), &plus, 0.0, span, 1e-13, 0.02);
            let ym = integrate_dop853(|_t, y| cr3bp_derivative(y, MU), &minus, 0.0, span, 1e-13, 0.02);
            for i in 0..6 {
                let numeric = (yp[i] - ym[i]) / (2.0 * h);
                assert!(
                    (numeric - stm[i][j]).abs() < 1e-5 * (1.0 + numeric.abs()),
                    "i {i} j {j} numeric {numeric} stm {}",
                    stm[i][j]
                );
            }
        }
    }
}

// =====================================================================
// Level 4 formation GNC: Tschauner-Hempel STM, DARE LQR, CR3BP transfer
// =====================================================================

type Mat6 = [[f64; 6]; 6];
type Vec6 = [f64; 6];

fn mat6_mul(a: &Mat6, b: &Mat6) -> Mat6 {
    let mut out = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += a[i][k] * b[k][j];
            }
            out[i][j] = sum;
        }
    }
    out
}

fn mat6_transpose(a: &Mat6) -> Mat6 {
    let mut out = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            out[i][j] = a[j][i];
        }
    }
    out
}

fn mat6_add(a: &Mat6, b: &Mat6) -> Mat6 {
    let mut out = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            out[i][j] = a[i][j] + b[i][j];
        }
    }
    out
}

fn mat6_vec(a: &Mat6, v: &Vec6) -> Vec6 {
    let mut out = [0.0f64; 6];
    for i in 0..6 {
        for j in 0..6 {
            out[i] += a[i][j] * v[j];
        }
    }
    out
}

fn solve6(a: &Mat6, b: &Vec6) -> Option<Vec6> {
    let mut m = [[0.0f64; 7]; 6];
    for i in 0..6 {
        for j in 0..6 {
            m[i][j] = a[i][j];
        }
        m[i][6] = b[i];
    }
    for col in 0..6 {
        let mut pivot = col;
        for row in col + 1..6 {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col].abs() < 1e-18 {
            return None;
        }
        m.swap(col, pivot);
        let p = m[col][col];
        for j in col..7 {
            m[col][j] /= p;
        }
        for row in 0..6 {
            if row == col {
                continue;
            }
            let factor = m[row][col];
            if factor == 0.0 {
                continue;
            }
            for j in col..7 {
                m[row][j] -= factor * m[col][j];
            }
        }
    }
    Some([m[0][6], m[1][6], m[2][6], m[3][6], m[4][6], m[5][6]])
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let mut m = [[0.0f64; 4]; 3];
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = a[i][j];
        }
        m[i][3] = b[i];
    }
    for col in 0..3 {
        let mut pivot = col;
        for row in col + 1..3 {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col].abs() < 1e-18 {
            return None;
        }
        m.swap(col, pivot);
        let p = m[col][col];
        for j in col..4 {
            m[col][j] /= p;
        }
        for row in 0..3 {
            if row == col {
                continue;
            }
            let factor = m[row][col];
            for j in col..4 {
                m[row][j] -= factor * m[col][j];
            }
        }
    }
    Some([m[0][3], m[1][3], m[2][3]])
}

fn inv3(a: [[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let mut columns = [[0.0f64; 3]; 3];
    for col in 0..3 {
        let unit = if col == 0 { [1.0, 0.0, 0.0] } else if col == 1 { [0.0, 1.0, 0.0] } else { [0.0, 0.0, 1.0] };
        let solution = solve3(a, unit)?;
        columns[col] = solution;
    }
    let mut inverse = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            inverse[i][j] = columns[j][i];
        }
    }
    Some(inverse)
}

/// TH Jacobian in true anomaly.
pub fn th_jacobian(e: f64, theta: f64) -> Mat6 {
    let r = 1.0 + e * theta.cos();
    let k = (1.0 - e * e).powi(3) / r.powi(4);
    let l = -2.0 * e * theta.sin() / r;
    [
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        [1.0 + 2.0 * k, l, 0.0, -l, 2.0, 0.0],
        [-l, 1.0 - k, 0.0, -2.0, -l, 0.0],
        [0.0, 0.0, -k, 0.0, 0.0, -l],
    ]
}

/// Variational TH system: state(6) + STM(36) + control influence(18).
fn th_variational(theta: f64, y: &[f64], e: f64, mu: f64, a: f64) -> Vec<f64> {
    let r = a * (1.0 + e * theta.cos());
    let p = a * (1.0 - e * e);
    let theta_dot_sq = mu * p / r.powi(4);
    let jac = th_jacobian(e, theta);
    let mut out = Vec::with_capacity(60);
    let x = [y[0], y[1], y[2], y[3], y[4], y[5]];
    let jx = mat6_vec(&jac, &x);
    let flow = [x[3], x[4], x[5], jx[3], jx[4], jx[5]];
    out.extend_from_slice(&flow);
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += jac[i][k] * y[6 + k * 6 + j];
            }
            out.push(sum);
        }
    }
    for i in 0..6 {
        for j in 0..3 {
            let mut sum = if i >= 3 && i - 3 == j { 1.0 / theta_dot_sq } else { 0.0 };
            for k in 0..6 {
                sum += jac[i][k] * y[42 + k * 3 + j];
            }
            out.push(sum);
        }
    }
    out
}

/// TH STM, control influence and final state over [theta0, theta1].
pub fn th_propagate(mu: f64, a: f64, e: f64, state0: &[f64], theta0: f64, theta1: f64, tolerance: f64, max_step: f64) -> (Vec6, Mat6, [[f64; 3]; 6]) {
    let mut y0 = vec![0.0f64; 60];
    for i in 0..6 {
        y0[i] = state0[i];
        y0[6 + i * 6 + i] = 1.0;
    }
    let final_y = integrate_dop853(|theta, y| th_variational(theta, y, e, mu, a), &y0, theta0, theta1, tolerance, max_step);
    let mut state = [0.0f64; 6];
    let mut stm = [[0.0f64; 6]; 6];
    let mut control = [[0.0f64; 3]; 6];
    for i in 0..6 {
        state[i] = final_y[i];
        for j in 0..6 {
            stm[i][j] = final_y[6 + i * 6 + j];
        }
        for j in 0..3 {
            control[i][j] = final_y[42 + i * 3 + j];
        }
    }
    (state, stm, control)
}

/// Solve the DARE by Riccati iteration.
pub fn solve_dare(a: &Mat6, b: &[[f64; 3]; 6], q: &Mat6, r: &[[f64; 3]; 3], initial: &Mat6, max_iterations: usize, tolerance: f64) -> (Mat6, usize, f64) {
    let mut p = *initial;
    let mut iterations = 0;
    let mut residual = f64::INFINITY;
    for iteration in 0..max_iterations {
        iterations = iteration + 1;
        let bt = {
            let mut out = [[0.0f64; 6]; 3];
            for i in 0..3 {
                for j in 0..6 {
                    out[i][j] = b[j][i];
                }
            }
            out
        };
        let mut btp = [[0.0f64; 6]; 3];
        for i in 0..3 {
            for j in 0..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    sum += bt[i][k] * p[k][j];
                }
                btp[i][j] = sum;
            }
        }
        let mut s = *r;
        for i in 0..3 {
            for j in 0..3 {
                for k in 0..6 {
                    s[i][j] += btp[i][k] * b[k][j];
                }
            }
        }
        let sinv = match inv3(s) {
            Some(value) => value,
            None => break,
        };
        let mut btpa = [[0.0f64; 6]; 3];
        for i in 0..3 {
            for j in 0..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    sum += btp[i][k] * a[k][j];
                }
                btpa[i][j] = sum;
            }
        }
        let mut k = [[0.0f64; 6]; 3];
        for i in 0..3 {
            for j in 0..6 {
                let mut sum = 0.0;
                for l in 0..3 {
                    sum += sinv[i][l] * btpa[l][j];
                }
                k[i][j] = sum;
            }
        }
        let mut acl = *a;
        for i in 0..6 {
            for j in 0..6 {
                let mut sum = 0.0;
                for l in 0..3 {
                    sum += b[i][l] * k[l][j];
                }
                acl[i][j] -= sum;
            }
        }
        let pa = mat6_mul(&p, &acl);
        let at = mat6_transpose(a);
        let next = mat6_add(&mat6_mul(&at, &pa), q);
        residual = 0.0;
        for i in 0..6 {
            for j in 0..6 {
                residual = residual.max((next[i][j] - p[i][j]).abs());
            }
        }
        p = next;
        if residual < tolerance {
            break;
        }
    }
    (p, iterations, residual)
}

/// LQR gain for the TH discrete system, warm-started from `initial_p`.
pub fn formation_lqr_gain_from(
    mu: f64,
    a: f64,
    e: f64,
    theta: f64,
    dtheta: f64,
    q_pos: f64,
    q_vel: f64,
    r_ctrl: f64,
    initial_p: &Mat6,
) -> ([[f64; 6]; 3], f64, Mat6) {
    let (_, stm, control) = th_propagate(mu, a, e, &[0.0; 6], theta, theta + dtheta, 1e-11, dtheta / 8.0);
    let mut q = [[0.0f64; 6]; 6];
    for i in 0..6 {
        q[i][i] = if i < 3 { q_pos } else { q_vel };
    }
    let mut r = [[0.0f64; 3]; 3];
    for i in 0..3 {
        r[i][i] = r_ctrl;
    }
    let (p, _iterations, residual) = solve_dare(&stm, &control, &q, &r, initial_p, 20_000, 1e-13);
    let bt = {
        let mut out = [[0.0f64; 6]; 3];
        for i in 0..3 {
            for j in 0..6 {
                out[i][j] = control[j][i];
            }
        }
        out
    };
    let mut btp = [[0.0f64; 6]; 3];
    for i in 0..3 {
        for j in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += bt[i][k] * p[k][j];
            }
            btp[i][j] = sum;
        }
    }
    let mut s = r;
    for i in 0..3 {
        for j in 0..3 {
            for k in 0..6 {
                s[i][j] += btp[i][k] * control[k][j];
            }
        }
    }
    let sinv = inv3(s).unwrap_or([[0.0; 3]; 3]);
    let mut k = [[0.0f64; 6]; 3];
    for i in 0..3 {
        for j in 0..6 {
            let mut sum = 0.0;
            for l in 0..3 {
                sum += sinv[i][l] * btp[l][j];
            }
            k[i][j] = sum;
        }
    }
    (k, residual, p)
}

/// LQR gain with a cold start.
pub fn formation_lqr_gain(mu: f64, a: f64, e: f64, theta: f64, dtheta: f64, q_pos: f64, q_vel: f64, r_ctrl: f64) -> ([[f64; 6]; 3], f64) {
    let mut q = [[0.0f64; 6]; 6];
    for i in 0..6 {
        q[i][i] = if i < 3 { q_pos } else { q_vel };
    }
    let (k, residual, _) = formation_lqr_gain_from(mu, a, e, theta, dtheta, q_pos, q_vel, r_ctrl, &q);
    (k, residual)
}

/// Closed-loop LQR formation keeping over one orbit.
pub fn formation_lqr_simulation(mu: f64, a: f64, e: f64, initial: &Vec6, steps: usize, q_pos: f64, q_vel: f64, r_ctrl: f64) -> (f64, f64, f64) {
    let dtheta = TAU / steps as f64;
    let mut state = *initial;
    let initial_range = (initial[0].powi(2) + initial[1].powi(2) + initial[2].powi(2)).sqrt();
    let mut effort = 0.0f64;
    let mut residual = 0.0f64;
    let mut warm = [[0.0f64; 6]; 6];
    for i in 0..6 {
        warm[i][i] = if i < 3 { q_pos } else { q_vel };
    }
    for step in 0..steps {
        let theta = step as f64 * dtheta;
        let (k, res, next_p) = formation_lqr_gain_from(mu, a, e, theta, dtheta, q_pos, q_vel, r_ctrl, &warm);
        warm = next_p;
        residual = residual.max(res);
        let (_, stm, control) = th_propagate(mu, a, e, &state, theta, theta + dtheta, 1e-11, dtheta / 8.0);
        let mut u = [0.0f64; 3];
        for i in 0..3 {
            for j in 0..6 {
                u[i] -= k[i][j] * state[j];
            }
        }
        effort += (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        let mut next = [0.0f64; 6];
        for i in 0..6 {
            next[i] = control[i][0] * u[0] + control[i][1] * u[1] + control[i][2] * u[2];
            for j in 0..6 {
                next[i] += stm[i][j] * state[j];
            }
        }
        state = next;
    }
    let final_range = (state[0].powi(2) + state[1].powi(2) + state[2].powi(2)).sqrt();
    (final_range, initial_range, effort + residual)
}

/// CR3BP velocity correction that reaches a target position.
pub fn cr3bp_target_velocity(mu: f64, departure: [f64; 3], velocity0: [f64; 3], target: [f64; 3], tof: f64, tolerance: f64) -> Option<([f64; 3], f64)> {
    let mut velocity = velocity0;
    let mut final_error = f64::INFINITY;
    for _ in 0..12 {
        let state0 = [departure[0], departure[1], departure[2], velocity[0], velocity[1], velocity[2]];
        let (end, stm) = cr3bp_stm(&state0, mu, tof, 1e-12, tof / 8.0);
        let residual = [target[0] - end[0], target[1] - end[1], target[2] - end[2]];
        final_error = (residual[0].powi(2) + residual[1].powi(2) + residual[2].powi(2)).sqrt();
        if final_error < tolerance {
            return Some((velocity, final_error));
        }
        let jac = [
            [stm[0][3], stm[0][4], stm[0][5]],
            [stm[1][3], stm[1][4], stm[1][5]],
            [stm[2][3], stm[2][4], stm[2][5]],
        ];
        let delta = solve3(jac, residual)?;
        let magnitude = (delta[0].powi(2) + delta[1].powi(2) + delta[2].powi(2)).sqrt();
        let mut scale = if magnitude > 0.05 { 0.05 / magnitude } else { 1.0 };
        let mut accepted = false;
        while scale > 1e-3 {
            let candidate = [velocity[0] + delta[0] * scale, velocity[1] + delta[1] * scale, velocity[2] + delta[2] * scale];
            let state_candidate = [departure[0], departure[1], departure[2], candidate[0], candidate[1], candidate[2]];
            let end_candidate = integrate_dop853(|_t, y| cr3bp_derivative(y, mu), &state_candidate, 0.0, tof, 1e-11, tof / 8.0);
            let candidate_error = ((target[0] - end_candidate[0]).powi(2) + (target[1] - end_candidate[1]).powi(2) + (target[2] - end_candidate[2]).powi(2)).sqrt();
            if candidate_error < final_error {
                velocity = candidate;
                accepted = true;
                break;
            }
            scale *= 0.5;
        }
        if !accepted {
            break;
        }
    }
    None
}

// ===========================================================================
// Multi-revolution Lambert, deterministic SEP propagation and lunar landing
// ===========================================================================

/// Stumpff C, S and their z-derivatives.
pub fn stumpff_with_derivative(z: f64) -> (f64, f64, f64, f64) {
    if z > 1e-8 {
        let s = z.sqrt();
        let c = (1.0 - s.cos()) / (s * s);
        let sfun = (s - s.sin()) / (s * s * s);
        let dcds = (s * s.sin() - 2.0 * (1.0 - s.cos())) / (s * s * s);
        let dsds = (s * (1.0 - s.cos()) - 3.0 * (s - s.sin())) / (s * s * s * s);
        (c, sfun, dcds / (2.0 * s), dsds / (2.0 * s))
    } else if z < -1e-8 {
        let s = (-z).sqrt();
        let c = (s.cosh() - 1.0) / (s * s);
        let sfun = (s.sinh() - s) / (s * s * s);
        let dcds = (s * s.sinh() - 2.0 * (s.cosh() - 1.0)) / (s * s * s);
        let dsds = (s * (s.cosh() - 1.0) - 3.0 * (s.sinh() - s)) / (s * s * s * s);
        (c, sfun, -dcds / (2.0 * s), -dsds / (2.0 * s))
    } else {
        let c = 0.5 - z / 24.0 + (z * z) / 720.0 - (z * z * z) / 40320.0;
        let sfun = 1.0 / 6.0 - z / 120.0 + (z * z) / 5040.0 - (z * z * z) / 362880.0;
        (
            c,
            sfun,
            -1.0 / 24.0 + z / 360.0 - (z * z) / 13440.0,
            -1.0 / 120.0 + z / 2520.0 - (z * z) / 120960.0,
        )
    }
}

#[derive(Clone, Copy)]
pub struct MultiRevGeometry {
    pub r1: f64,
    pub r2: f64,
    pub a: f64,
    pub sqrt_mu: f64,
    pub transfer_angle: f64,
}

#[derive(Clone, Copy)]
pub struct TofEvaluation {
    pub y: f64,
    pub value: f64,
    pub derivative: f64,
}

#[derive(Clone, Copy)]
pub struct MultiRevSolution {
    pub v1: [f64; 3],
    pub v2: [f64; 3],
    pub z: f64,
    pub tof_derivative: f64,
    pub transfer_angle: f64,
}

pub fn multi_rev_geometry(r1_vec: [f64; 3], r2_vec: [f64; 3], mu: f64, prograde: bool) -> Option<MultiRevGeometry> {
    let r1 = norm3(r1_vec);
    let r2 = norm3(r2_vec);
    if r1 < 1e-9 || r2 < 1e-9 || mu <= 0.0 {
        return None;
    }
    let cos_theta = (dot3(r1_vec, r2_vec) / (r1 * r2)).clamp(-1.0, 1.0);
    let mut transfer_angle = cos_theta.acos();
    let cross_z = r1_vec[0] * r2_vec[1] - r1_vec[1] * r2_vec[0];
    let short_way = if prograde { cross_z >= 0.0 } else { cross_z < 0.0 };
    if !short_way {
        transfer_angle = 2.0 * std::f64::consts::PI - transfer_angle;
    }
    if (transfer_angle - std::f64::consts::PI).abs() < 1e-8 {
        return None;
    }
    let a = transfer_angle.sin() * ((r1 * r2) / (1.0 - cos_theta)).sqrt();
    Some(MultiRevGeometry { r1, r2, a, sqrt_mu: mu.sqrt(), transfer_angle })
}

pub fn tof_function(z: f64, geometry: &MultiRevGeometry) -> Option<TofEvaluation> {
    let (c, s, dc, ds) = stumpff_with_derivative(z);
    if !(c > 1e-14) {
        return None;
    }
    let sqrt_c = c.sqrt();
    let q = (z * s - 1.0) / sqrt_c;
    let y = geometry.r1 + geometry.r2 + geometry.a * q;
    if !(y > 0.0) {
        return None;
    }
    let big_y = y / c;
    let value = big_y.powf(1.5) * s + geometry.a * y.sqrt();
    let dq = (s + z * ds - ((z * s - 1.0) * dc) / (2.0 * c)) / sqrt_c;
    let y_prime = geometry.a * dq;
    let big_y_prime = y_prime / c - (y * dc) / (c * c);
    let derivative = 1.5 * big_y.sqrt() * big_y_prime * s + big_y.powf(1.5) * ds + (geometry.a * y_prime) / (2.0 * y.sqrt());
    Some(TofEvaluation { y, value, derivative })
}

/// One revolution/branch solution of the universal Lambert problem.
#[allow(clippy::too_many_arguments)]
pub fn solve_lambert_multi_rev(
    r1_vec: [f64; 3],
    r2_vec: [f64; 3],
    tof: f64,
    mu: f64,
    revolutions: usize,
    branch_left: bool,
    prograde: bool,
    max_iterations: usize,
    tolerance: f64,
) -> Option<MultiRevSolution> {
    let geometry = multi_rev_geometry(r1_vec, r2_vec, mu, prograde)?;
    if tof <= 0.0 {
        return None;
    }
    let target = geometry.sqrt_mu * tof;
    let lower = if revolutions == 0 {
        -4.0 * std::f64::consts::PI * std::f64::consts::PI
    } else {
        (2.0 * std::f64::consts::PI * revolutions as f64).powi(2)
    };
    let upper = (2.0 * std::f64::consts::PI * (revolutions + 1) as f64).powi(2);
    let epsilon = 1e-9 * (upper - lower).max(1.0);

    let samples = 96usize;
    let mut z_star = lower + epsilon;
    let mut min_value = f64::INFINITY;
    let mut grid: Vec<(f64, f64)> = Vec::new();
    for k in 0..=samples {
        let z = lower + epsilon + ((upper - lower - 2.0 * epsilon) * k as f64) / samples as f64;
        if let Some(evaluation) = tof_function(z, &geometry) {
            grid.push((z, evaluation.value));
            if evaluation.value < min_value {
                min_value = evaluation.value;
                z_star = z;
            }
        }
    }
    if revolutions > 0 && target < min_value {
        return None;
    }
    let candidates: Vec<(f64, f64)> = grid
        .iter()
        .copied()
        .filter(|(z, _)| {
            if revolutions == 0 {
                true
            } else if branch_left {
                *z <= z_star
            } else {
                *z >= z_star
            }
        })
        .collect();
    let bracket = if revolutions == 0 {
        grid.last().filter(|(_, value)| *value > target).map(|_| (lower + epsilon, upper - epsilon))
    } else {
        candidates.windows(2).find_map(|pair| {
            let (a, b) = (pair[0], pair[1]);
            if (a.1 - target) * (b.1 - target) <= 0.0 {
                Some((a.0, b.0))
            } else {
                None
            }
        })
    };
    let (mut lo, mut hi) = bracket?;
    let mut flo = tof_function(lo, &geometry).map(|e| e.value).unwrap_or(f64::NAN) - target;
    let mut z = 0.5 * (lo + hi);
    for _ in 0..max_iterations {
        let Some(evaluation) = tof_function(z, &geometry) else {
            z = 0.5 * (lo + hi);
            continue;
        };
        let residual = evaluation.value - target;
        if residual.abs() < tolerance * target.max(1.0) {
            break;
        }
        let mut next = z - residual / if evaluation.derivative.abs() > 1e-14 { evaluation.derivative } else { 1e-14 };
        if !next.is_finite() || next <= lo || next >= hi {
            next = 0.5 * (lo + hi);
        }
        if (residual > 0.0) == (flo > 0.0) {
            lo = z;
            flo = residual;
        } else {
            hi = z;
        }
        z = next;
    }
    let final_evaluation = tof_function(z, &geometry)?;
    if (final_evaluation.value - target).abs() > 1e-6 * target.max(1.0) {
        return None;
    }
    let y = final_evaluation.y;
    let f = 1.0 - y / geometry.r1;
    let g = geometry.a * (y / mu).sqrt();
    let gdot = 1.0 - y / geometry.r2;
    if g.abs() < 1e-14 {
        return None;
    }
    let v1 = [
        (r2_vec[0] - f * r1_vec[0]) / g,
        (r2_vec[1] - f * r1_vec[1]) / g,
        (r2_vec[2] - f * r1_vec[2]) / g,
    ];
    let v2 = [
        (gdot * r2_vec[0] - r1_vec[0]) / g,
        (gdot * r2_vec[1] - r1_vec[1]) / g,
        (gdot * r2_vec[2] - r1_vec[2]) / g,
    ];
    Some(MultiRevSolution { v1, v2, z, tof_derivative: final_evaluation.derivative, transfer_angle: geometry.transfer_angle })
}

#[derive(Clone, Copy)]
pub struct SepConfig {
    pub mu: f64,
    pub r0_km: f64,
    pub rf_km: f64,
    pub thrust_n: f64,
    pub mass_kg: f64,
    pub isp_s: f64,
}

#[derive(Clone, Copy)]
pub struct SepArc {
    pub throttle: f64,
    pub angle_rad: f64,
}

#[derive(Clone, Copy, Default)]
pub struct SepState {
    pub r: f64,
    pub vr: f64,
    pub vt: f64,
    pub mass: f64,
}

#[derive(Clone, Copy)]
pub struct SepPropagation {
    pub final_state: SepState,
    pub delta_v: f64,
}

/// Deterministic fixed-arc RK4 propagation, mirroring src/sim/lowThrustSep.ts.
pub fn propagate_sep(config: SepConfig, arcs: &[SepArc], duration_s: f64, dt: f64) -> SepPropagation {
    const SEP_G0: f64 = 9.80665e-3;
    if arcs.is_empty() {
        return SepPropagation { final_state: SepState { r: config.r0_km, vr: 0.0, vt: (config.mu / config.r0_km).sqrt(), mass: config.mass_kg }, delta_v: 0.0 };
    }
    let acceleration = config.thrust_n / 1000.0 / config.mass_kg;
    let mass_flow = (config.thrust_n / 1000.0) / (config.isp_s * SEP_G0);
    let dry_mass = config.mass_kg * 0.5;
    let mut state = SepState { r: config.r0_km, vr: 0.0, vt: (config.mu / config.r0_km).sqrt(), mass: config.mass_kg };
    let steps = ((duration_s / dt).round() as usize).max(1);
    let arc_length = steps as f64 / arcs.len() as f64;
    let mut delta_v = 0.0;
    let derivatives = |s: SepState, throttle: f64, angle: f64| -> SepState {
        let thrust = acceleration * throttle * (config.mass_kg / s.mass.max(1.0));
        SepState {
            r: s.vr,
            vr: (s.vt * s.vt) / s.r - config.mu / (s.r * s.r) + thrust * angle.sin(),
            vt: -(s.vr * s.vt) / s.r + thrust * angle.cos(),
            mass: -mass_flow * throttle,
        }
    };
    for step in 0..steps {
        let arc = arcs[((step as f64 / arc_length).floor() as usize).min(arcs.len() - 1)];
        let throttle = if state.mass > dry_mass { arc.throttle.clamp(0.0, 1.0) } else { 0.0 };
        let angle = arc.angle_rad;
        let k1 = derivatives(state, throttle, angle);
        let s2 = SepState { r: state.r + dt / 2.0 * k1.r, vr: state.vr + dt / 2.0 * k1.vr, vt: state.vt + dt / 2.0 * k1.vt, mass: state.mass + dt / 2.0 * k1.mass };
        let k2 = derivatives(s2, throttle, angle);
        let s3 = SepState { r: state.r + dt / 2.0 * k2.r, vr: state.vr + dt / 2.0 * k2.vr, vt: state.vt + dt / 2.0 * k2.vt, mass: state.mass + dt / 2.0 * k2.mass };
        let k3 = derivatives(s3, throttle, angle);
        let s4 = SepState { r: state.r + dt * k3.r, vr: state.vr + dt * k3.vr, vt: state.vt + dt * k3.vt, mass: state.mass + dt * k3.mass };
        let k4 = derivatives(s4, throttle, angle);
        let previous_mass = state.mass;
        state = SepState {
            r: state.r + dt / 6.0 * (k1.r + 2.0 * k2.r + 2.0 * k3.r + k4.r),
            vr: state.vr + dt / 6.0 * (k1.vr + 2.0 * k2.vr + 2.0 * k3.vr + k4.vr),
            vt: state.vt + dt / 6.0 * (k1.vt + 2.0 * k2.vt + 2.0 * k3.vt + k4.vt),
            mass: dry_mass.max(state.mass + dt / 6.0 * (k1.mass + 2.0 * k2.mass + 2.0 * k3.mass + k4.mass)),
        };
        delta_v += config.isp_s * SEP_G0 * (previous_mass / state.mass.max(1e-9)).ln();
    }
    SepPropagation { final_state: state, delta_v }
}

// --------------------------- lunar landing -------------------------------

const LANDING_POSITION_SCALE: f64 = 1000.0;
const LANDING_VELOCITY_SCALE: f64 = 100.0;
const LANDING_G0: f64 = 9.80665;

#[derive(Clone, Copy)]
pub struct LunarLandingConfig {
    pub position_m: [f64; 3],
    pub velocity_ms: [f64; 3],
    pub mass_kg: f64,
    pub dry_mass_kg: f64,
    pub thrust_max_n: f64,
    pub thrust_min_n: f64,
    pub isp_s: f64,
    pub gravity_ms2: f64,
    pub glideslope_from_vertical_deg: f64,
    pub tilt_deg: f64,
    pub nodes: usize,
    pub admm_iterations: usize,
    pub rho_control: f64,
    pub rho_position: f64,
}

impl Default for LunarLandingConfig {
    fn default() -> Self {
        Self {
            position_m: [0.0; 3],
            velocity_ms: [0.0; 3],
            mass_kg: 1500.0,
            dry_mass_kg: 700.0,
            thrust_max_n: 16000.0,
            thrust_min_n: 1000.0,
            isp_s: 311.0,
            gravity_ms2: 1.625,
            glideslope_from_vertical_deg: 75.0,
            tilt_deg: 35.0,
            nodes: 40,
            admm_iterations: 400,
            rho_control: 1.0,
            rho_position: 1.0,
        }
    }
}

#[derive(Clone, Copy)]
pub struct LunarLayout {
    pub nodes: usize,
    pub dt: f64,
    pub alpha: f64,
    pub columns: usize,
    pub rows: usize,
}

pub fn lunar_layout(config: &LunarLandingConfig, time_of_flight_s: f64) -> LunarLayout {
    LunarLayout {
        nodes: config.nodes,
        dt: time_of_flight_s / config.nodes as f64,
        alpha: 1.0 / (config.isp_s * LANDING_G0),
        columns: 4 * config.nodes,
        rows: 7 * (config.nodes + 1),
    }
}

/// State [r(3), v(3), z] at every node for U = [u(3N), Gamma(N)].
pub fn rollout_landing(u: &[f64], config: &LunarLandingConfig, layout: &LunarLayout) -> Vec<f64> {
    let nodes = layout.nodes;
    let dt = layout.dt;
    let gravity = -config.gravity_ms2;
    let mut x = vec![0.0; layout.rows];
    let (mut rx, mut ry, mut rz) = (config.position_m[0], config.position_m[1], config.position_m[2]);
    let (mut vx, mut vy, mut vz) = (config.velocity_ms[0], config.velocity_ms[1], config.velocity_ms[2]);
    let mut z = config.mass_kg.ln();
    x[0] = rx; x[1] = ry; x[2] = rz; x[3] = vx; x[4] = vy; x[5] = vz; x[6] = z;
    for k in 0..nodes {
        let ux = u[3 * k];
        let uy = u[3 * k + 1];
        let uz = u[3 * k + 2];
        let gamma = u[3 * nodes + k];
        let ax = ux;
        let ay = uy;
        let az = uz + gravity;
        rx += vx * dt + 0.5 * ax * dt * dt;
        ry += vy * dt + 0.5 * ay * dt * dt;
        rz += vz * dt + 0.5 * az * dt * dt;
        vx += ax * dt;
        vy += ay * dt;
        vz += az * dt;
        z -= layout.alpha * gamma * dt;
        let o = 7 * (k + 1);
        x[o] = rx; x[o + 1] = ry; x[o + 2] = rz;
        x[o + 3] = vx; x[o + 4] = vy; x[o + 5] = vz;
        x[o + 6] = z;
    }
    x
}

fn dense_cholesky(a: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let n = a.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if sum <= 1e-14 {
                    return None;
                }
                l[i][i] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    Some(l)
}

fn dense_cholesky_solve(l: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut y = vec![0.0; n];
    for i in 0..n {
        let mut sum = b[i];
        for k in 0..i {
            sum -= l[i][k] * y[k];
        }
        y[i] = sum / l[i][i];
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut sum = y[i];
        for k in (i + 1)..n {
            sum -= l[k][i] * x[k];
        }
        x[i] = sum / l[i][i];
    }
    x
}

fn dense_solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut m: Vec<Vec<f64>> = a.iter().enumerate().map(|(i, row)| {
        let mut r = row.clone();
        r.push(b[i]);
        r
    }).collect();
    for col in 0..n {
        let mut pivot = col;
        for row in (col + 1)..n {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col].abs() < 1e-18 {
            return None;
        }
        m.swap(col, pivot);
        let p = m[col][col];
        for j in col..=n {
            m[col][j] /= p;
        }
        for row in 0..n {
            if row == col {
                continue;
            }
            let factor = m[row][col];
            if factor == 0.0 {
                continue;
            }
            for j in col..=n {
                m[row][j] -= factor * m[col][j];
            }
        }
    }
    Some((0..n).map(|i| m[i][n]).collect())
}

/// Euclidean projection onto { ||r_xy|| <= r_z tan(theta), r_z >= 0 }.
pub fn project_glideslope(r: [f64; 3], tan_theta: f64) -> [f64; 3] {
    let slope = tan_theta.max(1e-9);
    let xy = (r[0] * r[0] + r[1] * r[1]).sqrt();
    let y = r[2] * slope;
    if xy <= y && y >= 0.0 {
        return r;
    }
    if y <= -xy {
        return [0.0, 0.0, 0.0];
    }
    let t = 0.5 * (xy + y);
    let scale = t / xy.max(1e-12);
    [r[0] * scale, r[1] * scale, t / slope]
}

/// Exact projection onto the spherical cap { ||u|| <= gamma, u_z >= gamma cos(theta) }.
pub fn project_thrust_cap(u: [f64; 3], gamma: f64, cos_tilt: f64) -> [f64; 3] {
    let g = gamma.max(0.0);
    let c = cos_tilt.clamp(-1.0, 1.0);
    let n = norm3(u);
    if n <= g && u[2] >= c * g {
        return u;
    }
    let xy = (u[0] * u[0] + u[1] * u[1]).sqrt();
    let radius = g * (1.0 - c * c).max(0.0).sqrt();
    let circle = || {
        let s = radius / xy.max(1e-12);
        [u[0] * s, u[1] * s, c * g]
    };
    if u[2] < c * g {
        return if xy <= radius { [u[0], u[1], c * g] } else { circle() };
    }
    let s = g / n.max(1e-12);
    let scaled = [u[0] * s, u[1] * s, u[2] * s];
    if scaled[2] >= c * g { scaled } else { circle() }
}

pub fn project_thrust_set(u: [f64; 3], gamma: f64, z: f64, config: &LunarLandingConfig) -> ([f64; 3], f64) {
    let mass = z.max(config.dry_mass_kg.max(1e-6).ln()).exp();
    let g_min = config.thrust_min_n / mass;
    let g_max = config.thrust_max_n / mass;
    let g = gamma.clamp(g_min, g_max);
    let cos_tilt = (config.tilt_deg * std::f64::consts::PI / 180.0).cos();
    (project_thrust_cap(u, g, cos_tilt), g)
}

#[derive(Clone)]
pub struct LunarFixedTime {
    pub u: Vec<f64>,
    pub x: Vec<f64>,
    pub propellant_kg: f64,
    pub terminal_position_error_m: f64,
    pub terminal_velocity_ms: f64,
    pub max_cone_violation: f64,
    pub max_glideslope_violation_m: f64,
}

struct LunarAffine {
    r: Vec<Vec<f64>>,
    d_r: Vec<f64>,
    e: Vec<Vec<f64>>,
    b_terminal: Vec<f64>,
    c: Vec<f64>,
}

fn build_lunar_affine(config: &LunarLandingConfig, layout: &LunarLayout) -> LunarAffine {
    let nodes = layout.nodes;
    let columns = layout.columns;
    let rows = layout.rows;
    let zero = vec![0.0; columns];
    let d = rollout_landing(&zero, config, layout);
    let mut phi = vec![vec![0.0; columns]; rows];
    for j in 0..columns {
        let mut basis = vec![0.0; columns];
        basis[j] = 1.0;
        let x = rollout_landing(&basis, config, layout);
        for i in 0..rows {
            phi[i][j] = x[i] - d[i];
        }
    }
    let mut r = vec![vec![0.0; columns]; 3 * nodes];
    let mut d_r = vec![0.0; 3 * nodes];
    for k in 0..nodes {
        for a in 0..3 {
            d_r[3 * k + a] = d[7 * k + a] / LANDING_POSITION_SCALE;
            for j in 0..columns {
                r[3 * k + a][j] = phi[7 * k + a][j] / LANDING_POSITION_SCALE;
            }
        }
    }
    let mut e = vec![vec![0.0; columns]; 6];
    let mut b_terminal = vec![0.0; 6];
    for i in 0..6 {
        let scale = if i < 3 { LANDING_POSITION_SCALE } else { LANDING_VELOCITY_SCALE };
        for j in 0..columns {
            e[i][j] = phi[7 * nodes + i][j] / scale;
        }
        b_terminal[i] = -d[7 * nodes + i] / scale;
    }
    let mut c = vec![0.0; columns];
    for k in 0..nodes {
        c[3 * nodes + k] = layout.dt;
    }
    LunarAffine { r, d_r, e, b_terminal, c }
}

/// Fixed-time LCvx ADMM core (no bisection or polish), for parity and reuse.
pub fn solve_lunar_landing_fixed_time(config: &LunarLandingConfig, time_of_flight_s: f64) -> LunarFixedTime {
    let layout = lunar_layout(config, time_of_flight_s);
    let affine = build_lunar_affine(config, &layout);
    let nodes = layout.nodes;
    let columns = layout.columns;
    let rho_control = config.rho_control;
    let rho_position = config.rho_position;

    let mut h = vec![vec![0.0; columns]; columns];
    for i in 0..columns {
        h[i][i] = rho_control;
    }
    for k in 0..nodes {
        for a in 0..3 {
            let row = &affine.r[3 * k + a];
            for i in 0..columns {
                let value = row[i];
                if value == 0.0 {
                    continue;
                }
                for j in 0..columns {
                    h[i][j] += rho_position * value * row[j];
                }
            }
        }
    }
    for i in 0..columns {
        h[i][i] += 1e-9;
    }
    let l = dense_cholesky(&h).expect("lunar-landing: KKT matrix is not positive definite");
    let mut h_inv_e_t = vec![vec![0.0; 6]; columns];
    for col in 0..6 {
        let solution = dense_cholesky_solve(&l, &affine.e[col]);
        for i in 0..columns {
            h_inv_e_t[i][col] = solution[i];
        }
    }
    let mut s = vec![vec![0.0; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let mut total = 0.0;
            for k in 0..columns {
                total += affine.e[i][k] * h_inv_e_t[k][j];
            }
            s[i][j] = total;
        }
    }

    let mut u = vec![0.0; columns];
    let gravity = -config.gravity_ms2;
    let omega = 4.0 / time_of_flight_s;
    let kp = omega * omega;
    let kd = 2.0 * omega;
    let mut seed_r = config.position_m;
    let mut seed_v = config.velocity_ms;
    for k in 0..nodes {
        let mut acc = [0.0; 3];
        for axis in 0..3 {
            acc[axis] = -kp * seed_r[axis] - kd * seed_v[axis] - if axis == 2 { gravity } else { 0.0 };
        }
        u[3 * k] = acc[0];
        u[3 * k + 1] = acc[1];
        u[3 * k + 2] = acc[2];
        u[3 * nodes + k] = norm3(acc);
        let dt = layout.dt;
        seed_r = [
            seed_r[0] + seed_v[0] * dt + 0.5 * acc[0] * dt * dt,
            seed_r[1] + seed_v[1] * dt + 0.5 * acc[1] * dt * dt,
            seed_r[2] + seed_v[2] * dt + 0.5 * (acc[2] + gravity) * dt * dt,
        ];
        seed_v = [
            seed_v[0] + acc[0] * dt,
            seed_v[1] + acc[1] * dt,
            seed_v[2] + (acc[2] + gravity) * dt,
        ];
    }

    let mut w = u.clone();
    let mut x = rollout_landing(&u, config, &layout);
    let mut r_copy = vec![0.0; 3 * nodes];
    for k in 0..nodes {
        for a in 0..3 {
            let mut total = affine.d_r[3 * k + a];
            for j in 0..columns {
                total += affine.r[3 * k + a][j] * u[j];
            }
            r_copy[3 * k + a] = total;
        }
    }
    let mut lambda_c = vec![0.0; columns];
    for k in 0..nodes {
        lambda_c[3 * nodes + k] = -layout.dt / rho_control;
    }
    let mut lambda_r = vec![0.0; 3 * nodes];
    let tan_theta = (config.glideslope_from_vertical_deg * std::f64::consts::PI / 180.0).tan();

    for _ in 0..config.admm_iterations {
        let mut rhs = vec![0.0; columns];
        for j in 0..columns {
            rhs[j] = -affine.c[j] + rho_control * (w[j] - lambda_c[j]);
        }
        let mut target = vec![0.0; 3 * nodes];
        for i in 0..3 * nodes {
            target[i] = r_copy[i] - affine.d_r[i] - lambda_r[i];
        }
        let mut r_t = vec![0.0; columns];
        for k in 0..nodes {
            for a in 0..3 {
                let value = target[3 * k + a];
                if value == 0.0 {
                    continue;
                }
                let row = &affine.r[3 * k + a];
                for j in 0..columns {
                    r_t[j] += row[j] * value;
                }
            }
        }
        for j in 0..columns {
            rhs[j] += rho_position * r_t[j];
        }

        let u0 = dense_cholesky_solve(&l, &rhs);
        let eta: Vec<f64> = (0..6)
            .map(|i| (0..columns).map(|j| affine.e[i][j] * u0[j]).sum())
            .collect();
        let nu = dense_solve(&s, &(0..6).map(|i| eta[i] - affine.b_terminal[i]).collect::<Vec<_>>());
        let Some(nu) = nu else { break };
        let next_u: Vec<f64> = (0..columns)
            .map(|j| u0[j] - (0..6).map(|i| h_inv_e_t[j][i] * nu[i]).sum::<f64>())
            .collect();

        let next_x = rollout_landing(&next_u, config, &layout);
        w = vec![0.0; columns];
        for k in 0..nodes {
            let (projected_u, projected_gamma) = project_thrust_set(
                [next_u[3 * k], next_u[3 * k + 1], next_u[3 * k + 2]],
                next_u[3 * nodes + k],
                next_x[7 * k + 6],
                config,
            );
            w[3 * k] = projected_u[0];
            w[3 * k + 1] = projected_u[1];
            w[3 * k + 2] = projected_u[2];
            w[3 * nodes + k] = projected_gamma;
        }
        let mut ru = vec![0.0; 3 * nodes];
        for k in 0..nodes {
            for a in 0..3 {
                let mut total = affine.d_r[3 * k + a];
                for j in 0..columns {
                    total += affine.r[3 * k + a][j] * next_u[j];
                }
                ru[3 * k + a] = total;
            }
        }
        for k in 0..nodes {
            let projected = project_glideslope(
                [ru[3 * k] + lambda_r[3 * k], ru[3 * k + 1] + lambda_r[3 * k + 1], ru[3 * k + 2] + lambda_r[3 * k + 2]],
                tan_theta,
            );
            r_copy[3 * k] = projected[0];
            r_copy[3 * k + 1] = projected[1];
            r_copy[3 * k + 2] = projected[2];
        }
        for j in 0..columns {
            lambda_c[j] += next_u[j] - w[j];
        }
        for i in 0..3 * nodes {
            lambda_r[i] += ru[i] - r_copy[i];
        }
        u = next_u;
        x = next_x;
    }

    let mut max_cone = 0.0_f64;
    let mut max_gs = 0.0_f64;
    let cos_tilt = (config.tilt_deg * std::f64::consts::PI / 180.0).cos();
    for k in 0..nodes {
        let mass = x[7 * k + 6].exp();
        let u_node = [u[3 * k], u[3 * k + 1], u[3 * k + 2]];
        let gamma = u[3 * nodes + k];
        let magnitude = norm3(u_node);
        max_cone = max_cone
            .max(magnitude - gamma)
            .max(config.thrust_min_n / mass - gamma)
            .max(gamma - config.thrust_max_n / mass)
            .max(gamma * cos_tilt - u_node[2]);
        max_gs = max_gs.max((x[7 * k] * x[7 * k] + x[7 * k + 1] * x[7 * k + 1]).sqrt() - x[7 * k + 2] * tan_theta);
    }
    LunarFixedTime {
        propellant_kg: config.mass_kg - x[7 * nodes + 6].exp(),
        terminal_position_error_m: (x[7 * nodes].powi(2) + x[7 * nodes + 1].powi(2) + x[7 * nodes + 2].powi(2)).sqrt(),
        terminal_velocity_ms: (x[7 * nodes + 3].powi(2) + x[7 * nodes + 4].powi(2) + x[7 * nodes + 5].powi(2)).sqrt(),
        max_cone_violation: max_cone,
        max_glideslope_violation_m: max_gs,
        u,
        x,
    }
}

/// Solve the fixed-time lunar landing seed and copy the guidance `U` (4N) and
/// state `X` (7(N+1)) into caller-allocated buffers.
///
/// `params` layout (18 doubles):
/// `[px, py, pz, vx, vy, vz, mass, dryMass, thrustMax, thrustMin, isp,
///   gravity, glideslopeDeg, tiltDeg, nodes, admmIterations, rhoControl,
///   rhoPosition]`.
/// Returns 1 on success and 0 on a null pointer or invalid node count.
#[no_mangle]
pub extern "C" fn aether_solve_lunar_landing(
    params: *const f64,
    time_of_flight_s: f64,
    u_out: *mut f64,
    x_out: *mut f64,
) -> u32 {
    if params.is_null() || u_out.is_null() || x_out.is_null() || !time_of_flight_s.is_finite() || time_of_flight_s <= 0.0 {
        return 0;
    }
    let p = unsafe { std::slice::from_raw_parts(params, 18) };
    let nodes = (p[14] as usize).clamp(2, 512);
    let config = LunarLandingConfig {
        position_m: [p[0], p[1], p[2]],
        velocity_ms: [p[3], p[4], p[5]],
        mass_kg: p[6],
        dry_mass_kg: p[7],
        thrust_max_n: p[8],
        thrust_min_n: p[9],
        isp_s: p[10],
        gravity_ms2: p[11],
        glideslope_from_vertical_deg: p[12],
        tilt_deg: p[13],
        nodes,
        admm_iterations: (p[15] as usize).clamp(1, 20000),
        rho_control: p[16],
        rho_position: p[17],
    };
    let result = solve_lunar_landing_fixed_time(&config, time_of_flight_s);
    if result.u.len() < 4 * nodes || result.x.len() < 7 * (nodes + 1) {
        return 0;
    }
    unsafe {
        std::ptr::copy_nonoverlapping(result.u.as_ptr(), u_out, 4 * nodes);
        std::ptr::copy_nonoverlapping(result.x.as_ptr(), x_out, 7 * (nodes + 1));
    }
    1
}

#[cfg(test)]
mod formation_tests {
    use super::*;

    #[test]
    fn th_stm_reduces_to_cw_on_a_circular_reference() {
        let stm = {
            let (_, stm, _) = th_propagate(MU_EARTH, 10000.0, 0.0, &[0.0; 6], 0.0, 1.1, 1e-12, 0.1);
            stm
        };
        let initial = [12.0, -7.0, 4.0, 0.03, -0.02, 0.01];
        let predicted = mat6_vec(&stm, &initial);
        let c = 1.1f64.cos();
        let s = 1.1f64.sin();
        let cw = [
            (4.0 - 3.0 * c) * initial[0] + s * initial[3] + 2.0 * (1.0 - c) * initial[4],
            6.0 * (s - 1.1) * initial[0] + initial[1] + 2.0 * (c - 1.0) * initial[3] + (4.0 * s - 3.0 * 1.1) * initial[4],
            initial[2] * c + initial[5] * s,
            3.0 * s * initial[0] + c * initial[3] + 2.0 * s * initial[4],
            -6.0 * (1.0 - c) * initial[0] - 2.0 * s * initial[3] + (4.0 * c - 3.0) * initial[4],
            -initial[2] * s + initial[5] * c,
        ];
        for i in 0..6 {
            assert!((predicted[i] - cw[i]).abs() < 1e-7, "component {i}: {} vs {}", predicted[i], cw[i]);
        }
    }

    #[test]
    fn th_stm_matches_finite_differences() {
        let (mu, a, e) = (MU_EARTH, 10000.0, 0.3);
        let (_, stm, _) = th_propagate(mu, a, e, &[0.0; 6], 0.4, 1.3, 1e-12, 0.1);
        let state = [10.0, -5.0, 3.0, 0.02, -0.01, 0.015];
        let h = 1e-6;
        for j in 0..6 {
            let mut plus = state;
            let mut minus = state;
            plus[j] += h;
            minus[j] -= h;
            let (fp, _, _) = th_propagate(mu, a, e, &plus, 0.4, 1.3, 1e-12, 0.1);
            let (fm, _, _) = th_propagate(mu, a, e, &minus, 0.4, 1.3, 1e-12, 0.1);
            for i in 0..6 {
                let numeric = (fp[i] - fm[i]) / (2.0 * h);
                assert!((numeric - stm[i][j]).abs() < 1e-5 * (1.0 + numeric.abs()), "i {i} j {j}");
            }
        }
    }

    #[test]
    fn dare_solution_satisfies_the_riccati_equation() {
        let (k, residual) = formation_lqr_gain(MU_EARTH, 10000.0, 0.3, 0.0, TAU / 60.0, 1.0, 10.0, 1e-4);
        assert!(residual < 1e-8, "dare residual {residual}");
        let (_, stm, control) = th_propagate(MU_EARTH, 10000.0, 0.3, &[0.0; 6], 0.0, TAU / 60.0, 1e-11, TAU / 480.0);
        // Closed loop A - B K: the gain must be finite and reduce a Lyapunov candidate.
        let mut q = [[0.0f64; 6]; 6];
        for i in 0..6 {
            q[i][i] = if i < 3 { 1.0 } else { 10.0 };
        }
        let (_, _, p) = formation_lqr_gain_from(MU_EARTH, 10000.0, 0.3, 0.0, TAU / 60.0, 1.0, 10.0, 1e-4, &q);
        let mut acl = stm;
        for i in 0..6 {
            for j in 0..6 {
                for l in 0..3 {
                    acl[i][j] -= control[i][l] * k[l][j];
                }
            }
        }
        let x = [-40.0, 25.0, -12.0, 0.001, 0.0, 0.0];
        let before = {
            let px = mat6_vec(&p, &x);
            (0..6).map(|i| x[i] * px[i]).sum::<f64>()
        };
        let next = mat6_vec(&acl, &x);
        let after = {
            let px = mat6_vec(&p, &next);
            (0..6).map(|i| next[i] * px[i]).sum::<f64>()
        };
        assert!(after < before, "Lyapunov candidate grew: {before} -> {after}");
        let _ = formation_lqr_simulation(MU_EARTH, 10000.0, 0.3, &[-40.0, 25.0, -12.0, 0.0, 0.0, 0.0], 60, 1.0, 10.0, 1e-4);
    }

    #[test]
    fn cr3bp_transfer_correction_converges() {
        let mu = 0.0121505856;
        let departure = [-mu - 0.0174, 0.0, 0.0];
        let tof = 0.8;
        let reference_velocity = [4.45, -9.58, 0.098];
        let target_state = integrate_dop853(
            |_t, y| cr3bp_derivative(y, mu),
            &[departure[0], departure[1], departure[2], reference_velocity[0], reference_velocity[1], reference_velocity[2]],
            0.0,
            tof,
            1e-12,
            0.05,
        );
        let target = [target_state[0], target_state[1], target_state[2]];
        let perturbed = [reference_velocity[0] * 1.0005, reference_velocity[1] * 0.9995, reference_velocity[2] + 0.0005];
        let result = cr3bp_target_velocity(mu, departure, perturbed, target, tof, 1e-5);
        assert!(result.is_some(), "corrector failed");
        let (velocity, error) = result.unwrap();
        assert!(error < 1e-5);
        assert!((velocity[0] - reference_velocity[0]).abs() < 0.2);
    }
}

#[cfg(test)]
mod shared_astro_vectors {
    use super::*;
    use std::fs;

    #[derive(Clone, Debug)]
    enum Json {
        Bool(bool),
        Num(f64),
        Str(String),
        Arr(Vec<Json>),
        Obj(Vec<(String, Json)>),
    }

    impl Json {
        fn get(&self, key: &str) -> &Json {
            if let Json::Obj(entries) = self {
                for (k, v) in entries {
                    if k == key {
                        return v;
                    }
                }
            }
            panic!("missing key {key}");
        }
        fn arr(&self) -> &[Json] {
            if let Json::Arr(items) = self { items } else { panic!("expected array") }
        }
        fn num(&self) -> f64 {
            if let Json::Num(value) = self { *value } else { panic!("expected number") }
        }
        fn string(&self) -> &str {
            if let Json::Str(value) = self { value } else { panic!("expected string") }
        }
        #[allow(dead_code)]
        fn boolean(&self) -> bool {
            if let Json::Bool(value) = self { *value } else { panic!("expected bool") }
        }
        fn vec3(&self) -> [f64; 3] {
            let items = self.arr();
            [items[0].num(), items[1].num(), items[2].num()]
        }
        fn numbers(&self) -> Vec<f64> {
            self.arr().iter().map(|item| item.num()).collect()
        }
    }

    struct Parser<'a> {
        bytes: &'a [u8],
        position: usize,
    }

    impl<'a> Parser<'a> {
        fn new(text: &'a str) -> Self {
            Self { bytes: text.as_bytes(), position: 0 }
        }
        fn skip(&mut self) {
            while let Some(byte) = self.bytes.get(self.position) {
                if matches!(byte, b' ' | b'\n' | b'\r' | b'\t') {
                    self.position += 1;
                } else {
                    break;
                }
            }
        }
        fn parse(&mut self) -> Json {
            self.skip();
            match self.bytes[self.position] {
                b'{' => self.object(),
                b'[' => self.array(),
                b'"' => self.string(),
                b't' => { self.position += 4; Json::Bool(true) }
                b'f' => { self.position += 5; Json::Bool(false) }
                b'n' => { self.position += 4; Json::Bool(false) }
                _ => self.number(),
            }
        }
        fn number(&mut self) -> Json {
            let start = self.position;
            while let Some(byte) = self.bytes.get(self.position) {
                if matches!(byte, b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9') {
                    self.position += 1;
                } else {
                    break;
                }
            }
            let text = std::str::from_utf8(&self.bytes[start..self.position]).unwrap();
            Json::Num(text.parse().unwrap())
        }
        fn string(&mut self) -> Json {
            self.position += 1;
            let mut out = String::new();
            while self.bytes[self.position] != b'"' {
                let byte = self.bytes[self.position];
                if byte == b'\\' {
                    self.position += 1;
                    let escaped = self.bytes[self.position];
                    out.push(match escaped {
                        b'n' => '\n',
                        b't' => '\t',
                        b'"' => '"',
                        b'\\' => '\\',
                        other => other as char,
                    });
                } else {
                    out.push(byte as char);
                }
                self.position += 1;
            }
            self.position += 1;
            Json::Str(out)
        }
        fn array(&mut self) -> Json {
            self.position += 1;
            let mut items = Vec::new();
            loop {
                self.skip();
                if self.bytes[self.position] == b']' {
                    self.position += 1;
                    break;
                }
                items.push(self.parse());
                self.skip();
                if self.bytes[self.position] == b',' {
                    self.position += 1;
                }
            }
            Json::Arr(items)
        }
        fn object(&mut self) -> Json {
            self.position += 1;
            let mut entries = Vec::new();
            loop {
                self.skip();
                if self.bytes[self.position] == b'}' {
                    self.position += 1;
                    break;
                }
                let Json::Str(key) = self.string() else { panic!("expected key") };
                self.skip();
                assert_eq!(self.bytes[self.position], b':');
                self.position += 1;
                let value = self.parse();
                entries.push((key, value));
                self.skip();
                if self.bytes[self.position] == b',' {
                    self.position += 1;
                }
            }
            Json::Obj(entries)
        }
    }

    fn fixture() -> Json {
        let raw = fs::read_to_string("../shared/astro-vectors.json").expect("read shared fixture");
        Parser::new(&raw).parse()
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9 * 1.0_f64.max(a.abs()).max(b.abs())
    }

    fn close_slice(got: &[f64], want: &[f64], label: &str) {
        assert_eq!(got.len(), want.len(), "{label} length");
        for (index, (a, b)) in got.iter().zip(want.iter()).enumerate() {
            assert!(close(*a, *b), "{label}[{index}]: {a} != {b}");
        }
    }

    #[test]
    fn multi_rev_lambert_matches_shared_vectors() {
        let root = fixture();
        for case in root.get("multiRevLambert").arr() {
            let solution = solve_lambert_multi_rev(
                case.get("r1").vec3(),
                case.get("r2").vec3(),
                case.get("tof").num(),
                case.get("mu").num(),
                case.get("revolutions").num() as usize,
                case.get("branch").string() == "left",
                true,
                80,
                1e-11,
            )
            .expect("lambert case");
            let expected = case.get("expected");
            close_slice(&solution.v1, &expected.get("v1").vec3(), "v1");
            close_slice(&solution.v2, &expected.get("v2").vec3(), "v2");
            assert!(close(solution.z, expected.get("z").num()));
            assert!(close(solution.tof_derivative, expected.get("tofDerivative").num()));
        }
    }

    #[test]
    fn sep_matches_shared_vectors() {
        let root = fixture();
        for case in root.get("sep").arr() {
            let config = SepConfig {
                mu: case.get("config").get("mu").num(),
                r0_km: case.get("config").get("r0Km").num(),
                rf_km: case.get("config").get("rfKm").num(),
                thrust_n: case.get("config").get("thrustN").num(),
                mass_kg: case.get("config").get("massKg").num(),
                isp_s: case.get("config").get("ispS").num(),
            };
            let arcs: Vec<SepArc> = case
                .get("arcs")
                .arr()
                .iter()
                .map(|arc| SepArc { throttle: arc.get("throttle").num(), angle_rad: arc.get("angleRad").num() })
                .collect();
            let result = propagate_sep(config, &arcs, case.get("durationS").num(), case.get("dtS").num());
            let expected = case.get("expected");
            let final_state = expected.get("final");
            assert!(close(result.final_state.r, final_state.get("r").num()));
            assert!(close(result.final_state.vr, final_state.get("vr").num()));
            assert!(close(result.final_state.vt, final_state.get("vt").num()));
            assert!(close(result.final_state.mass, final_state.get("mass").num()));
            assert!(close(result.delta_v, expected.get("deltaVKmS").num()));
        }
    }

    #[test]
    fn thrust_cap_projection_is_feasible() {
        let cap = project_thrust_cap([3.0, 0.0, 0.0], 1.0, 0.5_f64.sqrt());
        assert!(norm3(cap) <= 1.0 + 1e-12);
        assert!(cap[2] >= 0.5_f64.sqrt() - 1e-12);
    }

    #[test]
    fn glideslope_projection_is_feasible() {
        let outside = project_glideslope([100.0, 0.0, 1.0], 1.0);
        assert!((outside[0] * outside[0] + outside[1] * outside[1]).sqrt() <= outside[2] + 1e-9);
        assert_eq!(project_glideslope([1.0, 0.0, 10.0], 1.0), [1.0, 0.0, 10.0]);
    }

    #[test]
    fn multi_rev_branches_are_ordered() {
        let r1 = [7000.0, 0.0, 0.0];
        let r2 = [-3000.0, 6000.0, 1000.0];
        let left = solve_lambert_multi_rev(r1, r2, 9000.0, MU_EARTH, 1, true, true, 80, 1e-11).unwrap();
        let right = solve_lambert_multi_rev(r1, r2, 9000.0, MU_EARTH, 1, false, true, 80, 1e-11).unwrap();
        assert!(left.z < right.z);
        assert!(left.tof_derivative < 0.0);
        assert!(right.tof_derivative > 0.0);
    }

    #[test]
    fn sep_propagation_is_deterministic_and_loses_mass() {
        let config = SepConfig { mu: MU_EARTH, r0_km: 6778.0, rf_km: 8000.0, thrust_n: 2.0, mass_kg: 2000.0, isp_s: 3000.0 };
        let arcs = [SepArc { throttle: 1.0, angle_rad: 0.0 }];
        let a = propagate_sep(config, &arcs, 86400.0, 300.0);
        let b = propagate_sep(config, &arcs, 86400.0, 300.0);
        assert_eq!(a.final_state.r, b.final_state.r);
        assert!(a.final_state.mass <= config.mass_kg);
        assert!(a.delta_v >= 0.0);
    }

    #[test]
    fn lunar_landing_admm_matches_shared_vectors() {
        let root = fixture();
        for case in root.get("lunarLanding").arr() {
            let cfg = case.get("config");
            let initial = cfg.get("initialState");
            let config = LunarLandingConfig {
                position_m: initial.get("positionM").vec3(),
                velocity_ms: initial.get("velocityMS").vec3(),
                mass_kg: initial.get("massKg").num(),
                dry_mass_kg: cfg.get("dryMassKg").num(),
                thrust_max_n: cfg.get("thrustMaxN").num(),
                thrust_min_n: cfg.get("thrustMinN").num(),
                isp_s: cfg.get("ispS").num(),
                gravity_ms2: 1.625,
                glideslope_from_vertical_deg: cfg.get("glideslopeFromVerticalDeg").num(),
                tilt_deg: 35.0,
                nodes: cfg.get("nodes").num() as usize,
                admm_iterations: cfg.get("admmIterations").num() as usize,
                rho_control: 1.0,
                rho_position: cfg.get("rhoPosition").num(),
            };
            let result = solve_lunar_landing_fixed_time(&config, case.get("timeOfFlightS").num());
            let expected = case.get("expected");
            close_slice(&result.u, &expected.get("U").numbers(), "U");
            close_slice(&result.x, &expected.get("X").numbers(), "X");
            assert!(close(result.propellant_kg, expected.get("propellantKg").num()));
            assert!(close(result.terminal_position_error_m, expected.get("terminalPositionErrorM").num()));
            assert!(close(result.terminal_velocity_ms, expected.get("terminalVelocityMS").num()));
            assert!(close(result.max_cone_violation, expected.get("maxConeViolation").num()));
            assert!(close(result.max_glideslope_violation_m, expected.get("maxGlideslopeViolationM").num()));
        }
    }
    // ---------------------- 6-DOF descent parity ----------------------

    impl Json {
        fn vec4(&self) -> [f64; 4] {
            let items = self.arr();
            [items[0].num(), items[1].num(), items[2].num(), items[3].num()]
        }
    }

    fn descent_fixture() -> Json {
        let raw = fs::read_to_string("../shared/descent6dof-vectors.json").expect("read descent fixture");
        Parser::new(&raw).parse()
    }

    fn close_tol(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol * 1.0f64.max(a.abs()).max(b.abs())
    }

    fn slosh_model_of(node: &Json) -> SloshModel {
        SloshModel {
            frequency_rad_s: node.get("frequencyRadS").num(),
            damping_ratio: node.get("dampingRatio").num(),
            mass_fraction: node.get("massFraction").num(),
            lever_m: node.get("leverM").num(),
            active_damping_gain: node.get("activeDampingGain").num(),
        }
    }

    fn plant_of(node: &Json) -> DescentPlant {
        DescentPlant {
            inertia: node.get("inertia").vec3(),
            gimbal_lever_m: node.get("gimbalLeverM").num(),
            isp_s: node.get("ispS").num(),
            gravity: node.get("gravity").num(),
            dry_mass_kg: node.get("dryMassKg").num(),
            torque_max_nm: node.get("torqueMaxNm").num(),
            slosh: slosh_model_of(node.get("slosh")),
        }
    }

    fn hazard_of(node: &Json) -> TerrainHazard {
        let center = node.get("centerXy").arr();
        let center_xy = [center[0].num(), center[1].num()];
        if node.get("kind").string() == "cylinder" {
            TerrainHazard::Cylinder { center_xy, radius_m: node.get("radiusM").num(), top_m: node.get("topM").num() }
        } else {
            TerrainHazard::Cone {
                center_xy,
                base_radius_m: node.get("baseRadiusM").num(),
                height_m: node.get("heightM").num(),
                slope: node.get("slope").num(),
            }
        }
    }

    #[test]
    fn descent_dual_quaternion_matches_shared_vectors() {
        let root = descent_fixture();
        let tol = root.get("tolerance").num();
        for case in root.get("dualQuaternion").arr() {
            let attitude = case.get("attitude").vec4();
            let translation = case.get("translation").vec3();
            let pose = dual_quat_from_pose(attitude, translation);
            let (round_attitude, round_position) = dual_quat_to_pose(pose);
            let expected_pose = case.get("expectedPose");
            for i in 0..4 {
                assert!(close_tol(round_attitude[i], expected_pose.get("attitude").arr()[i].num(), tol));
            }
            for i in 0..3 {
                assert!(close_tol(round_position[i], expected_pose.get("position").arr()[i].num(), tol));
            }
            let second = dual_quat_from_pose(case.get("secondAttitude").vec4(), case.get("secondTranslation").vec3());
            let composed = dual_quat_multiply(pose, second);
            let expected = case.get("expectedComposed");
            for i in 0..4 {
                assert!(close_tol(composed.real[i], expected.get("real").arr()[i].num(), tol), "real[{i}]");
                assert!(close_tol(composed.dual[i], expected.get("dual").arr()[i].num(), tol), "dual[{i}]");
            }
            let point = dual_quat_transform_point(pose, case.get("point").vec3());
            for i in 0..3 {
                assert!(close_tol(point[i], case.get("expectedPoint").arr()[i].num(), tol));
            }
            let (error_position, error_angle) = dual_quat_pose_error(pose, composed);
            for i in 0..3 {
                assert!(close_tol(error_position[i], case.get("expectedError").get("position").arr()[i].num(), tol));
            }
            assert!(close_tol(error_angle, case.get("expectedError").get("angleRad").num(), tol));
        }
    }

    #[test]
    fn descent_hazard_projection_matches_shared_vectors() {
        let root = descent_fixture();
        let tol = root.get("tolerance").num();
        for case in root.get("hazardProjection").arr() {
            let hazards: Vec<TerrainHazard> = case.get("hazards").arr().iter().map(hazard_of).collect();
            let projected = project_hazards(case.get("position").vec3(), &hazards, case.get("marginM").num());
            for i in 0..3 {
                assert!(close_tol(projected[i], case.get("expectedProjected").arr()[i].num(), tol), "projected[{i}]");
            }
            let clearance = min_hazard_clearance(projected, &hazards);
            match case.get("expectedClearance") {
                Json::Num(value) => assert!(close_tol(clearance, *value, tol), "{clearance} != {value}"),
                _ => assert!(clearance.is_infinite()),
            }
            let cylinder = hazard_clearance(projected, hazards[0]);
            match case.get("expectedCylinderClearance") {
                Json::Num(value) => assert!(close_tol(cylinder, *value, tol), "{cylinder} != {value}"),
                _ => assert!(cylinder.is_infinite()),
            }
        }
    }

    #[test]
    fn descent_slosh_matches_shared_vectors() {
        let root = descent_fixture();
        let tol = root.get("tolerance").num();
        for case in root.get("slosh").arr() {
            let model = slosh_model_of(case.get("model"));
            let got = slosh_step(case.get("state").vec4(), {
                let items = case.get("lateralAccel").arr();
                [items[0].num(), items[1].num()]
            }, case.get("h").num(), &model);
            let expected = case.get("expected").arr();
            for i in 0..4 {
                assert!(close_tol(got[i], expected[i].num(), tol), "slosh[{i}]");
            }
        }
    }

    #[test]
    fn descent_rigid_body_derivative_matches_shared_vectors() {
        let root = descent_fixture();
        let tol = root.get("tolerance").num();
        for case in root.get("rigidBodyDerivative").arr() {
            let state_values = case.get("state").numbers();
            let control_values = case.get("control").numbers();
            let mut state = [0.0f64; 18];
            let mut control = [0.0f64; 7];
            for i in 0..18 { state[i] = state_values[i]; }
            for i in 0..7 { control[i] = control_values[i]; }
            let got = rigid_body_derivative(&state, &control, &plant_of(case.get("plant")));
            let expected = case.get("expected").arr();
            for i in 0..18 {
                assert!(close_tol(got[i], expected[i].num(), tol), "derivative[{i}]: {} != {}", got[i], expected[i].num());
            }
        }
    }

    #[test]
    fn descent_rk4_matches_shared_vectors() {
        let root = descent_fixture();
        let tol = root.get("tolerance").num();
        for case in root.get("rk4Step").arr() {
            let state_values = case.get("state").numbers();
            let control_values = case.get("control").numbers();
            let mut state = [0.0f64; 18];
            let mut control = [0.0f64; 7];
            for i in 0..18 { state[i] = state_values[i]; }
            for i in 0..7 { control[i] = control_values[i]; }
            let got = descent_rk4_step(&state, &control, case.get("dt").num(), &plant_of(case.get("plant")), case.get("substeps").num() as usize);
            let expected = case.get("expected").arr();
            for i in 0..18 {
                assert!(close_tol(got[i], expected[i].num(), tol), "rk4[{i}]: {} != {}", got[i], expected[i].num());
            }
        }
    }


}



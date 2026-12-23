//! Cross-runtime parity for the Rust RTN conjunction kernel against
//! shared/rtn-conjunction-vectors.json.

mod common;

use aether_orbital::rtn_conjunction::{
    collision_probability, covariance_eci_km2, plan_cw_avoidance, project_b_plane, refine_tca,
    relative_rtn_state, EARTH_ROTATION_RAD_S,
};
use aether_orbital::sgp4::{Record, Vec3};
use common::parse_json;

fn arr(values: &common::Json) -> [f64; 3] {
    let items = values.arr();
    [items[0].num(), items[1].num(), items[2].num()]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    Vec3 { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z }
}

#[test]
fn matches_shared_rtn_vectors() {
    let root = parse_json(include_str!("../../shared/rtn-conjunction-vectors.json"));
    let tolerances = root.get("tolerances");
    let t_rtn = tolerances.get("rtnKm").num();
    let t_tca = tolerances.get("tcaS").num();
    let t_pc = tolerances.get("probabilityRelative").num();
    let t_dv = tolerances.get("cwDeltaVKms").num();
    let t_relv = tolerances.get("relativeVelocityKms").num();

    for scenario in root.get("scenarios").arr() {
        let expected = scenario.get("expected");
        let mut primary = Record::from_tle(scenario.get("line1").text(), scenario.get("line2Primary").text());
        let mut secondary = Record::from_tle(scenario.get("line1").text(), scenario.get("line2Secondary").text());
        let sample_time = scenario.get("sampleTimeS").num();

        let (ra, va) = primary.sgp4(sample_time / 60.0).unwrap();
        let (rb, vb) = secondary.sgp4(sample_time / 60.0).unwrap();
        let (rtn_r, rtn_v) = relative_rtn_state(ra, va, sub(rb, ra), sub(vb, va), EARTH_ROTATION_RAD_S);
        let expected_rtn = expected.get("rtnAtSample");
        for axis in 0..3 {
            assert!((rtn_r[axis] - arr(expected_rtn.get("deltaR"))[axis]).abs() <= t_rtn, "deltaR[{axis}]");
            assert!((rtn_v[axis] - arr(expected_rtn.get("deltaV"))[axis]).abs() <= t_rtn, "deltaV[{axis}]");
        }

        let window = scenario.get("tcaWindowS").arr();
        let mut prop_a = |t: f64| primary.sgp4(t / 60.0);
        let mut prop_b = |t: f64| secondary.sgp4(t / 60.0);
        let tca = refine_tca(&mut prop_a, &mut prop_b, window[0].num(), window[1].num(), 64).expect("TCA");
        assert!((tca.tca_s - expected.get("tcaS").num()).abs() <= t_tca, "tca");
        assert!((tca.miss_km - expected.get("missKm").num()).abs() <= 1e-6, "miss");
        let expected_rel_v = arr(expected.get("relativeVelocityKms"));
        for axis in 0..3 {
            assert!((tca.relative_velocity_km_s[axis] - expected_rel_v[axis]).abs() <= t_relv, "relV[{axis}]");
        }

        let (ra_tca, va_tca) = primary.sgp4(tca.tca_s / 60.0).unwrap();
        let (rb_tca, vb_tca) = secondary.sgp4(tca.tca_s / 60.0).unwrap();
        let cov_a = covariance_eci_km2(arr(scenario.get("primarySigmaRtnKm")), ra_tca, va_tca);
        let cov_b = covariance_eci_km2(arr(scenario.get("secondarySigmaRtnKm")), rb_tca, vb_tca);
        let b_plane = project_b_plane(sub(rb_tca, ra_tca), sub(vb_tca, va_tca), cov_a, cov_b);
        let expected_b = expected.get("bPlane");
        assert!((b_plane.xi_km - expected_b.get("xiKm").num()).abs() <= 1e-6, "xi");
        assert!((b_plane.zeta_km - expected_b.get("zetaKm").num()).abs() <= 1e-6, "zeta");
        let probability = collision_probability(b_plane.xi_km, b_plane.zeta_km, b_plane.covariance, scenario.get("hardBodyKm").num());
        assert!((probability - expected_b.get("probability").num()).abs() <= t_pc * expected_b.get("probability").num(), "Pc");

        let cam = plan_cw_avoidance(
            arr(scenario.get("camStateRtn").get("deltaR")),
            arr(scenario.get("camStateRtn").get("deltaV")),
            scenario.get("camMeanMotionRadS").num(),
            scenario.get("camLeadS").num(),
            scenario.get("camTargetMissKm").num(),
            b_plane.covariance,
            scenario.get("hardBodyKm").num(),
        );
        let expected_cam = expected.get("cam");
        let expected_dv = arr(expected_cam.get("deltaVKms"));
        for axis in 0..3 {
            assert!((cam.delta_v_km_s[axis] - expected_dv[axis]).abs() <= t_dv, "dv[{axis}]");
        }
        assert!((cam.miss_before_km - expected_cam.get("missBeforeKm").num()).abs() <= 1e-6, "missBefore");
        assert!((cam.miss_after_km - expected_cam.get("missAfterKm").num()).abs() <= 1e-6, "missAfter");
    }
}

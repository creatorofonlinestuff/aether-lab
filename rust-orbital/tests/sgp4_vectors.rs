//! Cross-runtime parity for the Rust SGP4/SDP4 kernel against
//! shared/sgp4-vectors.json (generated from python-sgp4, Vallado lineage).

mod common;

use aether_orbital::sgp4::Record;
use common::parse_json;

#[test]
fn matches_shared_vectors() {
    let root = parse_json(include_str!("../../shared/sgp4-vectors.json"));
    let tolerance_km = root.get("toleranceKm").num();
    let tolerance_km_s = root.get("toleranceKmS").num();
    let cases = root.get("cases");
    assert!(!cases.entries().is_empty(), "fixture has no cases");
    for (name, case) in cases.entries() {
        let mut record = Record::from_tle(case.get("line1").text(), case.get("line2").text());
        for row in case.get("rows").arr() {
            let t = row.get("tMin").num();
            let (r, v) = record.sgp4(t).unwrap_or_else(|| panic!("{name} t={t} error {}", record.error));
            let expected_r = row.get("r").arr();
            let expected_v = row.get("v").arr();
            let got_r = [r.x, r.y, r.z];
            let got_v = [v.x, v.y, v.z];
            for axis in 0..3 {
                assert!(
                    (got_r[axis] - expected_r[axis].num()).abs() <= tolerance_km,
                    "{name} t={t} r[{axis}]: {} vs {}",
                    got_r[axis],
                    expected_r[axis].num()
                );
                assert!(
                    (got_v[axis] - expected_v[axis].num()).abs() <= tolerance_km_s,
                    "{name} t={t} v[{axis}]: {} vs {}",
                    got_v[axis],
                    expected_v[axis].num()
                );
            }
        }
    }
}

#[test]
fn selects_deep_space_branch() {
    let root = parse_json(include_str!("../../shared/sgp4-vectors.json"));
    let cases = root.get("cases");
    for name in ["MOLNIYA", "GEO", "GPS"] {
        let case = cases.get(name);
        assert!(Record::from_tle(case.get("line1").text(), case.get("line2").text()).is_deep_space(), "{name}");
    }
    let case = cases.get("LEO_ISS");
    assert!(!Record::from_tle(case.get("line1").text(), case.get("line2").text()).is_deep_space());
}

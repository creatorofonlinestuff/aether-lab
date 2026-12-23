//! Cross-runtime parity for the Rust SGP4/SDP4 kernel against
//! shared/sgp4-vectors.json (generated from python-sgp4, Vallado lineage).
//!
//! The crate is dependency-free, so the fixture is read with a small
//! JSON reader kept here in the integration test.

use aether_orbital::sgp4::Record;

#[derive(Debug, Clone)]
#[allow(dead_code)]
enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    fn get(&self, key: &str) -> &Json {
        match self {
            Json::Obj(entries) => entries
                .iter()
                .find(|(name, _)| name == key)
                .map(|(_, value)| value)
                .unwrap_or(&Json::Null),
            _ => &Json::Null,
        }
    }

    fn entries(&self) -> &[(String, Json)] {
        match self {
            Json::Obj(entries) => entries,
            _ => &[],
        }
    }

    fn arr(&self) -> &[Json] {
        match self {
            Json::Arr(items) => items,
            _ => &[],
        }
    }

    fn num(&self) -> f64 {
        match self {
            Json::Num(value) => *value,
            _ => f64::NAN,
        }
    }

    fn text(&self) -> &str {
        match self {
            Json::Str(value) => value,
            _ => "",
        }
    }
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(text: &'a str) -> Self {
        Parser { bytes: text.as_bytes(), pos: 0 }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && matches!(self.bytes[self.pos], b' ' | b'\t' | b'\r' | b'\n') {
            self.pos += 1;
        }
    }

    fn value(&mut self) -> Json {
        self.skip_ws();
        match self.bytes[self.pos] {
            b'{' => self.object(),
            b'[' => self.array(),
            b'"' => Json::Str(self.string()),
            b't' => {
                self.pos += 4;
                Json::Bool(true)
            }
            b'f' => {
                self.pos += 5;
                Json::Bool(false)
            }
            b'n' => {
                self.pos += 4;
                Json::Null
            }
            _ => self.number(),
        }
    }

    fn object(&mut self) -> Json {
        self.pos += 1;
        let mut entries = Vec::new();
        loop {
            self.skip_ws();
            if self.bytes[self.pos] == b'}' {
                self.pos += 1;
                break;
            }
            let key = self.string();
            self.skip_ws();
            self.pos += 1; // ':'
            let value = self.value();
            entries.push((key, value));
            self.skip_ws();
            if self.bytes[self.pos] == b',' {
                self.pos += 1;
            }
        }
        Json::Obj(entries)
    }

    fn array(&mut self) -> Json {
        self.pos += 1;
        let mut items = Vec::new();
        loop {
            self.skip_ws();
            if self.bytes[self.pos] == b']' {
                self.pos += 1;
                break;
            }
            items.push(self.value());
            self.skip_ws();
            if self.bytes[self.pos] == b',' {
                self.pos += 1;
            }
        }
        Json::Arr(items)
    }

    fn string(&mut self) -> String {
        self.pos += 1; // opening quote
        let mut out = String::new();
        while self.bytes[self.pos] != b'"' {
            let byte = self.bytes[self.pos];
            if byte == b'\\' {
                self.pos += 1;
                match self.bytes[self.pos] {
                    b'n' => out.push('\n'),
                    b't' => out.push('\t'),
                    b'r' => out.push('\r'),
                    b'u' => {
                        self.pos += 4;
                    }
                    other => out.push(other as char),
                }
            } else {
                out.push(byte as char);
            }
            self.pos += 1;
        }
        self.pos += 1; // closing quote
        out
    }

    fn number(&mut self) -> Json {
        let start = self.pos;
        while self.pos < self.bytes.len()
            && matches!(self.bytes[self.pos], b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9')
        {
            self.pos += 1;
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap();
        Json::Num(text.parse().unwrap())
    }
}

fn fixture() -> Json {
    Parser::new(include_str!("../../shared/sgp4-vectors.json")).value()
}

#[test]
fn matches_shared_vectors() {
    let root = fixture();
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
    let root = fixture();
    let cases = root.get("cases");
    for name in ["MOLNIYA", "GEO", "GPS"] {
        let case = cases.get(name);
        assert!(Record::from_tle(case.get("line1").text(), case.get("line2").text()).is_deep_space(), "{name}");
    }
    let case = cases.get("LEO_ISS");
    assert!(!Record::from_tle(case.get("line1").text(), case.get("line2").text()).is_deep_space());
}

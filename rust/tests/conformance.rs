use std::fs;
use std::path::Path;

use scheimpflug::{
    DofWedge, LensDef, Line3, Mat4, Plane3, Ray3, Vec3, dof_wedge, focal_plane, hinge_line,
    projection_matrix, sample_ray, signed_coc,
};
use serde::Deserialize;

const TOLERANCE: f64 = 1e-12;
const CONVERGENCE_TOLERANCE: f64 = 1e-11;

#[derive(Deserialize)]
struct Vec3Dto {
    x: f64,
    y: f64,
    z: f64,
}

impl Vec3Dto {
    fn to_vec3(&self) -> Vec3 {
        Vec3 {
            x: self.x,
            y: self.y,
            z: self.z,
        }
    }
}

#[derive(Deserialize)]
struct Plane3Dto {
    origin: Vec3Dto,
    normal: Vec3Dto,
}

impl Plane3Dto {
    fn to_plane(&self) -> Plane3 {
        Plane3 {
            origin: self.origin.to_vec3(),
            normal: self.normal.to_vec3(),
        }
    }
}

#[derive(Deserialize)]
struct Line3Dto {
    origin: Vec3Dto,
    direction: Vec3Dto,
}

impl Line3Dto {
    fn to_line(&self) -> Line3 {
        Line3 {
            origin: self.origin.to_vec3(),
            direction: self.direction.to_vec3(),
        }
    }
}

#[derive(Deserialize)]
struct Ray3Dto {
    origin: Vec3Dto,
    direction: Vec3Dto,
}

impl Ray3Dto {
    fn to_ray(&self) -> Ray3 {
        Ray3 {
            origin: self.origin.to_vec3(),
            direction: self.direction.to_vec3(),
        }
    }
}

#[derive(Deserialize)]
struct DofWedgeDto {
    near_plane: Plane3Dto,
    far_plane: Option<Plane3Dto>,
    hinge: Option<Line3Dto>,
}

impl DofWedgeDto {
    fn to_wedge(&self) -> DofWedge {
        DofWedge {
            near_plane: self.near_plane.to_plane(),
            far_plane: self.far_plane.as_ref().map(Plane3Dto::to_plane),
            hinge: self.hinge.as_ref().map(Line3Dto::to_line),
        }
    }
}

#[derive(Deserialize)]
struct LensDto {
    focal_length: f64,
    f_number: f64,
    focus_distance: f64,
    shift_x: f64,
    shift_y: f64,
    tilt_x: f64,
    tilt_y: f64,
    sensor_width: f64,
    sensor_height: f64,
}

impl LensDto {
    fn to_lens(&self) -> LensDef {
        LensDef {
            focal_length: self.focal_length,
            f_number: self.f_number,
            focus_distance: self.focus_distance,
            shift_x: self.shift_x,
            shift_y: self.shift_y,
            tilt_x: self.tilt_x,
            tilt_y: self.tilt_y,
            sensor_width: self.sensor_width,
            sensor_height: self.sensor_height,
        }
    }
}

#[derive(Deserialize)]
struct LensValidityCase {
    name: String,
    lens: LensDto,
    expected_valid: bool,
}

#[derive(Deserialize)]
struct ProjectionMatrixCase {
    name: String,
    lens: LensDto,
    near: f64,
    far: f64,
    expected: [f64; 16],
}

#[derive(Deserialize)]
struct FocalPlaneCase {
    name: String,
    lens: LensDto,
    expected: Plane3Dto,
}

#[derive(Deserialize)]
struct HingeLineCase {
    name: String,
    lens: LensDto,
    expected: Option<Line3Dto>,
}

#[derive(Deserialize)]
struct DofWedgeCase {
    name: String,
    lens: LensDto,
    max_coc: f64,
    expected: DofWedgeDto,
}

#[derive(Deserialize)]
struct SignedCocCase {
    name: String,
    point: Vec3Dto,
    lens: LensDto,
    expected: f64,
}

#[derive(Deserialize)]
struct SampleRayCase {
    name: String,
    sensor_uv: [f64; 2],
    aperture_uv: [f64; 2],
    lens: LensDto,
    expected: Ray3Dto,
}

#[derive(Deserialize)]
struct VectorSuite {
    lens_validity_cases: Vec<LensValidityCase>,
    projection_matrix_cases: Vec<ProjectionMatrixCase>,
    focal_plane_cases: Vec<FocalPlaneCase>,
    hinge_line_cases: Vec<HingeLineCase>,
    dof_wedge_cases: Vec<DofWedgeCase>,
    signed_coc_cases: Vec<SignedCocCase>,
    sample_ray_cases: Vec<SampleRayCase>,
}

fn load_suite() -> VectorSuite {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../vectors.json");
    let raw = fs::read_to_string(&path).expect("failed to read vectors.json");
    serde_json::from_str(&raw).expect("failed to parse vectors.json")
}

fn assert_close_within(actual: f64, expected: f64, tol: f64, context: &str) {
    let diff = (actual - expected).abs();
    assert!(
        actual.is_finite() && diff <= tol,
        "{context}: expected {expected}, got {actual} (diff={diff}, tol={tol})"
    );
}

fn assert_vec3_within(actual: Vec3, expected: Vec3, tol: f64, context: &str) {
    assert_close_within(actual.x, expected.x, tol, &format!("{context}.x"));
    assert_close_within(actual.y, expected.y, tol, &format!("{context}.y"));
    assert_close_within(actual.z, expected.z, tol, &format!("{context}.z"));
}

fn assert_plane_close(actual: Plane3, expected: Plane3, context: &str) {
    assert_vec3_within(actual.origin, expected.origin, TOLERANCE, &format!("{context}.origin"));
    assert_vec3_within(actual.normal, expected.normal, TOLERANCE, &format!("{context}.normal"));
}

fn assert_line_close(actual: Line3, expected: Line3, context: &str) {
    assert_vec3_within(actual.origin, expected.origin, TOLERANCE, &format!("{context}.origin"));
    assert_vec3_within(
        actual.direction,
        expected.direction,
        TOLERANCE,
        &format!("{context}.direction"),
    );
}

fn assert_same_f64(actual: f64, expected: f64, context: &str) {
    if expected.is_nan() {
        assert!(actual.is_nan(), "{context}: expected NaN, got {actual}");
    } else {
        assert_eq!(
            actual.to_bits(),
            expected.to_bits(),
            "{context}: expected {expected} ({:#x}), got {actual} ({:#x})",
            expected.to_bits(),
            actual.to_bits()
        );
    }
}

fn assert_same_vec3(actual: Vec3, expected: Vec3, context: &str) {
    assert_same_f64(actual.x, expected.x, &format!("{context}.x"));
    assert_same_f64(actual.y, expected.y, &format!("{context}.y"));
    assert_same_f64(actual.z, expected.z, &format!("{context}.z"));
}

fn try_intersect_ray_plane(ray: Ray3, plane: Plane3) -> Option<Vec3> {
    let denom = plane.normal.dot(ray.direction);
    if !denom.is_finite() || denom.abs() <= 1e-12 {
        return None;
    }
    let t = plane.normal.dot(plane.origin.sub(ray.origin)) / denom;
    if !t.is_finite() || t <= 0.0 {
        return None;
    }
    Some(ray.origin.add(ray.direction.scale(t)))
}

fn standard_lens() -> LensDef {
    LensDef {
        focal_length: 50.0,
        f_number: 2.0,
        focus_distance: 5000.0,
        shift_x: 0.0,
        shift_y: 0.0,
        tilt_x: 0.0,
        tilt_y: 0.0,
        sensor_width: 36.0,
        sensor_height: 24.0,
    }
}

#[test]
fn conformance_lens_validity_vectors() {
    let suite = load_suite();
    assert!(!suite.lens_validity_cases.is_empty());
    for case in &suite.lens_validity_cases {
        assert_eq!(
            case.lens.to_lens().is_valid(),
            case.expected_valid,
            "lens_validity case {}",
            case.name
        );
    }
}

#[test]
fn conformance_projection_matrix_vectors() {
    let suite = load_suite();
    assert!(!suite.projection_matrix_cases.is_empty());
    for case in &suite.projection_matrix_cases {
        let actual = projection_matrix(case.lens.to_lens(), case.near, case.far);
        for i in 0..16 {
            assert_close_within(
                actual.cols[i],
                case.expected[i],
                TOLERANCE,
                &format!("projection_matrix {} [{i}]", case.name),
            );
        }
    }
}

#[test]
fn conformance_focal_plane_vectors() {
    let suite = load_suite();
    assert!(!suite.focal_plane_cases.is_empty());
    for case in &suite.focal_plane_cases {
        let actual = focal_plane(case.lens.to_lens());
        assert_plane_close(
            actual,
            case.expected.to_plane(),
            &format!("focal_plane {}", case.name),
        );
    }
}

#[test]
fn conformance_hinge_line_vectors() {
    let suite = load_suite();
    assert!(!suite.hinge_line_cases.is_empty());
    for case in &suite.hinge_line_cases {
        let actual = hinge_line(case.lens.to_lens());
        match (actual, &case.expected) {
            (None, None) => {}
            (Some(a), Some(e)) => {
                assert_line_close(a, e.to_line(), &format!("hinge_line {}", case.name));
            }
            (a, e) => panic!(
                "hinge_line {}: expected {:?}, got {:?}",
                case.name,
                e.is_some(),
                a.is_some()
            ),
        }
    }
}

#[test]
fn conformance_dof_wedge_vectors() {
    let suite = load_suite();
    assert!(!suite.dof_wedge_cases.is_empty());
    for case in &suite.dof_wedge_cases {
        let actual = dof_wedge(case.lens.to_lens(), case.max_coc)
            .unwrap_or_else(|| panic!("dof_wedge {}: expected Some", case.name));
        let expected = case.expected.to_wedge();
        assert_plane_close(
            actual.near_plane,
            expected.near_plane,
            &format!("dof_wedge {}.near_plane", case.name),
        );
        match (actual.far_plane, expected.far_plane) {
            (None, None) => {}
            (Some(a), Some(e)) => {
                assert_plane_close(a, e, &format!("dof_wedge {}.far_plane", case.name));
            }
            (a, e) => panic!(
                "dof_wedge {} far_plane: expected {}, got {}",
                case.name,
                e.is_some(),
                a.is_some()
            ),
        }
        match (actual.hinge, expected.hinge) {
            (None, None) => {}
            (Some(a), Some(e)) => {
                assert_line_close(a, e, &format!("dof_wedge {}.hinge", case.name));
            }
            (a, e) => panic!(
                "dof_wedge {} hinge: expected {}, got {}",
                case.name,
                e.is_some(),
                a.is_some()
            ),
        }
    }
}

#[test]
fn conformance_signed_coc_vectors() {
    let suite = load_suite();
    assert!(!suite.signed_coc_cases.is_empty());
    for case in &suite.signed_coc_cases {
        let actual = signed_coc(case.point.to_vec3(), case.lens.to_lens());
        assert_close_within(
            actual,
            case.expected,
            TOLERANCE,
            &format!("signed_coc {}", case.name),
        );
    }
}

#[test]
fn conformance_sample_ray_vectors() {
    let suite = load_suite();
    assert!(!suite.sample_ray_cases.is_empty());
    for case in &suite.sample_ray_cases {
        let actual = sample_ray(case.sensor_uv, case.aperture_uv, case.lens.to_lens());
        let expected = case.expected.to_ray();
        assert_vec3_within(
            actual.origin,
            expected.origin,
            TOLERANCE,
            &format!("sample_ray {}.origin", case.name),
        );
        assert_vec3_within(
            actual.direction,
            expected.direction,
            TOLERANCE,
            &format!("sample_ray {}.direction", case.name),
        );
    }
}

#[test]
fn property_vertical_lines_stay_parallel_under_shift() {
    let lens = LensDef {
        shift_x: 7.25,
        shift_y: -9.5,
        ..standard_lens()
    };
    let near = 10.0;
    let far = 20000.0;
    let proj = projection_matrix(lens, near, far);
    for x in [-1000.0, -250.0, 0.0, 420.0, 1500.0] {
        for z in [-50.0, -500.0, -5000.0] {
            let ref_ndc = proj.project_point(Vec3 { x, y: 0.0, z }).unwrap();
            for y in [-2000.0, -300.0, 150.0, 1800.0] {
                let p_ndc = proj.project_point(Vec3 { x, y, z }).unwrap();
                assert_close_within(p_ndc.x, ref_ndc.x, TOLERANCE, "parallel vertical x_ndc");
            }
        }
    }
    let z_near = proj
        .project_point(Vec3 {
            x: 0.0,
            y: 0.0,
            z: -near,
        })
        .unwrap();
    let z_far = proj
        .project_point(Vec3 {
            x: 0.0,
            y: 0.0,
            z: -far,
        })
        .unwrap();
    assert_close_within(z_near.z, -1.0, TOLERANCE, "near plane z_ndc");
    assert_close_within(z_far.z, 1.0, TOLERANCE, "far plane z_ndc");
}

#[test]
fn property_projection_matches_chief_ray_ndc() {
    let lens = LensDef {
        focal_length: 35.0,
        focus_distance: 1800.0,
        shift_x: -4.2,
        shift_y: 6.1,
        tilt_x: 0.11,
        tilt_y: -0.07,
        ..standard_lens()
    };
    let proj = projection_matrix(lens, 1.0, 10000.0);
    for u in [0.0, 0.15, 0.5, 0.8, 1.0] {
        for v in [0.0, 0.25, 0.5, 0.72, 1.0] {
            let ray = sample_ray([u, v], [0.0, 0.0], lens);
            assert_same_vec3(ray.origin, Vec3::ZERO, "chief ray origin");
            let ndc = proj.project_point(ray.direction.scale(500.0)).unwrap();
            assert_close_within(ndc.x, 2.0 * u - 1.0, TOLERANCE, "chief ray ndc.x");
            assert_close_within(ndc.y, 2.0 * v - 1.0, TOLERANCE, "chief ray ndc.y");
        }
    }
}

#[test]
fn property_scheimpflug_and_hinge_intersections() {
    let lenses = [
        LensDef {
            focus_distance: 2000.0,
            tilt_x: 0.1,
            ..standard_lens()
        },
        LensDef {
            focus_distance: 2000.0,
            tilt_y: -0.14,
            ..standard_lens()
        },
        LensDef {
            focus_distance: 3000.0,
            shift_x: 5.0,
            shift_y: -3.5,
            tilt_x: 0.09,
            tilt_y: 0.07,
            ..standard_lens()
        },
        LensDef {
            focus_distance: 2000.0,
            f_number: 4.0,
            tilt_x: 0.45,
            tilt_y: -0.2,
            ..standard_lens()
        },
    ];
    for lens in lenses {
        let f = lens.focal_length;
        let s_i = (f * lens.focus_distance) / (lens.focus_distance - f);
        let n_l = Vec3 {
            x: lens.tilt_y.tan(),
            y: -lens.tilt_x.tan(),
            z: 1.0,
        }
        .normalize();

        let fp = focal_plane(lens);
        let hinge = hinge_line(lens).expect("tilted lens must have hinge line");
        let wedge = dof_wedge(lens, 0.03).expect("tilted lens must have dof wedge");

        assert_close_within(hinge.direction.length(), 1.0, TOLERANCE, "hinge dir unit");
        assert_close_within(hinge.origin.z, 0.0, TOLERANCE, "hinge origin z=0");
        assert_close_within(hinge.direction.z, 0.0, TOLERANCE, "hinge dir z=0");

        let scheimpflug_anchor = Vec3 {
            x: hinge.origin.x * (s_i * n_l.z / f),
            y: hinge.origin.y * (s_i * n_l.z / f),
            z: s_i,
        };
        assert_close_within(
            n_l.dot(scheimpflug_anchor),
            0.0,
            1e-10,
            "scheimpflug anchor on lens plane",
        );

        for t in [-500.0, -10.0, 0.0, 42.0, 500.0] {
            let p_hinge = hinge.origin.add(hinge.direction.scale(t));
            assert_close_within(
                n_l.dot(p_hinge) + f,
                0.0,
                1e-10,
                "hinge on front focal plane",
            );
            assert_close_within(
                fp.normal.dot(p_hinge.sub(fp.origin)),
                0.0,
                1e-10,
                "hinge on focal plane",
            );
            assert_close_within(
                wedge.near_plane.normal.dot(p_hinge.sub(wedge.near_plane.origin)),
                0.0,
                1e-10,
                "hinge on near dof plane",
            );
            if let Some(far_p) = wedge.far_plane {
                assert_close_within(
                    far_p.normal.dot(p_hinge.sub(far_p.origin)),
                    0.0,
                    1e-10,
                    "hinge on far dof plane",
                );
            }

            let p_sch = scheimpflug_anchor.add(hinge.direction.scale(t));
            assert_close_within(
                fp.normal.dot(p_sch.sub(fp.origin)),
                0.0,
                1e-10,
                "scheimpflug line on focal plane",
            );
        }
    }
}

#[test]
fn property_dof_wedge_matches_signed_coc() {
    let max_coc = 0.04;
    let lenses = [
        LensDef {
            focus_distance: 4000.0,
            f_number: 4.0,
            ..standard_lens()
        },
        LensDef {
            focus_distance: 2500.0,
            f_number: 2.8,
            tilt_x: 0.08,
            tilt_y: -0.05,
            ..standard_lens()
        },
    ];
    for lens in lenses {
        let wedge = dof_wedge(lens, max_coc).unwrap();
        for x in [-300.0, 0.0, 450.0] {
            for y in [-200.0, 0.0, 250.0] {
                let np = wedge.near_plane;
                let z_n = (np.normal.dot(np.origin) - np.normal.x * x - np.normal.y * y) / np.normal.z;
                if z_n < 0.0 {
                    assert_close_within(
                        signed_coc(Vec3 { x, y, z: z_n }, lens),
                        -max_coc,
                        TOLERANCE,
                        "signed_coc on near dof plane",
                    );
                }
                if let Some(fp) = wedge.far_plane {
                    let z_f =
                        (fp.normal.dot(fp.origin) - fp.normal.x * x - fp.normal.y * y) / fp.normal.z;
                    if z_f < 0.0 {
                        assert_close_within(
                            signed_coc(Vec3 { x, y, z: z_f }, lens),
                            max_coc,
                            TOLERANCE,
                            "signed_coc on far dof plane",
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn property_aperture_ray_convergence() {
    let lenses = [
        standard_lens(),
        LensDef {
            focus_distance: 1500.0,
            shift_x: 6.0,
            shift_y: -5.0,
            ..standard_lens()
        },
        LensDef {
            focus_distance: 2000.0,
            tilt_x: 0.1,
            ..standard_lens()
        },
        LensDef {
            focus_distance: 3000.0,
            f_number: 1.4,
            shift_x: -4.0,
            shift_y: 7.0,
            tilt_x: 0.08,
            tilt_y: -0.06,
            ..standard_lens()
        },
    ];
    let sensor_uvs = [[0.0, 0.0], [0.25, 0.75], [0.5, 0.5], [0.85, 0.15], [1.0, 1.0]];
    let mut aperture_uvs = Vec::new();
    for k in 0..12 {
        let angle = (k as f64) * std::f64::consts::TAU / 12.0;
        aperture_uvs.push([angle.cos(), angle.sin()]);
        aperture_uvs.push([0.5 * angle.cos(), 0.5 * angle.sin()]);
    }

    for lens in lenses {
        let fp = focal_plane(lens);
        let n_l = Vec3 {
            x: lens.tilt_y.tan(),
            y: -lens.tilt_x.tan(),
            z: 1.0,
        }
        .normalize();
        let max_r = 0.5 * lens.focal_length / lens.f_number;

        let mut converged_count = 0usize;
        for suv in sensor_uvs {
            let chief = sample_ray(suv, [0.0, 0.0], lens);
            assert_same_vec3(chief.origin, Vec3::ZERO, "chief origin exact zero");
            let Some(focus_pt) = try_intersect_ray_plane(chief, fp) else {
                for auv in &aperture_uvs {
                    let ray = sample_ray(suv, *auv, lens);
                    assert!(ray.origin.is_finite() && ray.direction.is_finite());
                    assert_close_within(ray.direction.length(), 1.0, TOLERANCE, "ray dir unit");
                    assert_close_within(n_l.dot(ray.origin), 0.0, TOLERANCE, "origin on lens plane");
                }
                continue;
            };
            converged_count += 1;

            for auv in &aperture_uvs {
                let ray = sample_ray(suv, *auv, lens);
                assert_close_within(ray.direction.length(), 1.0, TOLERANCE, "ray dir unit");
                assert_close_within(n_l.dot(ray.origin), 0.0, TOLERANCE, "origin on lens plane");
                assert!(
                    ray.origin.length() <= max_r + TOLERANCE,
                    "origin radius exceeds entrance pupil"
                );
                let perp_dist = focus_pt.sub(ray.origin).cross(ray.direction).length();
                assert!(
                    perp_dist <= CONVERGENCE_TOLERANCE,
                    "aperture ray misses focus_pt: perp_dist={perp_dist} (tol={CONVERGENCE_TOLERANCE})"
                );
                if fp.normal.dot(chief.direction).abs() >= 0.1 {
                    let hit = try_intersect_ray_plane(ray, fp)
                        .expect("converging aperture ray must hit focal plane");
                    let dist = hit.sub(focus_pt).length();
                    assert!(
                        dist <= CONVERGENCE_TOLERANCE,
                        "aperture ray failed to converge on plane: dist={dist} (tol={CONVERGENCE_TOLERANCE})"
                    );
                }
            }
        }
        assert!(converged_count > 0, "expected at least one forward-converging sensor_uv");
    }
}

#[test]
fn non_finite_and_neg_zero_guards() {
    let valid = standard_lens();
    let non_finite = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

    for val in non_finite {
        let mut bad = valid;
        bad.focal_length = val;
        assert!(!bad.is_valid());
        assert_eq!(projection_matrix(bad, 1.0, 100.0), Mat4::IDENTITY);
        assert_eq!(hinge_line(bad), None);
        assert_eq!(dof_wedge(bad, 0.03), None);
        assert_same_f64(
            signed_coc(Vec3 { x: 0.0, y: 0.0, z: -1000.0 }, bad),
            0.0,
            "signed_coc bad focal_length",
        );

        let mut bad = valid;
        bad.f_number = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.focus_distance = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.shift_x = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.shift_y = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.tilt_x = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.tilt_y = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.sensor_width = val;
        assert!(!bad.is_valid());
        let mut bad = valid;
        bad.sensor_height = val;
        assert!(!bad.is_valid());

        assert_eq!(projection_matrix(valid, val, 100.0), Mat4::IDENTITY);
        assert_eq!(projection_matrix(valid, 1.0, val), Mat4::IDENTITY);
        assert_eq!(dof_wedge(valid, val), None);
        assert_same_f64(
            signed_coc(Vec3 { x: val, y: 0.0, z: -1000.0 }, valid),
            0.0,
            "signed_coc non-finite x",
        );
        assert_same_f64(
            signed_coc(Vec3 { x: 0.0, y: val, z: -1000.0 }, valid),
            0.0,
            "signed_coc non-finite y",
        );
        assert_same_f64(
            signed_coc(Vec3 { x: 0.0, y: 0.0, z: val }, valid),
            0.0,
            "signed_coc non-finite z",
        );

        let r1 = sample_ray([val, 0.5], [0.0, 0.0], valid);
        assert_same_vec3(r1.origin, Vec3::ZERO, "sample_ray non-finite u origin");
        assert_same_vec3(r1.direction, Vec3::NEG_UNIT_Z, "sample_ray non-finite u dir");
        let r2 = sample_ray([0.5, 0.5], [val, 0.0], valid);
        assert_same_vec3(r2.origin, Vec3::ZERO, "sample_ray non-finite ax origin");
        assert_same_vec3(r2.direction, Vec3::NEG_UNIT_Z, "sample_ray non-finite ax dir");
    }

    assert_same_f64(
        signed_coc(Vec3 { x: 0.0, y: 0.0, z: 0.0 }, valid),
        0.0,
        "signed_coc z=0",
    );
    assert_same_f64(
        signed_coc(Vec3 { x: 0.0, y: 0.0, z: -0.0 }, valid),
        0.0,
        "signed_coc z=-0.0",
    );
    assert_same_f64(
        signed_coc(Vec3 { x: 0.0, y: 0.0, z: 500.0 }, valid),
        0.0,
        "signed_coc behind lens",
    );
    assert_same_f64(
        signed_coc(Vec3 { x: 0.0, y: 0.0, z: -5000.0 }, valid),
        0.0,
        "signed_coc exact focus +0.0",
    );

    let neg_zero_lens = LensDef {
        shift_x: -0.0,
        shift_y: -0.0,
        tilt_x: -0.0,
        tilt_y: -0.0,
        ..valid
    };
    assert!(neg_zero_lens.is_valid());
    let proj_nz = projection_matrix(neg_zero_lens, 10.0, 1000.0);
    let proj_pz = projection_matrix(valid, 10.0, 1000.0);
    for i in 0..16 {
        assert_same_f64(proj_nz.cols[i], proj_pz.cols[i], "neg-zero proj bit identity");
    }
    let fp_nz = focal_plane(neg_zero_lens);
    let fp_pz = focal_plane(valid);
    assert_same_vec3(fp_nz.origin, fp_pz.origin, "neg-zero fp origin");
    assert_same_vec3(fp_nz.normal, fp_pz.normal, "neg-zero fp normal");
    assert_eq!(hinge_line(neg_zero_lens), None);

    let r_nz = sample_ray([0.5, 0.5], [-0.0, -0.0], neg_zero_lens);
    assert_same_vec3(r_nz.origin, Vec3::ZERO, "neg-zero ray origin");
    assert_same_vec3(r_nz.direction, Vec3::NEG_UNIT_Z, "neg-zero ray dir");
}

#[cfg(feature = "serde")]
mod serde_conformance {
    use scheimpflug::{DofWedge, LensDef, Line3, Mat4, Plane3, Ray3, Vec3, dof_wedge, sample_ray};

    #[test]
    fn serde_roundtrip_all_types() {
        let lens = LensDef {
            focal_length: 50.0,
            f_number: 2.0,
            focus_distance: 2500.0,
            shift_x: 3.5,
            shift_y: -4.25,
            tilt_x: 0.08,
            tilt_y: -0.05,
            sensor_width: 36.0,
            sensor_height: 24.0,
        };
        let lens_back: LensDef =
            serde_json::from_str(&serde_json::to_string(&lens).unwrap()).unwrap();
        assert_eq!(lens_back, lens);

        let v = Vec3 {
            x: 1.5,
            y: -2.25,
            z: -300.0,
        };
        let v_back: Vec3 = serde_json::from_str(&serde_json::to_string(&v).unwrap()).unwrap();
        assert_eq!(v_back, v);

        let p = Plane3 {
            origin: v,
            normal: Vec3::UNIT_Z,
        };
        let p_back: Plane3 = serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(p_back, p);

        let l = Line3 {
            origin: v,
            direction: Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        };
        let l_back: Line3 = serde_json::from_str(&serde_json::to_string(&l).unwrap()).unwrap();
        assert_eq!(l_back, l);

        let r: Ray3 = sample_ray([0.3, 0.7], [0.2, -0.4], lens);
        let r_back: Ray3 = serde_json::from_str(&serde_json::to_string(&r).unwrap()).unwrap();
        assert_eq!(r_back, r);

        let m = Mat4::IDENTITY;
        let m_back: Mat4 = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(m_back, m);

        let w: DofWedge = dof_wedge(lens, 0.03).unwrap();
        let w_back: DofWedge = serde_json::from_str(&serde_json::to_string(&w).unwrap()).unwrap();
        assert_eq!(w_back, w);
    }

    #[test]
    fn serde_deny_unknown_fields_and_missing_fields() {
        assert!(serde_json::from_str::<Vec3>(r#"{"x":0,"y":0,"z":0,"w":1}"#).is_err());
        assert!(serde_json::from_str::<Vec3>(r#"{"x":0,"y":0}"#).is_err());
        assert!(
            serde_json::from_str::<Plane3>(
                r#"{"origin":{"x":0,"y":0,"z":0},"normal":{"x":0,"y":0,"z":1},"extra":1}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<Line3>(
                r#"{"origin":{"x":0,"y":0,"z":0},"direction":{"x":1,"y":0,"z":0},"extra":1}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<Ray3>(
                r#"{"origin":{"x":0,"y":0,"z":0},"direction":{"x":0,"y":0,"z":-1},"extra":1}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<Mat4>(
                r#"{"cols":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],"extra":1}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<LensDef>(
                r#"{"focal_length":50,"f_number":2,"focus_distance":1000,"shift_x":0,"shift_y":0,"tilt_x":0,"tilt_y":0,"sensor_width":36,"sensor_height":24,"extra":1}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<LensDef>(
                r#"{"focal_length":50,"f_number":2,"focus_distance":1000}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<DofWedge>(
                r#"{"near_plane":{"origin":{"x":0,"y":0,"z":-10},"normal":{"x":0,"y":0,"z":1}},"far_plane":null,"hinge":null,"extra":1}"#
            )
            .is_err()
        );
    }
}

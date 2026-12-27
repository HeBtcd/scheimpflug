#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    pub const UNIT_Z: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    pub const NEG_UNIT_Z: Self = Self {
        x: 0.0,
        y: 0.0,
        z: -1.0,
    };

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    pub fn cross(self, rhs: Self) -> Self {
        Self {
            x: self.y * rhs.z - self.z * rhs.y,
            y: self.z * rhs.x - self.x * rhs.z,
            z: self.x * rhs.y - self.y * rhs.x,
        }
    }

    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }

    pub fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }

    pub fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }

    pub fn scale(self, s: f64) -> Self {
        Self {
            x: self.x * s,
            y: self.y * s,
            z: self.z * s,
        }
    }

    pub fn normalize(self) -> Self {
        let len = self.length();
        if len == 0.0 || !len.is_finite() {
            return Self::ZERO;
        }
        self.scale(1.0 / len)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Plane3 {
    pub origin: Vec3,
    pub normal: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Line3 {
    pub origin: Vec3,
    pub direction: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Ray3 {
    pub origin: Vec3,
    pub direction: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Mat4 {
    pub cols: [f64; 16],
}

impl Mat4 {
    pub const IDENTITY: Self = Self {
        cols: [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ],
    };

    pub fn project_point(self, p: Vec3) -> Option<Vec3> {
        let c = &self.cols;
        let x = c[0] * p.x + c[4] * p.y + c[8] * p.z + c[12];
        let y = c[1] * p.x + c[5] * p.y + c[9] * p.z + c[13];
        let z = c[2] * p.x + c[6] * p.y + c[10] * p.z + c[14];
        let w = c[3] * p.x + c[7] * p.y + c[11] * p.z + c[15];
        if !w.is_finite() || w == 0.0 {
            return None;
        }
        let inv_w = 1.0 / w;
        let out = Vec3 {
            x: x * inv_w,
            y: y * inv_w,
            z: z * inv_w,
        };
        if out.is_finite() { Some(out) } else { None }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct LensDef {
    pub focal_length: f64,
    pub f_number: f64,
    pub focus_distance: f64,
    pub shift_x: f64,
    pub shift_y: f64,
    pub tilt_x: f64,
    pub tilt_y: f64,
    pub sensor_width: f64,
    pub sensor_height: f64,
}

impl LensDef {
    pub fn is_valid(&self) -> bool {
        let half_pi = std::f64::consts::FRAC_PI_2;
        self.focal_length.is_finite()
            && self.focal_length > 0.0
            && self.f_number.is_finite()
            && self.f_number > 0.0
            && self.focus_distance.is_finite()
            && self.focus_distance > self.focal_length
            && self.shift_x.is_finite()
            && self.shift_y.is_finite()
            && self.tilt_x.is_finite()
            && self.tilt_x.abs() < half_pi
            && self.tilt_y.is_finite()
            && self.tilt_y.abs() < half_pi
            && self.sensor_width.is_finite()
            && self.sensor_width > 0.0
            && self.sensor_height.is_finite()
            && self.sensor_height > 0.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct DofWedge {
    pub near_plane: Plane3,
    pub far_plane: Option<Plane3>,
    pub hinge: Option<Line3>,
}

#[inline]
fn image_distance(lens: &LensDef) -> f64 {
    (lens.focal_length * lens.focus_distance) / (lens.focus_distance - lens.focal_length)
}

#[inline]
fn clean_zero(x: f64) -> f64 {
    if x == 0.0 { 0.0 } else { x }
}

fn lens_normal(lens: &LensDef) -> Vec3 {
    if lens.tilt_x == 0.0 && lens.tilt_y == 0.0 {
        return Vec3::UNIT_Z;
    }
    let nx = clean_zero(lens.tilt_y.tan());
    let ny = clean_zero(-lens.tilt_x.tan());
    Vec3 {
        x: nx,
        y: ny,
        z: 1.0,
    }
    .normalize()
}

fn lens_basis(lens: &LensDef) -> (Vec3, Vec3, Vec3) {
    if lens.tilt_x == 0.0 && lens.tilt_y == 0.0 {
        return (
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Vec3::UNIT_Z,
        );
    }
    let n = lens_normal(lens);
    let u = Vec3 {
        x: n.z,
        y: 0.0,
        z: -n.x,
    }
    .normalize();
    let v = n.cross(u);
    (u, v, n)
}

fn plane_from_implicit(v: Vec3, d: f64) -> Option<Plane3> {
    let len_sq = v.dot(v);
    if !len_sq.is_finite() || len_sq == 0.0 {
        return None;
    }
    let len = len_sq.sqrt();
    let normal = Vec3 {
        x: clean_zero(v.x / len),
        y: clean_zero(v.y / len),
        z: clean_zero(v.z / len),
    };
    let scale = -d / len_sq;
    let origin = Vec3 {
        x: clean_zero(v.x * scale),
        y: clean_zero(v.y * scale),
        z: clean_zero(v.z * scale),
    };
    if !origin.is_finite() || !normal.is_finite() {
        return None;
    }
    Some(Plane3 { origin, normal })
}

pub fn projection_matrix(lens: LensDef, near: f64, far: f64) -> Mat4 {
    if !lens.is_valid() || !near.is_finite() || !far.is_finite() || near <= 0.0 || far <= near {
        return Mat4::IDENTITY;
    }
    let s_i = image_distance(&lens);
    let sx = clean_zero(lens.shift_x);
    let sy = clean_zero(lens.shift_y);
    let m0 = 2.0 * s_i / lens.sensor_width;
    let m5 = 2.0 * s_i / lens.sensor_height;
    let m8 = clean_zero(2.0 * sx / lens.sensor_width);
    let m9 = clean_zero(2.0 * sy / lens.sensor_height);
    let m10 = -(far + near) / (far - near);
    let m14 = (-2.0 * far * near) / (far - near);
    let out = Mat4 {
        cols: [
            m0, 0.0, 0.0, 0.0,
            0.0, m5, 0.0, 0.0,
            m8, m9, m10, -1.0,
            0.0, 0.0, m14, 0.0,
        ],
    };
    if out.cols.iter().all(|v| v.is_finite()) {
        out
    } else {
        Mat4::IDENTITY
    }
}

fn one_minus_nz(n: Vec3) -> f64 {
    (n.x * n.x + n.y * n.y) / (1.0 + n.z)
}

fn focal_plane_vector(lens: &LensDef, n: Vec3) -> (f64, Vec3) {
    let f = lens.focal_length;
    let s_o = lens.focus_distance;
    let diff = s_o - f;
    let s_i = (f * s_o) / diff;
    let vz = f * (f - s_o * one_minus_nz(n)) / diff;
    let v_f = Vec3 {
        x: s_i * n.x,
        y: s_i * n.y,
        z: vz,
    };
    (s_i, v_f)
}

pub fn focal_plane(lens: LensDef) -> Plane3 {
    if !lens.is_valid() {
        return Plane3 {
            origin: Vec3::ZERO,
            normal: Vec3::UNIT_Z,
        };
    }
    if lens.tilt_x == 0.0 && lens.tilt_y == 0.0 {
        return Plane3 {
            origin: Vec3 {
                x: 0.0,
                y: 0.0,
                z: -lens.focus_distance,
            },
            normal: Vec3::UNIT_Z,
        };
    }
    let f = lens.focal_length;
    let n = lens_normal(&lens);
    let (s_i, v_f) = focal_plane_vector(&lens, n);
    plane_from_implicit(v_f, s_i * f).unwrap_or(Plane3 {
        origin: Vec3::ZERO,
        normal: Vec3::UNIT_Z,
    })
}

pub fn hinge_line(lens: LensDef) -> Option<Line3> {
    if !lens.is_valid() || (lens.tilt_x == 0.0 && lens.tilt_y == 0.0) {
        return None;
    }
    let n = lens_normal(&lens);
    let xy_sq = n.x * n.x + n.y * n.y;
    if !xy_sq.is_finite() || xy_sq == 0.0 {
        return None;
    }
    let xy_len = xy_sq.sqrt();
    let f = lens.focal_length;
    let origin = Vec3 {
        x: clean_zero(-f * n.x / xy_sq),
        y: clean_zero(-f * n.y / xy_sq),
        z: 0.0,
    };
    let direction = Vec3 {
        x: clean_zero(-n.y / xy_len),
        y: clean_zero(n.x / xy_len),
        z: 0.0,
    };
    if !origin.is_finite() || !direction.is_finite() {
        return None;
    }
    Some(Line3 { origin, direction })
}

pub fn dof_wedge(lens: LensDef, max_coc: f64) -> Option<DofWedge> {
    if !lens.is_valid() || !max_coc.is_finite() || max_coc <= 0.0 {
        return None;
    }
    let f = lens.focal_length;
    let s_o = lens.focus_distance;
    let diff = s_o - f;
    let f2 = f * f;
    let nc = lens.f_number * max_coc;
    let is_untilted = lens.tilt_x == 0.0 && lens.tilt_y == 0.0;

    if is_untilted {
        let denom_near = f2 + nc * diff;
        if !denom_near.is_finite() || denom_near <= 0.0 {
            return None;
        }
        let z_near = -(s_o * f2) / denom_near;
        if !z_near.is_finite() {
            return None;
        }
        let near_plane = Plane3 {
            origin: Vec3 {
                x: 0.0,
                y: 0.0,
                z: clean_zero(z_near),
            },
            normal: Vec3::UNIT_Z,
        };
        let denom_far = f2 - nc * diff;
        let far_plane = if denom_far.is_finite() && denom_far > 0.0 {
            let z_far = -(s_o * f2) / denom_far;
            z_far.is_finite().then_some(Plane3 {
                origin: Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: clean_zero(z_far),
                },
                normal: Vec3::UNIT_Z,
            })
        } else {
            None
        };
        return Some(DofWedge {
            near_plane,
            far_plane,
            hinge: None,
        });
    }

    let n = lens_normal(&lens);
    let (s_i, v_f) = focal_plane_vector(&lens, n);
    let v_near = Vec3 {
        x: v_f.x,
        y: v_f.y,
        z: v_f.z + nc,
    };
    let v_far = Vec3 {
        x: v_f.x,
        y: v_f.y,
        z: v_f.z - nc,
    };
    let near_plane = plane_from_implicit(v_near, s_i * f)?;
    let far_plane = plane_from_implicit(v_far, s_i * f);
    Some(DofWedge {
        near_plane,
        far_plane,
        hinge: hinge_line(lens),
    })
}

pub fn signed_coc(point_cam: Vec3, lens: LensDef) -> f64 {
    if !lens.is_valid() || !point_cam.is_finite() || point_cam.z >= 0.0 {
        return 0.0;
    }
    let f = lens.focal_length;
    let s_o = lens.focus_distance;
    if lens.tilt_x == 0.0 && lens.tilt_y == 0.0 {
        let d = -point_cam.z;
        let coc = (f * f * (d - s_o)) / (lens.f_number * (s_o - f) * d);
        if !coc.is_finite() {
            return 0.0;
        }
        return clean_zero(coc);
    }
    let n = lens_normal(&lens);
    let (s_i, v_f) = focal_plane_vector(&lens, n);
    let num = v_f.dot(point_cam) + s_i * f;
    let coc = num / (lens.f_number * point_cam.z);
    if !coc.is_finite() {
        return 0.0;
    }
    clean_zero(coc)
}

pub fn sample_ray(sensor_uv: [f64; 2], aperture_uv: [f64; 2], lens: LensDef) -> Ray3 {
    let [u, v] = sensor_uv;
    let [ax, ay] = aperture_uv;
    if !lens.is_valid() || !u.is_finite() || !v.is_finite() || !ax.is_finite() || !ay.is_finite() {
        return Ray3 {
            origin: Vec3::ZERO,
            direction: Vec3::NEG_UNIT_Z,
        };
    }

    let f = lens.focal_length;
    let (u_l, v_l, n_l) = lens_basis(&lens);
    let (s_i, v_f) = focal_plane_vector(&lens, n_l);

    let r = 0.5 * f / lens.f_number;
    let origin = if ax == 0.0 && ay == 0.0 {
        Vec3::ZERO
    } else {
        let raw = u_l.scale(r * ax).add(v_l.scale(r * ay));
        Vec3 {
            x: clean_zero(raw.x),
            y: clean_zero(raw.y),
            z: clean_zero(raw.z),
        }
    };

    let chief = Vec3 {
        x: lens.shift_x + (u - 0.5) * lens.sensor_width,
        y: lens.shift_y + (v - 0.5) * lens.sensor_height,
        z: -s_i,
    };
    let chief_dir = chief.normalize();

    let denom = v_f.dot(chief);
    if !denom.is_finite() || denom >= 0.0 {
        return Ray3 {
            origin,
            direction: chief_dir,
        };
    }

    let t_focus = -(s_i * f) / denom;
    if !t_focus.is_finite() || t_focus <= 0.0 {
        return Ray3 {
            origin,
            direction: chief_dir,
        };
    }

    let focus_pt = chief.scale(t_focus);
    let direction = if ax == 0.0 && ay == 0.0 {
        chief_dir
    } else {
        let d = focus_pt.sub(origin).normalize();
        if d.is_finite() && d.length() > 0.0 {
            d
        } else {
            chief_dir
        }
    };

    Ray3 {
        origin,
        direction: Vec3 {
            x: clean_zero(direction.x),
            y: clean_zero(direction.y),
            z: clean_zero(direction.z),
        },
    }
}

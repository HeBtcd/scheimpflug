---
name: scheimpflug
description: Orthogonal 4-atom Scheimpflug / thin-lens tilt-shift optics kernel (off-axis projection matrix, tilted focal plane / hinge line / DoF wedge, signed physical CoC, and aperture-converging ray sampling) with matching Rust and TypeScript implementations and shared conformance vectors.
---

# Scheimpflug

Exact thin-lens tilt-shift optics kernel grounded in *Ray Tracing Gems II* (Andrew Kensler, "Tilt-Shift Rendering Using a Thin Lens Model"), implemented identically in Rust and TypeScript with zero runtime dependencies and verified against `vectors.json`.

## Repository Layout

- `vectors.json`: Shared conformance test suite (`lens_validity_cases`, `projection_matrix_cases`, `focal_plane_cases`, `hinge_line_cases`, `dof_wedge_cases`, `signed_coc_cases`, `sample_ray_cases`).
- `rust/`: Crate `scheimpflug` (`Cargo.toml`, `src/lib.rs`, `tests/conformance.rs`).
- `ts/`: Private ESM package (`package.json`, `src/index.ts`, `test/conformance.test.ts`).

## Coordinate Conventions & Units

- **Right-handed camera space** with the thin-lens optical center at the origin `(0, 0, 0)`:
  - `+X`: right
  - `+Y`: up
  - `-Z`: forward viewing direction (scene points in front of the lens have `z < 0`)
  - `+Z`: toward the sensor plane behind the lens
- **Consistent length unit** (typically millimeters): `focal_length`, `focus_distance`, `shift_x`, `shift_y`, `sensor_width`, `sensor_height`, `near`, `far`, `max_coc`, `point_cam`, and the returned `signed_coc` all share the same length unit.
- **Angles in radians**: `tilt_x` (pitch around `+X`), `tilt_y` (yaw around `+Y`), strictly inside `(-pi/2, +pi/2)`.
- **OpenGL NDC**: `projection_matrix` produces a column-major 4×4 matrix (`cols[col * 4 + row]`) mapping the frustum to NDC `x, y, z ∈ [-1, 1]` with `z = -near -> -1` and `z = -far -> +1`.
- **UV conventions**:
  - `sensor_uv = [u, v] ∈ [0, 1]^2`: `[0.5, 0.5]` is the sensor center, `[0, 0]` maps to NDC `(-1, -1)`, `[1, 1]` maps to NDC `(+1, +1)`.
  - `aperture_uv = [ax, ay]` in the unit disk (`ax^2 + ay^2 <= 1`): `[0, 0]` gives the chief ray through `(0, 0, 0)`.

## Shared Semantics & Validity Rules

### Types & Validity

- **`LensDef`** (`focal_length`, `f_number`, `focus_distance`, `shift_x`, `shift_y`, `tilt_x`, `tilt_y`, `sensor_width`, `sensor_height`; camelCase in TS):
  - Valid iff all 9 fields are finite, `focal_length > 0`, `f_number > 0`, `focus_distance > focal_length`, `sensor_width > 0`, `sensor_height > 0`, `|tilt_x| < pi/2`, and `|tilt_y| < pi/2`.
  - `shift_x`, `shift_y`, `tilt_x`, `tilt_y` accept `-0.0`, `0.0`, negative, and positive finite values.
- **`Vec3`** (`x`, `y`, `z`), **`Plane3`** (`origin`, `normal`), **`Line3`** (`origin`, `direction`), **`Ray3`** (`origin`, `direction`), **`Mat4`** (`cols`: 16 column-major numbers), **`DofWedge`** (`near_plane`, `far_plane` nullable, `hinge` nullable).

### Core Optical Identities

Let `f = focal_length`, `N = f_number`, `s_o = focus_distance`, `s_i = (f * s_o) / (s_o - f)` (image distance to the sensor plane `z = +s_i`).

The tilted lens plane passes through `(0, 0, 0)` with order-independent unit normal:
- Zero tilt (`tilt_x == 0 && tilt_y == 0`): `n_L = (0, 0, 1)`, `u_L = (1, 0, 0)`, `v_L = (0, 1, 0)`.
- General tilt: `n_L = normalize(tan(tilt_y), -tan(tilt_x), 1)`, `u_L = normalize(n_L.z, 0, -n_L.x)`, `v_L = n_L × u_L`.

Define `v_f = (s_i * n_L.x, s_i * n_L.y, f * (f - s_o * (n_L.x^2 + n_L.y^2) / (1 + n_L.z)) / (s_o - f))` (algebraically equal to `s_i * n_L - f * (0, 0, 1)` without cancellation near zero tilt or large focus distances).

1. **Off-Axis Shift Projection (`projection_matrix` / `projectionMatrix`)**:
   - Guard: invalid lens, non-finite `near`/`far`, `near <= 0`, or `far <= near` returns `Mat4::IDENTITY`.
   - Exact frustum equivalent to `glFrustum(l, r, b, t, near, far)` with:
     - `l = (shift_x - W/2) * near / s_i`, `r = (shift_x + W/2) * near / s_i`
     - `b = (shift_y - H/2) * near / s_i`, `t = (shift_y + H/2) * near / s_i`
   - Directly evaluated without `near` roundtrip cancellation:
     - `cols[0] = 2 * s_i / W`, `cols[5] = 2 * s_i / H`
     - `cols[8] = 2 * shift_x / W`, `cols[9] = 2 * shift_y / H`
     - `cols[10] = -(far + near) / (far - near)`, `cols[11] = -1`
     - `cols[14] = -2 * far * near / (far - near)`
   - Vertical lines (`x = const, z = const`) remain strictly parallel in NDC under arbitrary shift.

2. **Scheimpflug Focal Plane, Hinge Line & DoF Wedge (`focal_plane` / `hinge_line` / `dof_wedge`)**:
   - **Focal plane**: implicit plane `v_f · P + s_i * f = 0`, parameterized by unit normal `v_f / |v_f|` (always pointing into the camera/near half-space) and closest-to-origin point `(-s_i * f / |v_f|^2) * v_f`.
     - Zero-tilt reduces cleanly to `origin = (0, 0, -focus_distance)`, `normal = (0, 0, 1)`.
     - Intersects the lens plane (`n_L · P = 0`) and sensor plane (`z = s_i`) along the common Scheimpflug line.
   - **Hinge line**: intersection of the focal plane, the front focal plane (`n_L · P = -f`), and the lens-center plane parallel to the sensor (`z = 0`).
     - Returns `None` / `null` when invalid or zero-tilt (hinge is at infinity).
     - Otherwise `origin = (-f / (n_x^2 + n_y^2)) * (n_x, n_y, 0)`, `direction = normalize(-n_y, n_x, 0)`.
     - Pure `tilt_x` reduces to Merklinger's exact hinge distance `y = f / sin(tilt_x)`.
   - **DoF wedge** (`dof_wedge(lens, max_coc)`):
     - Guard: invalid lens or `!max_coc.is_finite() || max_coc <= 0` returns `None` / `null`.
     - Zero-tilt exact cancelled forms: `z_near = -(s_o * f^2) / (f^2 + N * max_coc * (s_o - f))`; `z_far = -(s_o * f^2) / (f^2 - N * max_coc * (s_o - f))` when `f^2 - N * max_coc * (s_o - f) > 0`, else `None` / `null` (hyperfocal or beyond).
     - Tilted constant-CoC level sets through the same hinge line:
       - `near_plane`: `(v_f + (0, 0, N * max_coc)) · P + s_i * f = 0` (`signed_coc == -max_coc`).
       - `far_plane`: `(v_f - (0, 0, N * max_coc)) · P + s_i * f = 0` (`signed_coc == +max_coc`); returns `None` / `null` when the implicit normal degenerates.

3. **Signed Physical Circle of Confusion (`signed_coc` / `signedCoc`)**:
   - Guard: invalid lens, non-finite `point_cam`, `point_cam.z >= 0`, or non-finite result returns `+0.0`.
   - Zero-tilt exact cancelled form: `coc = f^2 * (d - s_o) / (N * (s_o - f) * d)` with `d = -point_cam.z` (exact `+0.0` at `z = -focus_distance`, `|coc| = f / N` at the front focal plane `z = -f`).
   - General tilted formula: `coc = (v_f · point_cam + s_i * f) / (N * point_cam.z)`.
   - Sign convention: `< 0` on the camera/near side of the focal plane, `0.0` on the focal plane, `> 0` on the far side.

4. **Thin-Lens Ray Sampling (`sample_ray` / `sampleRay`)**:
   - Guard: invalid lens or non-finite UV coordinates returns `origin = (0, 0, 0)`, `direction = (0, 0, -1)`.
   - Aperture origin on the tilted lens plane: `Q = (f / (2 * N)) * (ax * u_L + ay * v_L)` (`(0, 0, 0)` when `aperture_uv == (0, 0)`).
   - Chief direction: `d_c = normalize(shift_x + (u - 0.5) * W, shift_y + (v - 0.5) * H, -s_i)`.
   - Focus point on `focal_plane(lens)`: `P_f = (-s_i * f / (v_f · d_c)) * d_c`.
   - Returns `Ray3 { origin: Q, direction: normalize(P_f - Q) }`. All aperture rays for a given `sensor_uv` converge at the exact same point `P_f` on `focal_plane(lens)`.

## Language APIs & Commands

### Rust (`rust/`)

- Crate: `scheimpflug` (`publish = false`); features: `default = []`, `serde = ["dep:serde"]`.
- Zero runtime dependencies; when `feature = "serde"` is enabled, all 7 public structs derive `serde::Serialize, serde::Deserialize` with `#[serde(deny_unknown_fields)]`.
- Commands (from `rust/`):
  - `cargo test`
  - `cargo test --features serde`

### TypeScript (`ts/`)

- Package: `ts/package.json` (`"name": "scheimpflug"`, `"private": true`, `"type": "module"`, `"exports": "./src/index.ts"`, zero dependencies, no build step).
- Exports: `isValidLens`, `projectPoint`, `projectionMatrix`, `focalPlane`, `hingeLine`, `dofWedge`, `signedCoc`, `sampleRay`.
- Commands (from `ts/`):
  - `node --test test/conformance.test.ts`

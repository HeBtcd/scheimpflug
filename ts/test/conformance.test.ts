import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import {
  dofWedge,
  focalPlane,
  hingeLine,
  isValidLens,
  projectPoint,
  projectionMatrix,
  sampleRay,
  signedCoc,
} from "../src/index.ts";
import type {
  DofWedge,
  LensDef,
  Line3,
  Plane3,
  Ray3,
  Vec3,
} from "../src/index.ts";

interface LensDto {
  readonly focal_length: number;
  readonly f_number: number;
  readonly focus_distance: number;
  readonly shift_x: number;
  readonly shift_y: number;
  readonly tilt_x: number;
  readonly tilt_y: number;
  readonly sensor_width: number;
  readonly sensor_height: number;
}

interface DofWedgeDto {
  readonly near_plane: Plane3;
  readonly far_plane: Plane3 | null;
  readonly hinge: Line3 | null;
}

interface VectorSuite {
  readonly lens_validity_cases: readonly {
    readonly name: string;
    readonly lens: LensDto;
    readonly expected_valid: boolean;
  }[];
  readonly projection_matrix_cases: readonly {
    readonly name: string;
    readonly lens: LensDto;
    readonly near: number;
    readonly far: number;
    readonly expected: readonly number[];
  }[];
  readonly focal_plane_cases: readonly {
    readonly name: string;
    readonly lens: LensDto;
    readonly expected: Plane3;
  }[];
  readonly hinge_line_cases: readonly {
    readonly name: string;
    readonly lens: LensDto;
    readonly expected: Line3 | null;
  }[];
  readonly dof_wedge_cases: readonly {
    readonly name: string;
    readonly lens: LensDto;
    readonly max_coc: number;
    readonly expected: DofWedgeDto;
  }[];
  readonly signed_coc_cases: readonly {
    readonly name: string;
    readonly point: Vec3;
    readonly lens: LensDto;
    readonly expected: number;
  }[];
  readonly sample_ray_cases: readonly {
    readonly name: string;
    readonly sensor_uv: readonly [number, number];
    readonly aperture_uv: readonly [number, number];
    readonly lens: LensDto;
    readonly expected: Ray3;
  }[];
}

const TOLERANCE = 1e-12;
const CONVERGENCE_TOLERANCE = 1e-11;

function loadSuite(): VectorSuite {
  const url = new URL("../../vectors.json", import.meta.url);
  return JSON.parse(readFileSync(url, "utf8")) as VectorSuite;
}

function toLens(dto: LensDto): LensDef {
  return {
    focalLength: dto.focal_length,
    fNumber: dto.f_number,
    focusDistance: dto.focus_distance,
    shiftX: dto.shift_x,
    shiftY: dto.shift_y,
    tiltX: dto.tilt_x,
    tiltY: dto.tilt_y,
    sensorWidth: dto.sensor_width,
    sensorHeight: dto.sensor_height,
  };
}

function toWedge(dto: DofWedgeDto): DofWedge {
  return {
    nearPlane: dto.near_plane,
    farPlane: dto.far_plane,
    hinge: dto.hinge,
  };
}

function dot(a: Vec3, b: Vec3): number {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

function sub(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

function add(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

function scale(v: Vec3, s: number): Vec3 {
  return { x: v.x * s, y: v.y * s, z: v.z * s };
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

function len(v: Vec3): number {
  return Math.sqrt(dot(v, v));
}

function tryIntersectRayPlane(ray: Ray3, plane: Plane3): Vec3 | null {
  const denom = dot(plane.normal, ray.direction);
  if (!Number.isFinite(denom) || Math.abs(denom) <= 1e-12) {
    return null;
  }
  const t = dot(plane.normal, sub(plane.origin, ray.origin)) / denom;
  if (!Number.isFinite(t) || t <= 0.0) {
    return null;
  }
  return add(ray.origin, scale(ray.direction, t));
}

function assertClose(actual: number, expected: number, tol: number, ctx: string): void {
  const diff = Math.abs(actual - expected);
  assert.ok(
    Number.isFinite(actual) && diff <= tol,
    `${ctx}: expected ${expected}, got ${actual} (diff=${diff}, tol=${tol})`,
  );
}

function assertVec3Close(actual: Vec3, expected: Vec3, tol: number, ctx: string): void {
  assertClose(actual.x, expected.x, tol, `${ctx}.x`);
  assertClose(actual.y, expected.y, tol, `${ctx}.y`);
  assertClose(actual.z, expected.z, tol, `${ctx}.z`);
}

function assertPlaneClose(actual: Plane3, expected: Plane3, ctx: string): void {
  assertVec3Close(actual.origin, expected.origin, TOLERANCE, `${ctx}.origin`);
  assertVec3Close(actual.normal, expected.normal, TOLERANCE, `${ctx}.normal`);
}

function assertLineClose(actual: Line3, expected: Line3, ctx: string): void {
  assertVec3Close(actual.origin, expected.origin, TOLERANCE, `${ctx}.origin`);
  assertVec3Close(actual.direction, expected.direction, TOLERANCE, `${ctx}.direction`);
}

function assertSameNumber(actual: number, expected: number, ctx: string): void {
  if (Number.isNaN(expected)) {
    assert.ok(Number.isNaN(actual), `${ctx}: expected NaN, got ${actual}`);
    return;
  }
  assert.equal(Object.is(actual, expected), true, `${ctx}: expected ${expected}, got ${actual}`);
}

function assertSameVec3(actual: Vec3, expected: Vec3, ctx: string): void {
  assertSameNumber(actual.x, expected.x, `${ctx}.x`);
  assertSameNumber(actual.y, expected.y, `${ctx}.y`);
  assertSameNumber(actual.z, expected.z, `${ctx}.z`);
}

function standardLens(): LensDef {
  return {
    focalLength: 50.0,
    fNumber: 2.0,
    focusDistance: 5000.0,
    shiftX: 0.0,
    shiftY: 0.0,
    tiltX: 0.0,
    tiltY: 0.0,
    sensorWidth: 36.0,
    sensorHeight: 24.0,
  };
}

test("conformance lens validity vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.lens_validity_cases.length > 0);
  for (const c of suite.lens_validity_cases) {
    assert.equal(isValidLens(toLens(c.lens)), c.expected_valid, `lens_validity ${c.name}`);
  }
});

test("conformance projection matrix vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.projection_matrix_cases.length > 0);
  for (const c of suite.projection_matrix_cases) {
    const actual = projectionMatrix(toLens(c.lens), c.near, c.far);
    for (let i = 0; i < 16; i += 1) {
      assertClose(actual.cols[i], c.expected[i], TOLERANCE, `proj ${c.name} [${i}]`);
    }
  }
});

test("conformance focal plane vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.focal_plane_cases.length > 0);
  for (const c of suite.focal_plane_cases) {
    assertPlaneClose(focalPlane(toLens(c.lens)), c.expected, `focal_plane ${c.name}`);
  }
});

test("conformance hinge line vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.hinge_line_cases.length > 0);
  for (const c of suite.hinge_line_cases) {
    const actual = hingeLine(toLens(c.lens));
    if (c.expected === null) {
      assert.equal(actual, null, `hinge_line ${c.name}`);
    } else {
      assert.notEqual(actual, null, `hinge_line ${c.name}`);
      assertLineClose(actual as Line3, c.expected, `hinge_line ${c.name}`);
    }
  }
});

test("conformance dof wedge vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.dof_wedge_cases.length > 0);
  for (const c of suite.dof_wedge_cases) {
    const actual = dofWedge(toLens(c.lens), c.max_coc);
    assert.notEqual(actual, null, `dof_wedge ${c.name}`);
    const w = actual as DofWedge;
    const e = toWedge(c.expected);
    assertPlaneClose(w.nearPlane, e.nearPlane, `dof_wedge ${c.name}.nearPlane`);
    if (e.farPlane === null) {
      assert.equal(w.farPlane, null, `dof_wedge ${c.name}.farPlane`);
    } else {
      assert.notEqual(w.farPlane, null, `dof_wedge ${c.name}.farPlane`);
      assertPlaneClose(w.farPlane as Plane3, e.farPlane, `dof_wedge ${c.name}.farPlane`);
    }
    if (e.hinge === null) {
      assert.equal(w.hinge, null, `dof_wedge ${c.name}.hinge`);
    } else {
      assert.notEqual(w.hinge, null, `dof_wedge ${c.name}.hinge`);
      assertLineClose(w.hinge as Line3, e.hinge, `dof_wedge ${c.name}.hinge`);
    }
  }
});

test("conformance signed coc vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.signed_coc_cases.length > 0);
  for (const c of suite.signed_coc_cases) {
    assertClose(signedCoc(c.point, toLens(c.lens)), c.expected, TOLERANCE, `signed_coc ${c.name}`);
  }
});

test("conformance sample ray vectors", () => {
  const suite = loadSuite();
  assert.ok(suite.sample_ray_cases.length > 0);
  for (const c of suite.sample_ray_cases) {
    const actual = sampleRay(c.sensor_uv, c.aperture_uv, toLens(c.lens));
    assertVec3Close(actual.origin, c.expected.origin, TOLERANCE, `sample_ray ${c.name}.origin`);
    assertVec3Close(
      actual.direction,
      c.expected.direction,
      TOLERANCE,
      `sample_ray ${c.name}.direction`,
    );
  }
});

test("property vertical lines stay parallel under shift", () => {
  const lens: LensDef = { ...standardLens(), shiftX: 7.25, shiftY: -9.5 };
  const near = 10.0;
  const far = 20000.0;
  const proj = projectionMatrix(lens, near, far);
  for (const x of [-1000.0, -250.0, 0.0, 420.0, 1500.0]) {
    for (const z of [-50.0, -500.0, -5000.0]) {
      const refNdc = projectPoint(proj, { x, y: 0.0, z }) as Vec3;
      for (const y of [-2000.0, -300.0, 150.0, 1800.0]) {
        const pNdc = projectPoint(proj, { x, y, z }) as Vec3;
        assertClose(pNdc.x, refNdc.x, TOLERANCE, "parallel vertical x_ndc");
      }
    }
  }
  assertClose((projectPoint(proj, { x: 0.0, y: 0.0, z: -near }) as Vec3).z, -1.0, TOLERANCE, "near");
  assertClose((projectPoint(proj, { x: 0.0, y: 0.0, z: -far }) as Vec3).z, 1.0, TOLERANCE, "far");
});

test("property projection matches chief ray ndc", () => {
  const lens: LensDef = {
    ...standardLens(),
    focalLength: 35.0,
    focusDistance: 1800.0,
    shiftX: -4.2,
    shiftY: 6.1,
    tiltX: 0.11,
    tiltY: -0.07,
  };
  const proj = projectionMatrix(lens, 1.0, 10000.0);
  for (const u of [0.0, 0.15, 0.5, 0.8, 1.0]) {
    for (const v of [0.0, 0.25, 0.5, 0.72, 1.0]) {
      const ray = sampleRay([u, v], [0.0, 0.0], lens);
      assertSameVec3(ray.origin, { x: 0.0, y: 0.0, z: 0.0 }, "chief ray origin");
      const ndc = projectPoint(proj, scale(ray.direction, 500.0)) as Vec3;
      assertClose(ndc.x, 2.0 * u - 1.0, TOLERANCE, "chief ray ndc.x");
      assertClose(ndc.y, 2.0 * v - 1.0, TOLERANCE, "chief ray ndc.y");
    }
  }
});

test("property aperture ray convergence", () => {
  const lenses: readonly LensDef[] = [
    standardLens(),
    { ...standardLens(), focusDistance: 1500.0, shiftX: 6.0, shiftY: -5.0 },
    { ...standardLens(), focusDistance: 2000.0, tiltX: 0.1 },
    {
      ...standardLens(),
      focusDistance: 3000.0,
      fNumber: 1.4,
      shiftX: -4.0,
      shiftY: 7.0,
      tiltX: 0.08,
      tiltY: -0.06,
    },
  ];
  const sensorUvs: readonly (readonly [number, number])[] = [
    [0.0, 0.0],
    [0.25, 0.75],
    [0.5, 0.5],
    [0.85, 0.15],
    [1.0, 1.0],
  ];
  const apertureUvs: [number, number][] = [];
  for (let k = 0; k < 12; k += 1) {
    const angle = (k * 2.0 * Math.PI) / 12.0;
    apertureUvs.push([Math.cos(angle), Math.sin(angle)]);
    apertureUvs.push([0.5 * Math.cos(angle), 0.5 * Math.sin(angle)]);
  }

  for (const lens of lenses) {
    const fp = focalPlane(lens);
    let convergedCount = 0;
    for (const suv of sensorUvs) {
      const chief = sampleRay(suv, [0.0, 0.0], lens);
      const focusPt = tryIntersectRayPlane(chief, fp);
      if (focusPt === null) {
        for (const auv of apertureUvs) {
          const ray = sampleRay(suv, auv, lens);
          assertClose(len(ray.direction), 1.0, TOLERANCE, "ray dir unit");
        }
        continue;
      }
      convergedCount += 1;
      for (const auv of apertureUvs) {
        const ray = sampleRay(suv, auv, lens);
        assertClose(len(ray.direction), 1.0, TOLERANCE, "ray dir unit");
        const perpDist = len(cross(sub(focusPt, ray.origin), ray.direction));
        assert.ok(perpDist <= CONVERGENCE_TOLERANCE);
        if (Math.abs(dot(fp.normal, chief.direction)) >= 0.1) {
          const hit = tryIntersectRayPlane(ray, fp);
          assert.notEqual(hit, null);
          assert.ok(len(sub(hit as Vec3, focusPt)) <= CONVERGENCE_TOLERANCE);
        }
      }
    }
    assert.ok(convergedCount > 0);
  }
});

test("non-finite and neg-zero guards", () => {
  const valid = standardLens();
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
  for (const val of nonFinite) {
    assert.equal(isValidLens({ ...valid, focalLength: val }), false);
    assert.equal(isValidLens({ ...valid, fNumber: val }), false);
    assert.equal(isValidLens({ ...valid, focusDistance: val }), false);
    assert.equal(isValidLens({ ...valid, shiftX: val }), false);
    assert.equal(isValidLens({ ...valid, shiftY: val }), false);
    assert.equal(isValidLens({ ...valid, tiltX: val }), false);
    assert.equal(isValidLens({ ...valid, tiltY: val }), false);
    assert.equal(isValidLens({ ...valid, sensorWidth: val }), false);
    assert.equal(isValidLens({ ...valid, sensorHeight: val }), false);
    assert.equal(hingeLine({ ...valid, tiltX: val }), null);
    assert.equal(dofWedge(valid, val), null);
    assertSameNumber(signedCoc({ x: val, y: 0.0, z: -1000.0 }, valid), 0.0, "coc nan x");
    assertSameNumber(signedCoc({ x: 0.0, y: 0.0, z: val }, valid), 0.0, "coc nan z");
    const r = sampleRay([val, 0.5], [0.0, 0.0], valid);
    assertSameVec3(r.origin, { x: 0.0, y: 0.0, z: 0.0 }, "ray nan origin");
    assertSameVec3(r.direction, { x: 0.0, y: 0.0, z: -1.0 }, "ray nan dir");
  }

  assertSameNumber(signedCoc({ x: 0.0, y: 0.0, z: -0.0 }, valid), 0.0, "coc z=-0");
  assertSameNumber(signedCoc({ x: 0.0, y: 0.0, z: 500.0 }, valid), 0.0, "coc behind");
  assertSameNumber(signedCoc({ x: 0.0, y: 0.0, z: -5000.0 }, valid), 0.0, "coc focus");

  const nzLens: LensDef = { ...valid, shiftX: -0.0, shiftY: -0.0, tiltX: -0.0, tiltY: -0.0 };
  assert.equal(isValidLens(nzLens), true);
  const pNz = projectionMatrix(nzLens, 10.0, 1000.0);
  const pPz = projectionMatrix(valid, 10.0, 1000.0);
  for (let i = 0; i < 16; i += 1) {
    assertSameNumber(pNz.cols[i], pPz.cols[i], `nz proj [${i}]`);
  }
  const rNz = sampleRay([0.5, 0.5], [-0.0, -0.0], nzLens);
  assertSameVec3(rNz.origin, { x: 0.0, y: 0.0, z: 0.0 }, "nz ray origin");
  assertSameVec3(rNz.direction, { x: 0.0, y: 0.0, z: -1.0 }, "nz ray dir");
});

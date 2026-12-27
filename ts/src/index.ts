export interface Vec3 {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export interface Plane3 {
  readonly origin: Vec3;
  readonly normal: Vec3;
}

export interface Line3 {
  readonly origin: Vec3;
  readonly direction: Vec3;
}

export interface Ray3 {
  readonly origin: Vec3;
  readonly direction: Vec3;
}

export interface Mat4 {
  readonly cols: readonly number[];
}

export interface LensDef {
  readonly focalLength: number;
  readonly fNumber: number;
  readonly focusDistance: number;
  readonly shiftX: number;
  readonly shiftY: number;
  readonly tiltX: number;
  readonly tiltY: number;
  readonly sensorWidth: number;
  readonly sensorHeight: number;
}

export interface DofWedge {
  readonly nearPlane: Plane3;
  readonly farPlane: Plane3 | null;
  readonly hinge: Line3 | null;
}

const ZERO: Vec3 = { x: 0.0, y: 0.0, z: 0.0 };
const UNIT_Z: Vec3 = { x: 0.0, y: 0.0, z: 1.0 };
const NEG_UNIT_Z: Vec3 = { x: 0.0, y: 0.0, z: -1.0 };
const IDENTITY_MAT4: Mat4 = {
  cols: [
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
  ],
};
const HALF_PI = Math.PI / 2.0;

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z);
}

function dot(a: Vec3, b: Vec3): number {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

function length(v: Vec3): number {
  return Math.sqrt(dot(v, v));
}

function add(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

function sub(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

function scale(v: Vec3, s: number): Vec3 {
  return { x: v.x * s, y: v.y * s, z: v.z * s };
}

function normalize(v: Vec3): Vec3 {
  const len = length(v);
  if (len === 0.0 || !Number.isFinite(len)) {
    return ZERO;
  }
  return scale(v, 1.0 / len);
}

function cleanZero(x: number): number {
  return x === 0.0 ? 0.0 : x;
}

function imageDistance(lens: LensDef): number {
  return (lens.focalLength * lens.focusDistance) / (lens.focusDistance - lens.focalLength);
}

function lensNormal(lens: LensDef): Vec3 {
  if (lens.tiltX === 0.0 && lens.tiltY === 0.0) {
    return UNIT_Z;
  }
  const nx = cleanZero(Math.tan(lens.tiltY));
  const ny = cleanZero(-Math.tan(lens.tiltX));
  return normalize({ x: nx, y: ny, z: 1.0 });
}

function lensBasis(lens: LensDef): readonly [Vec3, Vec3, Vec3] {
  if (lens.tiltX === 0.0 && lens.tiltY === 0.0) {
    return [
      { x: 1.0, y: 0.0, z: 0.0 },
      { x: 0.0, y: 1.0, z: 0.0 },
      UNIT_Z,
    ];
  }
  const n = lensNormal(lens);
  const u = normalize({ x: n.z, y: 0.0, z: -n.x });
  const v = cross(n, u);
  return [u, v, n];
}

function planeFromImplicit(v: Vec3, d: number): Plane3 | null {
  const lenSq = dot(v, v);
  if (!Number.isFinite(lenSq) || lenSq === 0.0) {
    return null;
  }
  const len = Math.sqrt(lenSq);
  const normal: Vec3 = {
    x: cleanZero(v.x / len),
    y: cleanZero(v.y / len),
    z: cleanZero(v.z / len),
  };
  const s = -d / lenSq;
  const origin: Vec3 = {
    x: cleanZero(v.x * s),
    y: cleanZero(v.y * s),
    z: cleanZero(v.z * s),
  };
  if (!isFiniteVec3(origin) || !isFiniteVec3(normal)) {
    return null;
  }
  return { origin, normal };
}

export function isValidLens(lens: LensDef): boolean {
  return (
    Number.isFinite(lens.focalLength) &&
    lens.focalLength > 0.0 &&
    Number.isFinite(lens.fNumber) &&
    lens.fNumber > 0.0 &&
    Number.isFinite(lens.focusDistance) &&
    lens.focusDistance > lens.focalLength &&
    Number.isFinite(lens.shiftX) &&
    Number.isFinite(lens.shiftY) &&
    Number.isFinite(lens.tiltX) &&
    Math.abs(lens.tiltX) < HALF_PI &&
    Number.isFinite(lens.tiltY) &&
    Math.abs(lens.tiltY) < HALF_PI &&
    Number.isFinite(lens.sensorWidth) &&
    lens.sensorWidth > 0.0 &&
    Number.isFinite(lens.sensorHeight) &&
    lens.sensorHeight > 0.0
  );
}

export function projectPoint(m: Mat4, p: Vec3): Vec3 | null {
  const c = m.cols;
  const x = c[0] * p.x + c[4] * p.y + c[8] * p.z + c[12];
  const y = c[1] * p.x + c[5] * p.y + c[9] * p.z + c[13];
  const z = c[2] * p.x + c[6] * p.y + c[10] * p.z + c[14];
  const w = c[3] * p.x + c[7] * p.y + c[11] * p.z + c[15];
  if (!Number.isFinite(w) || w === 0.0) {
    return null;
  }
  const invW = 1.0 / w;
  const out: Vec3 = { x: x * invW, y: y * invW, z: z * invW };
  return isFiniteVec3(out) ? out : null;
}

export function projectionMatrix(lens: LensDef, near: number, far: number): Mat4 {
  if (
    !isValidLens(lens) ||
    !Number.isFinite(near) ||
    !Number.isFinite(far) ||
    near <= 0.0 ||
    far <= near
  ) {
    return IDENTITY_MAT4;
  }
  const sI = imageDistance(lens);
  const sx = cleanZero(lens.shiftX);
  const sy = cleanZero(lens.shiftY);
  const m0 = (2.0 * sI) / lens.sensorWidth;
  const m5 = (2.0 * sI) / lens.sensorHeight;
  const m8 = cleanZero((2.0 * sx) / lens.sensorWidth);
  const m9 = cleanZero((2.0 * sy) / lens.sensorHeight);
  const m10 = -(far + near) / (far - near);
  const m14 = (-2.0 * far * near) / (far - near);
  const cols = [
    m0, 0.0, 0.0, 0.0,
    0.0, m5, 0.0, 0.0,
    m8, m9, m10, -1.0,
    0.0, 0.0, m14, 0.0,
  ];
  return cols.every((v) => Number.isFinite(v)) ? { cols } : IDENTITY_MAT4;
}

function oneMinusNz(n: Vec3): number {
  return (n.x * n.x + n.y * n.y) / (1.0 + n.z);
}

function focalPlaneVector(lens: LensDef, n: Vec3): readonly [number, Vec3] {
  const f = lens.focalLength;
  const sO = lens.focusDistance;
  const diff = sO - f;
  const sI = (f * sO) / diff;
  const vz = (f * (f - sO * oneMinusNz(n))) / diff;
  return [sI, { x: sI * n.x, y: sI * n.y, z: vz }];
}

export function focalPlane(lens: LensDef): Plane3 {
  if (!isValidLens(lens)) {
    return { origin: ZERO, normal: UNIT_Z };
  }
  if (lens.tiltX === 0.0 && lens.tiltY === 0.0) {
    return {
      origin: { x: 0.0, y: 0.0, z: -lens.focusDistance },
      normal: UNIT_Z,
    };
  }
  const f = lens.focalLength;
  const n = lensNormal(lens);
  const [sI, vF] = focalPlaneVector(lens, n);
  return planeFromImplicit(vF, sI * f) ?? { origin: ZERO, normal: UNIT_Z };
}

export function hingeLine(lens: LensDef): Line3 | null {
  if (!isValidLens(lens) || (lens.tiltX === 0.0 && lens.tiltY === 0.0)) {
    return null;
  }
  const n = lensNormal(lens);
  const xySq = n.x * n.x + n.y * n.y;
  if (!Number.isFinite(xySq) || xySq === 0.0) {
    return null;
  }
  const xyLen = Math.sqrt(xySq);
  const f = lens.focalLength;
  const origin: Vec3 = {
    x: cleanZero((-f * n.x) / xySq),
    y: cleanZero((-f * n.y) / xySq),
    z: 0.0,
  };
  const direction: Vec3 = {
    x: cleanZero(-n.y / xyLen),
    y: cleanZero(n.x / xyLen),
    z: 0.0,
  };
  if (!isFiniteVec3(origin) || !isFiniteVec3(direction)) {
    return null;
  }
  return { origin, direction };
}

export function dofWedge(lens: LensDef, maxCoc: number): DofWedge | null {
  if (!isValidLens(lens) || !Number.isFinite(maxCoc) || maxCoc <= 0.0) {
    return null;
  }
  const f = lens.focalLength;
  const sO = lens.focusDistance;
  const diff = sO - f;
  const f2 = f * f;
  const nc = lens.fNumber * maxCoc;
  const isUntilted = lens.tiltX === 0.0 && lens.tiltY === 0.0;

  if (isUntilted) {
    const denomNear = f2 + nc * diff;
    if (!Number.isFinite(denomNear) || denomNear <= 0.0) {
      return null;
    }
    const zNear = -(sO * f2) / denomNear;
    if (!Number.isFinite(zNear)) {
      return null;
    }
    const nearPlane: Plane3 = {
      origin: { x: 0.0, y: 0.0, z: cleanZero(zNear) },
      normal: UNIT_Z,
    };
    const denomFar = f2 - nc * diff;
    let farPlane: Plane3 | null = null;
    if (Number.isFinite(denomFar) && denomFar > 0.0) {
      const zFar = -(sO * f2) / denomFar;
      if (Number.isFinite(zFar)) {
        farPlane = {
          origin: { x: 0.0, y: 0.0, z: cleanZero(zFar) },
          normal: UNIT_Z,
        };
      }
    }
    return { nearPlane, farPlane, hinge: null };
  }

  const n = lensNormal(lens);
  const [sI, vF] = focalPlaneVector(lens, n);
  const vNear: Vec3 = { x: vF.x, y: vF.y, z: vF.z + nc };
  const vFar: Vec3 = { x: vF.x, y: vF.y, z: vF.z - nc };
  const nearPlane = planeFromImplicit(vNear, sI * f);
  if (nearPlane === null) {
    return null;
  }
  const farPlane = planeFromImplicit(vFar, sI * f);
  return {
    nearPlane,
    farPlane,
    hinge: hingeLine(lens),
  };
}

export function signedCoc(pointCam: Vec3, lens: LensDef): number {
  if (!isValidLens(lens) || !isFiniteVec3(pointCam) || pointCam.z >= 0.0) {
    return 0.0;
  }
  const f = lens.focalLength;
  const sO = lens.focusDistance;
  if (lens.tiltX === 0.0 && lens.tiltY === 0.0) {
    const d = -pointCam.z;
    const coc = (f * f * (d - sO)) / (lens.fNumber * (sO - f) * d);
    if (!Number.isFinite(coc)) {
      return 0.0;
    }
    return cleanZero(coc);
  }
  const n = lensNormal(lens);
  const [sI, vF] = focalPlaneVector(lens, n);
  const num = dot(vF, pointCam) + sI * f;
  const coc = num / (lens.fNumber * pointCam.z);
  if (!Number.isFinite(coc)) {
    return 0.0;
  }
  return cleanZero(coc);
}

export function sampleRay(
  sensorUv: readonly [number, number],
  apertureUv: readonly [number, number],
  lens: LensDef,
): Ray3 {
  const [u, v] = sensorUv;
  const [ax, ay] = apertureUv;
  if (
    !isValidLens(lens) ||
    !Number.isFinite(u) ||
    !Number.isFinite(v) ||
    !Number.isFinite(ax) ||
    !Number.isFinite(ay)
  ) {
    return { origin: ZERO, direction: NEG_UNIT_Z };
  }

  const f = lens.focalLength;
  const [uL, vL, nL] = lensBasis(lens);
  const [sI, vF] = focalPlaneVector(lens, nL);

  const r = (0.5 * f) / lens.fNumber;
  let origin: Vec3;
  if (ax === 0.0 && ay === 0.0) {
    origin = ZERO;
  } else {
    const raw = add(scale(uL, r * ax), scale(vL, r * ay));
    origin = {
      x: cleanZero(raw.x),
      y: cleanZero(raw.y),
      z: cleanZero(raw.z),
    };
  }

  const chief: Vec3 = {
    x: lens.shiftX + (u - 0.5) * lens.sensorWidth,
    y: lens.shiftY + (v - 0.5) * lens.sensorHeight,
    z: -sI,
  };
  const chiefDir = normalize(chief);

  const denom = dot(vF, chief);
  if (!Number.isFinite(denom) || denom >= 0.0) {
    return { origin, direction: chiefDir };
  }

  const tFocus = -(sI * f) / denom;
  if (!Number.isFinite(tFocus) || tFocus <= 0.0) {
    return { origin, direction: chiefDir };
  }

  const focusPt = scale(chief, tFocus);
  let direction: Vec3;
  if (ax === 0.0 && ay === 0.0) {
    direction = chiefDir;
  } else {
    const d = normalize(sub(focusPt, origin));
    direction = isFiniteVec3(d) && length(d) > 0.0 ? d : chiefDir;
  }

  return {
    origin,
    direction: {
      x: cleanZero(direction.x),
      y: cleanZero(direction.y),
      z: cleanZero(direction.z),
    },
  };
}

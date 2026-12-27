# scheimpflug

[English](README.md) / [简体中文](README.zh-CN.md)

Closed-form thin-lens Scheimpflug tilt-shift optics in [TS](ts/src/index.ts) and [Rust](rust/src/lib.rs).

* `projectionMatrix`: exact off-axis shifted perspective frustum keeping vertical lines strictly parallel (OpenGL NDC)
* `focalPlane` / `hingeLine` / `dofWedge`: cancellation-free tilted Scheimpflug focal plane, Merklinger hinge line, and constant-CoC DoF wedge
* `signedCoc`: signed physical circle-of-confusion diameter relative to the tilted focal plane
* `sampleRay`: thin-lens aperture rays converging on `focalPlane`; conformance suite in [vectors.json](vectors.json)

## Getting Started

Node.js 22.18+ or Rust:

```sh
node --test ts/test/conformance.test.ts
cargo test --manifest-path rust/Cargo.toml
cargo test --manifest-path rust/Cargo.toml --features serde
```

```ts
import { focalPlane, sampleRay, signedCoc } from './ts/src/index.ts';
const lens = {
  focalLength: 50, fNumber: 2, focusDistance: 2000,
  shiftX: 0, shiftY: 4, tiltX: 0.08, tiltY: 0,
  sensorWidth: 36, sensorHeight: 24,
};
const plane = focalPlane(lens);
const coc = signedCoc({ x: 0, y: 0, z: -1500 }, lens);
const ray = sampleRay([0.5, 0.5], [1, 0], lens);
```

[Contracts](skills/scheimpflug/SKILL.md)

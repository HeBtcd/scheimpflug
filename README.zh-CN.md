# scheimpflug

[English](README.md) / [简体中文](README.zh-CN.md)

闭式薄透镜沙姆定律（Scheimpflug）移轴光学库，实现于 [TS](ts/src/index.ts) 与 [Rust](rust/src/lib.rs)。

* `projectionMatrix`：精确离轴移轴透视投影矩阵，保持垂直线严格平行（OpenGL NDC）
* `focalPlane` / `hingeLine` / `dofWedge`：无消去误差的倾斜焦平面、默克林格铰链线与等弥散圆景深楔体
* `signedCoc`：相对于倾斜焦平面的有符号物理弥散圆直径
* `sampleRay`：精确汇聚于 `focalPlane` 的薄透镜光圈光线采样，一致性测试见 [vectors.json](vectors.json)

## 快速开始

Node.js 22.18+ 或 Rust：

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

[契约](skills/scheimpflug/SKILL.md)

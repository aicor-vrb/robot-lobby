// A real camera, in the lobby: its pictures, intrinsics and pose from ROS
// (app.realCamera; the ROS panel's "Real camera"; the Agent's real_image,
// locate and compare). The lobby calibrates nothing itself: whatever
// calibrated the camera publishes, under the camera's namespace <ns>,
//   <ns>/image_raw/compressed  sensor_msgs/CompressedImage (JPEG / PNG)
//   <ns>/camera_info           sensor_msgs/CameraInfo (k: fx fy cx cy; no distortion assumed)
//   /tf_static                 base_link -> camera_info's frame_id (the optical
//                              frame: z forward, x right, y down)
// as bambot's table calibration does (github.com/yxzhan/bambot: its camera
// panel, hooks/useCameraInfoPublisher.ts). base_link is the real arm's base,
// put where a spawned robot (the anchor: by default the first SO-101) has
// its root body, so the camera stands where it does over the real arm; the
// table is the plane TABLE_BELOW_BASE under base_link (bambot's table_z_mm).
//
// Pixels are the frames' (u right, v down, from the top-left corner);
// camera_info's numbers are scaled to the frames' size if it differs.

const STORE = 'robot-lobby/real-camera';
export const REAL_CAMERA_DEFAULTS = { on: false, camera: 'front', url: '', anchor: '' };
export const BASE_FRAME = 'base_link';
const TABLE_BELOW_BASE = 0.0024;  // m: the SO-101 base's underside under base_link (bambot's TABLE_Z)
const IMAGE_MS = 200;             // rosbridge's throttle_rate for the pictures
const STALE_MS = 3000;            // no picture this long: none
const TYPES = { image: 'sensor_msgs/CompressedImage', info: 'sensor_msgs/CameraInfo', tf: 'tf2_msgs/TFMessage' };

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
// Row-major 3x3 of a quaternion (x, y, z, w).
const quatMat = ([x, y, z, w]) => [
  1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
  2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
  2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
];
const mul = (A, B) => [0, 1, 2].flatMap((i) => [0, 1, 2].map((j) => A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j]));
const apply = (R, v) => [0, 1, 2].map((i) => R[3 * i] * v[0] + R[3 * i + 1] * v[1] + R[3 * i + 2] * v[2]);
const column = (R, j) => [R[j], R[3 + j], R[6 + j]];
const ns = (camera) => `/${String(camera).trim().replace(/^\/+|\/+$/g, '')}`;

function load() {
  try { return { ...REAL_CAMERA_DEFAULTS, ...JSON.parse(localStorage.getItem(STORE) ?? '{}') }; } catch { return { ...REAL_CAMERA_DEFAULTS }; }
}

export class RealCamera {
  constructor(app) {
    this.app = app;
    this.settings = load();
    this.bridge = null;
    this.unsub = [];
    this.frame = null;       // {data (base64), format, stamp, at, width, height} the newest picture
    this.frames = 0;
    this.info = null;        // {width, height, fx, fy, cx, cy, frame, at}
    this.tfs = new Map();    // child frame -> {parent, t: [x, y, z], q: [x, y, z, w]} (/tf_static)
    this.decoded = null;     // {frame, image: ImageBitmap} the newest picture decoded
    this.onChange = new Set();
    this.sync();
  }

  changed() { for (const f of this.onChange) f(); }

  set(next) {
    const was = JSON.stringify(this.settings);
    Object.assign(this.settings, next);
    if (JSON.stringify(this.settings) === was) return;
    try { localStorage.setItem(STORE, JSON.stringify(this.settings)); } catch { /* no storage */ }
    this.sync(true);
  }

  // Subscribed while on (anew when the camera or the bridge changed).
  sync(fresh = false) {
    if (fresh || !this.settings.on) this.detach();
    if (!this.settings.on || this.bridge) { this.changed(); return; }
    const b = this.bridge = this.app.ros.bridge(this.settings.url);
    b.acquire(this);
    const n = ns(this.settings.camera);
    this.topics = { image: `${n}/image_raw/compressed`, info: `${n}/camera_info`, tf: '/tf_static' };
    this.unsub = [
      b.subscribe(this.topics.image, TYPES.image, (m) => this.onImage(m), { throttle_rate: IMAGE_MS }),
      b.subscribe(this.topics.info, TYPES.info, (m) => this.onInfo(m)),
      b.subscribe(this.topics.tf, TYPES.tf, (m) => this.onTf(m), { queue_length: 20 }),  // (latched, one message per publisher)
    ];
    this.changed();
  }

  detach() {
    for (const off of this.unsub) off();
    this.unsub = [];
    this.bridge?.release(this);
    this.bridge = null;
    this.frame = this.info = this.decoded = null;
    this.tfs.clear();
  }

  onImage({ header, format = '', data }) {
    if (typeof data !== 'string') return;
    const f = /png/i.test(format) ? 'image/png' : 'image/jpeg';
    this.frame = { data, format: f, stamp: header?.stamp, at: performance.now(), width: this.frame?.width, height: this.frame?.height };
    this.frames++;
    if (!this.frame.width) this.image().catch(() => {});  // (its size, once)
  }

  onInfo({ header, width, height, k }) {
    if (!(k?.length === 9 && k[0] > 0)) return;
    this.info = { width, height, fx: k[0], fy: k[4], cx: k[2], cy: k[5], frame: header?.frame_id ?? '', at: performance.now() };
  }

  onTf({ transforms = [] }) {
    for (const { header, child_frame_id: child, transform: { translation: t, rotation: q } } of transforms) {
      this.tfs.set(child.replace(/^\//, ''), { parent: (header?.frame_id ?? '').replace(/^\//, ''), t: [t.x, t.y, t.z], q: [q.x, q.y, q.z, q.w] });
    }
  }

  get fresh() { return !!this.frame && performance.now() - this.frame.at < STALE_MS; }

  // The robot standing for the real arm: settings.anchor (a name, r1, or a
  // label), else the first SO-101 spawned.
  anchor() {
    const robots = this.app.robots ?? [], a = this.settings.anchor.trim();
    if (a) return robots.find((r) => r.prefix.slice(0, -1) === a || r.label === a) ?? null;
    return robots.find((r) => /so[-_]?101/i.test(`${r.key ?? ''} ${r.visual?.rel ?? ''} ${r.label}`)) ?? null;
  }

  // base_link in the world: the anchor's root body (identity without one).
  base() {
    const r = this.anchor(), d = this.app.data;
    if (!r || !d) return { p: [0, 0, 0], R: [1, 0, 0, 0, 1, 0, 0, 0, 1], robot: null };
    const b = r.bodyOffset;
    return { p: [...d.xpos.subarray(3 * b, 3 * b + 3)], R: [...d.xmat.subarray(9 * b, 9 * b + 9)], robot: r };
  }

  // The newest picture decoded (and its size learnt); null if none.
  async image() {
    const f = this.frame;
    if (!f) return null;
    if (this.decoded?.frame !== f) {
      const bytes = Uint8Array.from(atob(f.data), (c) => c.charCodeAt(0));
      const image = await createImageBitmap(new Blob([bytes], { type: f.format }));
      f.width = image.width;
      f.height = image.height;
      this.decoded = { frame: f, image };
    }
    return this.decoded.image;
  }

  // The camera's geometry in the world, for pictures `width` x `height`
  // (default: the frames' size, else camera_info's): {width, height, fx, fy,
  // cx, cy, p: its centre, R: world <- optical frame (row-major; columns: x
  // right, y down, z forward)}; or {missing: why not}.
  geometry(width = this.frame?.width ?? this.info?.width, height = this.frame?.height ?? this.info?.height) {
    const i = this.info;
    if (!i) return { missing: `no camera_info on ${this.topics?.info ?? `${ns(this.settings.camera)}/camera_info`} (is the camera calibrated and its calibration published?)` };
    const tf = this.tfs.get(i.frame.replace(/^\//, ''));
    if (!tf) return { missing: `no /tf_static to ${i.frame} (its pose: from the calibration)` };
    if (tf.parent !== BASE_FRAME) return { missing: `${i.frame} is in ${tf.parent}, not ${BASE_FRAME}` };
    const sx = width / i.width, sy = height / i.height, b = this.base();
    return {
      width, height, fx: i.fx * sx, fy: i.fy * sy, cx: i.cx * sx, cy: i.cy * sy,
      p: apply(b.R, tf.t).map((v, k) => v + b.p[k]), R: mul(b.R, quatMat(tf.q)), base: b,
    };
  }

  // World ray through pixel (u, v): {origin, dir (unit)}.
  ray(g, u, v) {
    const d = apply(g.R, [(u - g.cx) / g.fx, (v - g.cy) / g.fy, 1]), n = Math.hypot(...d);
    return { origin: g.p, dir: d.map((k) => k / n) };
  }

  // Where pixel (u, v)'s ray meets the plane `height` m over the table (the
  // plane under base_link, parallel to it): the world point, or null (above
  // the horizon).
  locate(g, u, v, height = 0) {
    const { origin, dir } = this.ray(g, u, v), up = column(g.base.R, 2);
    const plane = g.base.p.map((k, i) => k + up[i] * (height - TABLE_BELOW_BASE));
    const den = dot(up, dir);
    if (Math.abs(den) < 1e-9) return null;
    const s = dot(up, plane.map((k, i) => k - origin[i])) / den;
    return s > 0 ? origin.map((k, i) => k + s * dir[i]) : null;
  }

  // The table's height in the world (at base_link's x, y).
  tableZ(g) {
    const up = column(g.base.R, 2);
    return g.base.p[2] - up[2] * TABLE_BELOW_BASE;
  }

  // Pixel of world point p, or null if behind the camera.
  project(g, p) {
    const c = [0, 1, 2].map((j) => dot(column(g.R, j), p.map((k, i) => k - g.p[i])));
    return c[2] > 1e-6 ? [g.fx * c[0] / c[2] + g.cx, g.fy * c[1] / c[2] + g.cy] : null;
  }

  // The lobby's world as this camera sees it: an ImageData of g's size; with
  // aux 'segmentation' each pixel's segment id (robot segId << 16 | geom + 1,
  // 1 the floor, 0 nothing: cameras.js), 'depth' metres; or null.
  render(g, aux = null) {
    const R = g.R;
    // Filament's camera looks down its -z with y up: x, -y, -z of the optical frame.
    const matrix = [R[0], R[3], R[6], 0, -R[1], -R[4], -R[7], 0, -R[2], -R[5], -R[8], 0, g.p[0], g.p[1], g.p[2], 1];
    const near = 0.01, far = this.app.viewFar ?? 100, { width: W, height: H } = g;
    // OpenGL projection of the intrinsics (column-major): NDC x = 2u/W - 1, NDC y = 1 - 2v/H.
    const projection = [
      2 * g.fx / W, 0, 0, 0,
      0, 2 * g.fy / H, 0, 0,
      1 - 2 * g.cx / W, 2 * g.cy / H - 1, -(far + near) / (far - near), -1,
      0, 0, -2 * far * near / (far - near), 0,
    ];
    return this.app.captureCamera({ width: W, height: H, matrix, projection, near, far, aux });
  }

  // For the panel and the Agent: what there is, and what is missing.
  status() {
    const s = this.settings, b = this.bridge, now = performance.now();
    const out = { on: s.on, camera: ns(s.camera) };
    if (!s.on) return { ...out, missing: 'off (ROS panel, Real camera)' };
    out.bridge = b ? (b.connected ? `connected to ${b.url}` : `${b.status}${b.error ? `: ${b.error}` : ''}`) : 'none';
    out.picture = this.frame ? { age_s: +((now - this.frame.at) / 1000).toFixed(1), size: this.frame.width ? [this.frame.width, this.frame.height] : 'not decoded yet' } : `none on ${this.topics.image}`;
    const a = this.anchor();
    out.anchor = a ? `${a.prefix.slice(0, -1)} (${a.label}): base_link at its root body` : 'no SO-101 spawned (nor the anchor set): base_link taken at the world origin';
    const g = this.geometry();
    if (g.missing) out.missing = g.missing;
    else {
      const r3 = (v) => v.map((k) => +k.toFixed(3));
      out.geometry = {
        size: [g.width, g.height], fx: +g.fx.toFixed(1), fy: +g.fy.toFixed(1), cx: +g.cx.toFixed(1), cy: +g.cy.toFixed(1),
        position: r3(g.p), looking: r3(column(g.R, 2)), table_z: +this.tableZ(g).toFixed(4),
      };
    }
    if (!out.missing && !this.fresh) out.missing = this.frame ? 'the pictures stopped' : `no pictures on ${this.topics.image}`;
    return out;
  }
}

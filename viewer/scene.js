/* Rendering-independent scene and STL support. The viewer uses millimeters. */
"use strict";

const ReplayScene = (() => {
  const identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  const finite = (values, size) => Array.isArray(values) && values.length === size &&
    values.every(Number.isFinite);

  function multiply(a, b) {
    const out = new Float32Array(16);
    for (let col = 0; col < 4; col++) {
      for (let row = 0; row < 4; row++) {
        for (let k = 0; k < 4; k++) out[col * 4 + row] += a[k * 4 + row] * b[col * 4 + k];
      }
    }
    return out;
  }

  function point(matrix, x, y, z) {
    return [0, 1, 2].map(i => matrix[i] * x + matrix[4 + i] * y + matrix[8 + i] * z + matrix[12 + i]);
  }

  function fromPose(x, y, z, a, b, c, w) {
    const length = Math.hypot(a, b, c, w);
    a /= length; b /= length; c /= length; w /= length;
    return [
      1 - 2 * (b * b + c * c), 2 * (a * b + w * c), 2 * (a * c - w * b), 0,
      2 * (a * b - w * c), 1 - 2 * (a * a + c * c), 2 * (b * c + w * a), 0,
      2 * (a * c + w * b), 2 * (b * c - w * a), 1 - 2 * (a * a + b * b), 0,
      x, y, z, 1
    ];
  }

  function sample(track, lo, hi, t) {
    const a = lo * 7, b = hi * 7;
    let dot = 0;
    for (let k = 3; k < 7; k++) dot += track[a + k] * track[b + k];
    const sign = dot < 0 ? -1 : 1;
    dot = Math.min(1, Math.abs(dot));
    let wa = 1 - t, wb = t;
    if (dot < 0.9995) {
      const angle = Math.acos(dot);
      wa = Math.sin((1 - t) * angle) / Math.sin(angle);
      wb = Math.sin(t * angle) / Math.sin(angle);
    }
    return fromPose(
      track[a] + t * (track[b] - track[a]),
      track[a + 1] + t * (track[b + 1] - track[a + 1]),
      track[a + 2] + t * (track[b + 2] - track[a + 2]),
      ...[3, 4, 5, 6].map(k => wa * track[a + k] + sign * wb * track[b + k])
    );
  }

  function bracket(times, time) {
    if (time <= times[0]) return [0, 0, 0];
    let lo = 0, hi = times.length - 1;
    if (time >= times[hi]) return [hi, hi, 0];
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (times[mid] <= time) lo = mid;
      else hi = mid;
    }
    return [lo, hi, (time - times[lo]) / (times[hi] - times[lo])];
  }

  function floats(input, name) {
    let out;
    if (typeof input === "string") {
      const raw = atob(input);
      if (raw.length % 4) throw Error(name + " byte count must be divisible by four.");
      const bytes = Uint8Array.from(raw, c => c.charCodeAt(0));
      const nativeLittleEndian = new Uint8Array(new Uint32Array([1]).buffer)[0] === 1;
      if (!nativeLittleEndian) {
        const view = new DataView(bytes.buffer);
        out = Float32Array.from({length: raw.length / 4}, (_, i) => view.getFloat32(i * 4, true));
      } else {
        out = new Float32Array(bytes.buffer);
      }
    } else {
      if (!Array.isArray(input) || !input.every(Number.isFinite)) throw Error(name + " must contain numbers.");
      out = Float32Array.from(input);
    }
    if (!out.every(Number.isFinite)) throw Error(name + " contains an invalid number.");
    return out;
  }

  function decode(raw) {
    if (raw?.version !== 1) throw Error("Scene version must be 1.");
    const times = raw.times;
    if (!Array.isArray(times) || times[0] !== 0 ||
        !times.every((v, i) => Number.isFinite(v) && (!i || v > times[i - 1]))) {
      throw Error("Frame times must start at zero and increase in seconds.");
    }
    const vertices = floats(raw.vertices, "Vertices");
    if (!vertices.length || vertices.length % 18) throw Error("Vertices must be complete triangles.");
    const tracks = new Map();
    for (const [id, data] of Object.entries(raw.tracks || {})) {
      const values = floats(data, "Track " + id);
      if (values.length !== times.length * 7) throw Error("Track length differs from frame count: " + id);
      for (let i = 3; i < values.length; i += 7) {
        if (Math.abs(Math.hypot(...values.subarray(i, i + 4)) - 1) > 0.002) {
          throw Error("Invalid unit quaternion in track " + id);
        }
      }
      tracks.set(id, values);
    }
    const ids = new Set();
    if (!Array.isArray(raw.parts) || !raw.parts.length) throw Error("The scene needs at least one mesh part.");
    const parts = raw.parts.map(part => {
      const {id, layer, start, count, color, track, local} = part;
      if (typeof id !== "string" || !id || ids.has(id) ||
          typeof layer !== "string" || !layer ||
          !Number.isInteger(start) || start < 0 || start % 3 ||
          !Number.isInteger(count) || count <= 0 || count % 3 ||
          (start + count) * 6 > vertices.length || !finite(color, 3) ||
          color.some(v => v < 0 || v > 1) || (track != null && !tracks.has(track)) ||
          (local != null && !finite(local, 16))) throw Error("Invalid mesh part: " + id);
      ids.add(id);
      return {id, layer, start, count, color, track, local};
    });
    const paths = (raw.paths || []).map(path => {
      const {id, layer, count, color} = path;
      const values = floats(path.values, "Path " + id);
      if (typeof id !== "string" || typeof layer !== "string" ||
          !Number.isInteger(count) || count < 2 || values.length !== count * 3 * times.length ||
          !finite(color, 3)) throw Error("Invalid animated path: " + id);
      return {id, layer, count, color, values};
    });
    const camera = raw.camera;
    const validCamera = Array.isArray(camera) && camera.length === 3 && camera.every(row => finite(row, 3));
    return {times, tracks, parts, paths, vertices, description: String(raw.description || ""),
      camera: validCamera ? camera : [[1, 0, 0], [0, 1, 0], [0, 0, 1]]};
  }

  function stl(buffer, scale) {
    const view = new DataView(buffer);
    if (view.byteLength < 15) throw Error("The STL file is too short.");
    if (!Number.isFinite(scale) || scale <= 0) throw Error("Invalid STL scale.");
    const count = buffer.byteLength >= 84 ? view.getUint32(80, true) : 0;
    const binary = count > 0 && 84 + count * 50 === buffer.byteLength;
    let triangles;
    if (!binary) {
      const source = new TextDecoder().decode(buffer);
      if (!/^\s*solid(?:\s|$)/i.test(source) || !/\bendsolid\b/i.test(source)) {
        throw Error("Unsupported or truncated STL.");
      }
      const facets = Array.from(source.matchAll(/\bfacet\s+normal\b[\s\S]*?\bendfacet\b/gi));
      if (!facets.length) throw Error("The STL has no faces.");
      triangles = facets.map(([face]) => {
        const points = Array.from(face.matchAll(/\bvertex\s+(\S+)\s+(\S+)\s+(\S+)/gi),
          match => match.slice(1).map(Number));
        if (points.length !== 3) throw Error("Each STL facet needs three vertices.");
        return points;
      });
    }

    const size = binary ? count : triangles.length;
    const vertices = new Float32Array(size * 18);
    let cursor = 0;
    for (let index = 0; index < size; index++) {
      const points = binary ? [0, 1, 2].map(vertex => [0, 1, 2].map(axis =>
        view.getFloat32(96 + 50 * index + vertex * 12 + axis * 4, true))) : triangles[index];
      if (!points.every(p => p.every(Number.isFinite))) throw Error("STL contains nonfinite vertices.");
      const [a, b, c] = points;
      const u = b.map((v, i) => v - a[i]), v = c.map((p, i) => p - a[i]);
      const normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const length = Math.hypot(...normal);
      if (!length) continue;
      for (const p of points) {
        vertices.set([...p.map(value => value * scale), ...normal.map(n => n / length)], cursor);
        cursor += 6;
      }
    }
    if (!cursor || !vertices.every(Number.isFinite)) throw Error("The STL has no usable surface.");
    return vertices.subarray(0, cursor);
  }

  return {identity, multiply, point, fromPose, sample, bracket, decode, stl};
})();
if (typeof module !== "undefined") module.exports = ReplayScene;

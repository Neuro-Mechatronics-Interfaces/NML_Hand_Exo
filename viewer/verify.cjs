"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const zlib = require("node:zlib");
const {decode, bracket, sample, point, stl} = require("./scene.js");

const demoSource = fs.readFileSync(path.join(__dirname, "demo", "myohand.js"), "utf8");
const packed = demoSource.match(/const myoHandDemo = "([A-Za-z0-9+/=]+)"/)[1];
const scene = decode(JSON.parse(zlib.gunzipSync(Buffer.from(packed, "base64"))));
assert.equal(scene.times.at(-1), 6);
assert.equal(scene.paths.length, 39);
for (const layer of ["Bones", "Skin", "Context", "Linkages"]) {
  assert(scene.parts.some(part => part.layer === layer), "Missing " + layer);
}
assert.deepEqual(bracket(scene.times, .005), [0, 1, .5]);

const connectionPoint = (track, i, fraction, local) =>
  point(sample(track, i, Math.min(i + 1, scene.times.length - 1), fraction), ...local);
for (const digit of ["Thumb", "Index", "Middle", "Ring", "Pinky"]) {
  const id = digit + " link 1";
  const link = scene.parts.find(part => part.id === id);
  const first = scene.tracks.get(id), second = scene.tracks.get(digit + " link 2");
  const start = link.start * 6, end = (link.start + link.count) * 6;
  let furthest = -Infinity;
  for (let i = start; i < end; i += 6) furthest = Math.max(furthest, scene.vertices[i + 1]);
  let maximumGap = 0, sampleGap = 0, moved = 0;
  const initial = connectionPoint(second, 0, 0, [0,0,0]);
  for (let i = 0; i < scene.times.length; i++) {
    for (const fraction of [0, .25, .5, .75]) {
      const a = connectionPoint(first, i, fraction, [0, furthest - 1, 0]);
      const b = connectionPoint(second, i, fraction, [0,0,0]);
      const gap = Math.hypot(...a.map((v, k) => v - b[k]));
      maximumGap = Math.max(maximumGap, gap);
      if (!fraction) sampleGap = Math.max(sampleGap, gap);
      moved = Math.max(moved, Math.hypot(...b.map((v, k) => v - initial[k])));
    }
  }
  assert(moved > 2, digit + " motion should cover at least 2 mm");
  assert(sampleGap < .005, digit + " shared pin separated at a sampled pose");
  assert(maximumGap < .25, digit + " shared pin separated in interpolation");
  console.log(digit + " pin travel " + moved.toFixed(1) + " mm · maximum replay gap " + maximumGap.toFixed(3) + " mm");
}

const ascii = new TextEncoder().encode("solid sample\nfacet normal 0 0 1\nouter loop\n" +
  "vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid sample").buffer;
assert.deepEqual([...stl(ascii, 10)], [0,0,0,0,0,1,10,0,0,0,0,1,0,10,0,0,0,1]);
const binary = new DataView(new ArrayBuffer(134));
new Uint8Array(binary.buffer).set(new TextEncoder().encode("solid binary header"));
binary.setUint32(80, 1, true);
binary.setFloat32(108, 1, true);
binary.setFloat32(124, 1, true);
assert.deepEqual([...stl(binary.buffer, 10)], [...stl(ascii, 10)]);
assert.throws(() => stl(binary.buffer.slice(0, 97), 1), /Unsupported or truncated/);
assert.deepEqual(point(sample([0,0,0,0,0,0,1, 2,0,0,0,0,0,-1], 0, 1, .5), 1, 0, 0), [2,0,0]);

if (process.argv[2]) {
  const fitted = decode(JSON.parse(zlib.gunzipSync(fs.readFileSync(process.argv[2]))));
  assert(fitted.parts.some(part => part.layer === "Exoskeleton"));
  assert(fitted.times.at(-1) > 40);
  for (const name of ["finger_pointer:1", "finger_pointer:2", "finger_pointer:3", "finger_pointer:4", "/thumb:1/"]) {
    const changed = fitted.parts.filter(part => part.id.includes(name)).some(part => {
      const track = fitted.tracks.get(part.track);
      const initial = sample(track, 0, 0, 0);
      return fitted.times.some((_, i) =>
        sample(track, i, i, 0).some((value, k) => Math.abs(value - initial[k]) > .1));
    });
    assert(changed, name + " CAD linkage is static");
  }
  console.log("Fitted scene: " + fitted.parts.length + " parts through " + fitted.times.at(-1) + " s.");
}
console.log("Scene, rigid playback and STL checks passed.");

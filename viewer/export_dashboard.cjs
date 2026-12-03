/** Bake the recorded-fit playback from a trusted, generated NML dashboard. */
"use strict";

const fs = require("node:fs");
const vm = require("node:vm");
const {gzipSync} = require("node:zlib");
const {multiply, identity} = require("./scene.js");

const [flag, input, output] = process.argv.slice(2);
if (flag !== "--trusted-dashboard" || !input || !output || !/\.json(?:\.gz)?$/i.test(output)) {
  console.error("Usage: node export_dashboard.cjs --trusted-dashboard input.html output.json.gz");
  process.exit(2);
}

function dashboardRuntime(html) {
  const script = html.match(/<script>([\s\S]*?)<\/script>/)?.[1];
  if (!script?.includes("function startPipelineReplay(") ||
      !script.includes("function updateContactLinkages(") ||
      !script.includes("function interpolateHandFrame(")) {
    throw Error("Expected the generated dashboard with physical linkage and anatomy playback.");
  }
  const elements = new Map();
  const markup = html.slice(0, html.indexOf("<script>"));
  for (const [tag, id] of markup.matchAll(/<[a-z][^>]*?\sid="([^"]+)"[^>]*>/gi)) {
    elements.set(id, {
      value: tag.match(/\bvalue="([^"]*)"/)?.[1] || "",
      checked: /\bchecked\b/.test(tag), style: {}, classList: {toggle() {}},
      append() {}, addEventListener() {}
    });
  }
  for (const [, id, value] of markup.matchAll(/<select[^>]*id="([^"]+)"[^>]*>\s*<option value="([^"]+)"/g)) {
    elements.get(id).value = value;
  }
  // Run the original fitted-replay math without launching a browser or drawing.
  // vm is only a compatibility shim. Use our own locally generated HTML.
  const noOp = () => {};
  const gl = new Proxy({getShaderParameter: () => true, getProgramParameter: () => true}, {
    get: (target, key) => target[key] || noOp
  });
  elements.get("canvas").getContext = () => gl;
  const context = vm.createContext({
    document: {
      getElementById(id) {
        if (!elements.has(id)) throw Error("Missing dashboard control: " + id);
        return elements.get(id);
      },
      createElement: () => ({})
    },
    window: {addEventListener: noOp}, performance, atob, Float32Array, Uint8Array,
    localStorage: {getItem: () => null, setItem: noOp},
    requestAnimationFrame: noOp, setTimeout: noOp
  });
  const capture = `
    startPipelineReplay(false);
    window.exporter = {
      data, anatomy, frames, referenceWristPart,
      at(i, fraction) {
        const first=frames[i], next=frames[Math.min(i+1, frames.length-1)];
        const frame=interpolateHandFrame(first,next,fraction);
        const cad=updateLinkages(frame,[0,0,0,0,0],fraction,next);
        return {bones:frame.transforms,cad,motors:window.linkageState.motorAngles};
      }
    };
  `;
  const closing = script.lastIndexOf("}");
  vm.runInContext(script.slice(0, closing) + capture + script.slice(closing), context, {timeout: 60000});
  if (!context.window.exporter?.anatomy) throw Error("The dashboard has no MyoHand anatomy.");
  return context.window.exporter;
}

function pose(matrix) {
  const [a,d,g,,b,e,h,,c,f,i] = matrix;
  const x = Math.sqrt(Math.max(0, 1 + a - e - i)) / 2 * (h < f ? -1 : 1);
  const y = Math.sqrt(Math.max(0, 1 - a + e - i)) / 2 * (c < g ? -1 : 1);
  const z = Math.sqrt(Math.max(0, 1 - a - e + i)) / 2 * (d < b ? -1 : 1);
  const w = Math.sqrt(Math.max(0, 1 + a + e + i)) / 2;
  if (w < .1) {
    // At a half turn, rotation signs come from the symmetric cross terms.
    if (Math.abs(x) >= Math.abs(y) && Math.abs(x) >= Math.abs(z)) {
      return normalizePose(matrix, [x, (b + d) / (4 * x), (c + g) / (4 * x), (h - f) / (4 * x)]);
    }
    if (Math.abs(y) >= Math.abs(z)) {
      return normalizePose(matrix, [(b + d) / (4 * y), y, (f + h) / (4 * y), (c - g) / (4 * y)]);
    }
    return normalizePose(matrix, [(c + g) / (4 * z), (f + h) / (4 * z), z, (d - b) / (4 * z)]);
  }
  return normalizePose(matrix, [x, y, z, w]);
}

function normalizePose(matrix, q) {
  const norm = Math.hypot(...q);
  return [...matrix.slice(12, 15), ...q.map(v => v / norm)];
}

const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
const toPacked = floats => Buffer.from(floats.buffer, floats.byteOffset, floats.byteLength).toString("base64");
const fromPacked = text => {
  const bytes = Uint8Array.from(Buffer.from(text, "base64"));
  return new Float32Array(bytes.buffer);
};

function bake(replay) {
  const {data, frames, anatomy} = replay;
  const times = [];
  const blocks = [], parts = [];
  const rawTracks = [];
  function vertices(encoded, scale) {
    const values = fromPacked(encoded);
    if (scale !== 1) {
      for (let i = 0; i < values.length; i += 6) {
        for (let j = 0; j < 3; j++) values[i + j] *= scale;
      }
    }
    const start = blocks.reduce((total, v) => total + v.length / 6, 0);
    blocks.push(values);
    return start;
  }
  function mesh(id, layer, part, base, track, local) {
    parts.push({id, layer, color: part.color || [.34,.69,.83], start: base + part.start,
      count: part.count, track, local});
  }
  const skeleton = vertices(data.hand.mesh, 1000);
  for (const [index, part] of data.hand.parts.entries()) {
    const name = anatomy.bone_geom_names[index];
    mesh(name, "Bones", part, skeleton, "b" + index);
    rawTracks.push(new Float32Array((2 * frames.length - 1) * 7));
  }
  const extras = vertices(anatomy.mesh, 1);
  for (const part of anatomy.parts) {
    const layer = {skin: "Skin", context: "Context", wrap: "Wrapping"}[part.layer];
    mesh(part.name, layer, part, extras, part.bone == null ? undefined : "b" + part.bone, part.local);
  }
  const cad = vertices(data.cad.mesh, 1);
  const assemblies = data.cad.groups.map((part, index) => {
    if (!part.count || replay.referenceWristPart(part.name)) return null;
    const color = data.contact.thumb_pad_attachment?.primary_part === part.name ? [1,.83,.22]
      : data.contact.thumb_pad_attachment?.distal_part === part.name ? [1,.48,.18] : part.color;
    const id = "cad:" + part.name;
    mesh(id, "Exoskeleton", {...part, color}, cad, "c" + index);
    return new Float32Array((2 * frames.length - 1) * 7);
  });
  const motorRanges = new Map();
  const count = 2 * frames.length - 1;
  for (let sample = 0; sample < count; sample++) {
    const index = Math.floor(sample / 2), fraction = (sample % 2) / 2;
    const time = frames[index].t + fraction * ((frames[index + 1]?.t || frames[index].t) - frames[index].t);
    times.push(Number((time - frames[0].t).toFixed(6)));
    const state = replay.at(index, fraction);
    for (const [motor, angle] of Object.entries(state.motors)) {
      const range = motorRanges.get(motor) || [Infinity, -Infinity];
      motorRanges.set(motor, [Math.min(range[0], angle), Math.max(range[1], angle)]);
    }
    for (const [i, matrix] of state.bones.entries()) rawTracks[i].set(pose(matrix), sample * 7);
    for (const [i, matrix] of state.cad.entries()) {
      if (!assemblies[i]) continue;
      const norm = Math.hypot(...matrix.slice(0, 3));
      if (Math.abs(norm - 1) > 1e-5) throw Error("Replay requires rigid CAD transforms.");
      assemblies[i].set(pose(matrix), sample * 7);
    }
  }
  const tracks = Object.fromEntries(rawTracks.map((track, index) => ["b" + index, toPacked(track)]));
  const shared = new Map();
  for (const [i, track] of assemblies.entries()) {
    if (!track) continue;
    const packed = toPacked(track), id = "c" + i;
    if (shared.has(packed)) {
      const part = parts.find(part => part.track === id);
      part.track = shared.get(packed);
    } else {
      tracks[id] = packed;
      shared.set(packed, id);
    }
  }
  const musclePaths = fromPacked(anatomy.muscle_paths);
  const stride = anatomy.path_points * 3;
  const paths = anatomy.muscle_names.map((id, m) => {
    const values = new Float32Array(count * stride);
    for (let sample = 0; sample < count; sample++) {
      const i = sample >> 1, l = (i * anatomy.muscle_names.length + m) * stride;
      const r = l + (sample % 2) * anatomy.muscle_names.length * stride;
      for (let k = 0; k < stride; k++) values[sample * stride + k] = (musclePaths[l + k] + musclePaths[r + k]) / 2;
    }
    return {id, layer:"Muscles", color:[.87,.39,.89], count:anatomy.path_points, values:toPacked(values)};
  });

  const mount = data.physical_model?.mounting_proposal;
  const packedVertices = Buffer.concat(blocks.map(v => Buffer.from(v.buffer, v.byteOffset, v.byteLength))).toString("base64");
  const long = mount?.forearm_axis.map(v => -v);
  const camera = long && [cross(long, mount.forearm_dorsal), long, mount.forearm_dorsal];
  for (const motor of ["1", "2", "3", "4", "5", "6"]) {
    const range = motorRanges.get(motor);
    if (!range?.every(Number.isFinite)) throw Error("Missing finite motor poses for M" + motor);
  }
  console.log("Recorded motion, motor angular spans (deg):", Object.fromEntries(
    Array.from(motorRanges, ([motor, [low, high]]) => ["M" + motor, Number((high - low).toFixed(2))])
  ));
  return {version:1, description:"MyoHand + fitted exoskeleton • baked recorded motion",
    vertices:packedVertices, parts, tracks, times, paths, camera};
}

const scene = bake(dashboardRuntime(fs.readFileSync(input, "utf8")));
const payload = JSON.stringify(scene);
fs.writeFileSync(output, /\.gz$/i.test(output) ? gzipSync(payload) : payload, {flag:"wx"});
console.log("Wrote " + scene.parts.length + " parts, " + scene.times.length + " frames to " + output);

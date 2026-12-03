"use strict";

(() => {
  const $ = id => document.getElementById(id);
  const {identity, multiply, point, fromPose, sample, bracket, decode, stl} = ReplayScene;
  const canvas = $("canvas");
  const gl = canvas.getContext("webgl2", {antialias: true});
  const status = (message, error = false) => {
    $("status").textContent = message;
    $("status").dataset.error = error;
  };
  if (!gl) {
    status("A WebGL2 browser with graphics acceleration is required.", true);
    return;
  }
  function shader(type, code) {
    const result = gl.createShader(type);
    gl.shaderSource(result, code);
    gl.compileShader(result);
    if (!gl.getShaderParameter(result, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(result));
    return result;
  }
  const program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, `#version 300 es
    layout(location=0) in vec3 position;
    layout(location=1) in vec3 normal;
    uniform mat4 pose;
    uniform mat3 camera;
    uniform vec3 center;
    uniform vec3 extent;
    out vec3 n;
    void main() {
      vec3 p = camera * ((pose * vec4(position,1.0)).xyz - center);
      gl_Position = vec4(p.xy / extent.xy, -p.z / extent.z, 1.0);
      n = camera * mat3(pose) * normal;
    }`));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `#version 300 es
    precision highp float;
    in vec3 n;
    uniform vec3 color;
    uniform float opacity;
    uniform bool lines;
    out vec4 pixel;
    void main() {
      float light = lines ? 1.0 : 0.43 + 0.57 * abs(dot(normalize(n), normalize(vec3(-.45,.6,1.))));
      pixel = vec4(color * light, opacity);
    }`));
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    status(gl.getProgramInfoLog(program), true);
    return;
  }
  gl.useProgram(program);
  const uniforms = Object.fromEntries(["pose", "camera", "center", "extent", "color", "opacity", "lines"]
    .map(name => [name, gl.getUniformLocation(program, name)]));
  gl.enable(gl.DEPTH_TEST);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.clearColor(.063, .094, .137, 1);

  const layers = new Map();
  const layerDefaults = {Skin: 0.2, Context: 0.32, Muscles: 0.85, Linkages: 0.86, Exoskeleton: 0.86};
  const hiddenByDefault = new Set(["Context", "Muscles", "Wrapping", "Joint axes", "Attachments"]);
  let scene, sceneBuffer, added = [], time = 0, direction = 1, playing = false, waiting = false;
  let center = [0, 0, 0], radius = 200, zoom = 1, pan = [0, 0], pitch = 0, yaw = 0, previous;
  const pathBuffer = gl.createBuffer();
  let pathVertices = new Float32Array();

  function buffer(vertices) {
    const target = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, target);
    gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
    return target;
  }
  function bind(target) {
    gl.bindBuffer(gl.ARRAY_BUFFER, target);
    gl.enableVertexAttribArray(0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
  }
  function bounds(vertices, start, count) {
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (let i = start * 6; i < (start + count) * 6; i += 6) {
      for (let j = 0; j < 3; j++) {
        lo[j] = Math.min(lo[j], vertices[i + j]); hi[j] = Math.max(hi[j], vertices[i + j]);
      }
    }
    return [lo, hi];
  }
  function layer(name) {
    if (layers.has(name)) return;
    const label = document.createElement("label");
    const checkbox = document.createElement("input");
    checkbox.type = "checkbox";
    checkbox.checked = !hiddenByDefault.has(name);
    const opacity = document.createElement("input");
    opacity.type = "range";
    opacity.min = 0; opacity.max = 1; opacity.step = .01;
    opacity.value = layerDefaults[name] ?? 1;
    opacity.setAttribute("aria-label", name + " opacity");
    label.append(checkbox, " " + name, opacity);
    $("layers").append(label);
    layers.set(name, {checkbox, opacity, label});
    checkbox.onchange = opacity.oninput = requestDraw;
  }
  const opacityOf = name => layers.get(name).checkbox.checked ? Number(layers.get(name).opacity.value) : 0;
  function fit() {
    if (!scene) return;
    const poses = poseAt();
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    const include = p => {
      for (let i = 0; i < 3; i++) {
        lo[i] = Math.min(lo[i], p[i]); hi[i] = Math.max(hi[i], p[i]);
      }
    };
    for (const part of [...scene.parts, ...added]) {
      if (!opacityOf(part.layer)) continue;
      const pose = partPose(part, poses);
      const [a, b] = part.bounds;
      for (const x of [a[0], b[0]]) for (const y of [a[1], b[1]]) for (const z of [a[2], b[2]]) {
        include(point(pose, x, y, z));
      }
    }
    if (Number.isFinite(lo[0])) {
      center = lo.map((v, i) => (v + hi[i]) / 2);
      radius = Math.max(10, Math.hypot(...hi.map((v, i) => (v - lo[i]) / 2)) * 1.06);
    }
    zoom = 1;
    pan = [0, 0];
    requestDraw();
  }

  function install(raw) {
    const next = decode(raw);
    for (const part of next.parts) part.bounds = bounds(next.vertices, part.start, part.count);
    const nextBuffer = buffer(next.vertices);
    if (sceneBuffer) gl.deleteBuffer(sceneBuffer);
    clearStl();
    scene = next;
    sceneBuffer = nextBuffer;
    time = 0; direction = 1; setPlaying(false);
    $("description").textContent = scene.description;
    for (const value of layers.values()) value.label.remove();
    layers.clear();
    for (const part of [...scene.parts, ...scene.paths]) layer(part.layer);
    $("attach").length = 1;
    for (const part of scene.parts.filter(part => part.track !== undefined && part.track !== null)) {
      $("attach").add(new Option(part.id, part.id));
    }
    $("seek").max = scene.times.at(-1);
    $("seek").disabled = $("play").disabled = scene.times.length < 2;
    $("fit").disabled = false;
    pathVertices = new Float32Array(Math.max(0, ...scene.paths.map(p => p.count)) * 6);
    setView();
    fit();
    status(scene.parts.length + " mesh parts · " + scene.times.length + " frames");
  }

  function poseAt(frame = bracket(scene.times, time)) {
    const poses = new Map();
    for (const [id, track] of scene.tracks) poses.set(id, sample(track, ...frame));
    return poses;
  }
  function partPose(part, poses) {
    if (part.parent) return multiply(partPose(part.parent, poses), part.local);
    const track = poses.get(part.track);
    return track && part.local ? multiply(track, part.local) : track || part.local || identity;
  }

  function requestDraw() {
    if (!waiting && scene) {
      waiting = true;
      requestAnimationFrame(render);
    }
  }
  function setPlaying(active) {
    playing = active;
    previous = undefined;
    $("play").textContent = playing ? "Pause" : "Play";
    requestDraw();
  }
  function setView() {
    const views = {orbit: [.35, -.28], dorsal: [0, 0], side: [0, Math.PI / 2], palmar: [0, Math.PI]};
    [pitch, yaw] = views[$("view").value];
    requestDraw();
  }

  function render(now) {
    waiting = false;
    const end = scene.times.at(-1);
    if (playing && end > 0) {
      const offset = direction > 0 ? time : 2 * end - time;
      const phase = (offset + Math.min(.08, (now - (previous ?? now)) / 1000) * Number($("speed").value)) % (2 * end);
      direction = phase <= end ? 1 : -1;
      time = end - Math.abs(phase - end);
    }
    previous = now;
    $("seek").value = time;
    $("time").value = time.toFixed(2) + " s";
    const scale = Math.min(window.devicePixelRatio, 1.5);
    const width = Math.max(1, Math.round(canvas.clientWidth * scale));
    const height = Math.max(1, Math.round(canvas.clientHeight * scale));
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width; canvas.height = height;
    }
    gl.viewport(0, 0, width, height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const cx = Math.cos(pitch), sx = Math.sin(pitch), cy = Math.cos(yaw), sy = Math.sin(yaw);
    const orientation = [
      [cy, 0, sy], [sx * sy, cx, -sx * cy], [-cx * sy, sx, cx * cy]
    ];
    const rows = orientation.map(row => [0, 1, 2].map(i =>
      row[0] * scene.camera[0][i] + row[1] * scene.camera[1][i] + row[2] * scene.camera[2][i]));
    gl.uniformMatrix3fv(uniforms.camera, false, [0, 1, 2].flatMap(i => rows.map(row => row[i])));
    gl.uniform3fv(uniforms.center, center.map((c, i) => c + pan[0] * rows[0][i] + pan[1] * rows[1][i]));
    const extent = radius / zoom;
    gl.uniform3f(uniforms.extent, extent * Math.max(1, width / height),
      extent * Math.max(1, height / width), radius * 12 / Math.min(zoom, 1));

    const frame = bracket(scene.times, time);
    const poses = poseAt(frame);
    const opaque = [], transparent = [];
    for (const part of [...scene.parts, ...added]) {
      const opacity = opacityOf(part.layer);
      if (!opacity) continue;
      const matrix = partPose(part, poses);
      const localCenter = part.bounds[0].map((lower, i) => (lower + part.bounds[1][i]) / 2);
      const position = point(matrix, ...localCenter);
      const depth = position.reduce((sum, value, i) => sum + value * rows[2][i], 0);
      (opacity < 1 ? transparent : opaque).push({part, matrix, opacity, depth});
    }
    let bound;
    gl.uniform1i(uniforms.lines, 0);
    gl.depthMask(true);
    for (const draw of [...opaque, ...transparent.sort((a, b) => a.depth - b.depth)]) {
      if (draw.opacity < 1) gl.depthMask(false);
      const source = draw.part.buffer || sceneBuffer;
      if (bound !== source) {
        bind(source);
        bound = source;
      }
      gl.uniformMatrix4fv(uniforms.pose, false, draw.matrix);
      gl.uniform3fv(uniforms.color, draw.part.color);
      gl.uniform1f(uniforms.opacity, draw.opacity);
      gl.drawArrays(gl.TRIANGLES, draw.part.start, draw.part.count);
    }
    gl.depthMask(false);
    gl.uniform1i(uniforms.lines, 1);
    gl.uniformMatrix4fv(uniforms.pose, false, identity);
    for (const path of scene.paths) {
      const opacity = opacityOf(path.layer);
      if (!opacity) continue;
      const [lo, hi, t] = frame;
      for (let i = 0; i < path.count; i++) {
        for (let k = 0; k < 3; k++) {
          const a = path.values[(lo * path.count + i) * 3 + k];
          const b = path.values[(hi * path.count + i) * 3 + k];
          pathVertices[i * 6 + k] = a + t * (b - a);
        }
      }
      bind(pathBuffer);
      gl.bufferData(gl.ARRAY_BUFFER, pathVertices.subarray(0, path.count * 6), gl.DYNAMIC_DRAW);
      gl.uniform3fv(uniforms.color, path.color);
      gl.uniform1f(uniforms.opacity, opacity);
      gl.drawArrays(gl.LINE_STRIP, 0, path.count);
    }
    gl.depthMask(true);
    if (playing) requestDraw();
  }

  $("play").onclick = () => setPlaying(!playing);
  $("fit").onclick = fit;
  $("view").onchange = setView;
  $("seek").oninput = () => {
    time = Number($("seek").value);
    setPlaying(false);
  };
  let drag;
  canvas.oncontextmenu = event => event.preventDefault();
  canvas.onpointerdown = event => {
    drag = {x: event.clientX, y: event.clientY, pan: event.button === 2};
    canvas.setPointerCapture(event.pointerId);
  };
  canvas.onpointermove = event => {
    if (!drag) return;
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    if (drag.pan) {
      const factor = 2 * radius / (zoom * Math.min(canvas.clientWidth, canvas.clientHeight));
      pan[0] -= dx * factor; pan[1] += dy * factor;
    } else {
      yaw += dx * .009; pitch += dy * .009;
    }
    drag.x = event.clientX; drag.y = event.clientY;
    requestDraw();
  };
  canvas.onlostpointercapture = () => { drag = undefined; };
  canvas.addEventListener("wheel", event => {
    event.preventDefault();
    zoom = Math.max(.2, Math.min(15, zoom * Math.exp(-event.deltaY * .001)));
    requestDraw();
  }, {passive: false});
  new ResizeObserver(requestDraw).observe(canvas);

  let loading = 0;
  $("open").onchange = async () => {
    const sequence = ++loading, file = $("open").files[0];
    if (!file) return;
    status("Opening " + file.name + "…");
    try {
      const gzip = /\.gz$/i.test(file.name);
      const text = gzip
        ? await new Response(file.stream().pipeThrough(new DecompressionStream("gzip"))).text()
        : await file.text();
      if (sequence === loading) install(JSON.parse(text));
    } catch (error) {
      if (sequence === loading) status(error.message, true);
    } finally {
      if (sequence === loading) $("open").value = "";
    }
  };

  function clearStl() {
    for (const part of added) gl.deleteBuffer(part.buffer);
    added = [];
    $("stlList").replaceChildren();
    layers.get("Added STL")?.label.remove();
    layers.delete("Added STL");
    requestDraw();
  }
  $("clearStl").onclick = clearStl;
  $("addStl").onclick = async () => {
    const file = $("stl").files[0];
    if (!scene || !file) {
      status("Select an STL file first.", true);
      return;
    }
    const parent = scene.parts.find(part => part.id === $("attach").value);
    const currentScene = scene;
    try {
      const values = ["x", "y", "z", "rx", "ry", "rz"].map(id => $(id).valueAsNumber);
      if (!values.every(Number.isFinite)) throw Error("Enter numeric placement values.");
      const [x, y, z, rx, ry, rz] = values;
      const spin = [rx, ry, rz].map((degrees, i) => {
        const r = degrees * Math.PI / 360, q = [0, 0, 0, Math.cos(r)];
        q[i] = Math.sin(r);
        return fromPose(0, 0, 0, ...q);
      });
      const local = multiply(spin[2], multiply(spin[1], spin[0]));
      local.set([x, y, z], 12);
      const units = Number($("units").value);
      const vertices = stl(await file.arrayBuffer(), units);
      if (currentScene !== scene) return;
      const count = vertices.length / 6;
      const part = {parent, local, count, start: 0, layer: "Added STL", color: [0.39, .86, .64],
        bounds: bounds(vertices, 0, count), buffer: buffer(vertices)};
      added.push(part);
      layer(part.layer);
      const entry = document.createElement("li");
      entry.textContent = file.name + " → " + (parent?.id || "world");
      $("stlList").append(entry);
      $("stl").value = "";
      status("Added " + file.name + " · " + count / 3 + " triangles");
      requestDraw();
    } catch (error) {
      status(error.message, true);
    }
  };

  canvas.addEventListener("webglcontextlost", () => {
    setPlaying(false);
    status("Graphics context lost. Reload the viewer to reopen the scene.", true);
  });
  async function openDemo() {
    const bytes = Uint8Array.from(atob(myoHandDemo), c => c.charCodeAt(0));
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
    const raw = JSON.parse(await new Response(stream).text());
    if (!loading) install(raw);
  }
  openDemo().catch(error => { if (!loading) status(error.message, true); });
})();

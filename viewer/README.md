# Standalone hand and arm replay

Open `index.html` in a current Chrome or Edge with WebGL2. Copy the whole `viewer` folder to use it in another project. It works over `file://` and loads its sample without a server, Python, MuJoCo, or an exoskeleton connection.

- **Play** runs the six-second demo. Scrub to pause, choose dorsal, side, or palmar views, and drag to orbit. Scroll to zoom and right-drag to pan.
- **Layers** controls bones, rigid skin proxies, muscle/tendon paths, the model's body context, and linkages. Enable **Context** and click **Fit view** to see the entire model. The context mesh comes from the MyoHand model and serves as anatomical context. It uses rigid pose tracks.
- **Add STL** accepts local ASCII or binary STL. Enter its source units, choose a fixed world placement or a named moving part, then set the placement in millimeters and degrees. Add multiple meshes as needed. Imported meshes stay in this tab. To share a scene with those meshes already placed, include them in the scene JSON.
- **Open another scene** loads local `.json` or `.json.gz`. The viewer sends no scene files or meshes over the network.

## Sample and lab replay

The included clip uses synthetic excitation in MyoHand/MuJoCo. Its two visual links per digit share joint locations derived from the model. These links illustrate movement and the scene format. The optional fitted replay below uses the real CAD and previously configured kinematics. The body context and skin proxies are rigid meshes, and the muscle lines are routed model tendons.

To bake your existing **generated** fitted dashboard into a local scene with the original mounted CAD and all five digit mechanisms, use Node.js 20+:

```powershell
node viewer/export_dashboard.cjs --trusted-dashboard data/all_finger_pipeline/interactive_dashboard.html fitted.json.gz
```

Open the gzip file with **Open another scene**. The exporter runs the existing dashboard's fitted recorded playback with virtual assistance off and samples its rigid poses every 20 ms. It exports anatomy, tendon paths, and visible fitted CAD assemblies. It leaves out electrode signals, controller settings, and the underlying recording files. The output contains recorded-motion-derived poses. Use your own locally generated dashboard as the trusted input because the exporter evaluates its JavaScript.

To regenerate the bundled synthetic clip, install `numpy`, `mujoco==3.6.0` and the MyoHand assets from `myosuite==2.12.2` in a Python environment, then run:

```powershell
python viewer/demo/export_myohand.py
node viewer/verify.cjs
```

`--model` can point to the compatible MyoHand entry XML if the assets are installed separately. The generator re-exports selected anatomy surfaces, computes the clip and tendon paths in MuJoCo, and packages the result as compressed scene data. MyoHand asset copyright 2020 Vikash Kumar, Vittorio Caggiano, and Huawei Wang, from MyoSim 0.1.0 / MyoSuite 2.12.2. The derived sample uses the [Apache 2.0 license](demo/MyoSim-LICENSE.txt). See the [MyoSim project](https://github.com/MyoHub/myo_sim).

## Scene format v1

Coordinates are right-handed in millimeters. Each scene can contain rigid hand, arm, body, CAD, or other meshes and optional animated paths.

| Field | Format |
| --- | --- |
| `version` | `1` |
| `description` | Display name or motion provenance |
| `times` | Increasing seconds beginning at zero. Use `[0]` for a static scene. |
| `vertices` | Shared triangle buffer as flat XYZ and normal XYZ per vertex. Accepts a number array or base64 little-endian Float32 bytes. |
| `parts` | Array of `{id, layer, start, count, color, track?, local?}`. Use unique part IDs, vertex offsets and counts in multiples of three, and RGB values from 0 to 1. |
| `tracks` | Object keyed by track name. Each value has seven numbers per sample `[tx, ty, tz, qx, qy, qz, qw]`. Accepts the same numeric encoding as `vertices`. |
| `paths` | Optional array of `{id, layer, count, color, values}`. The fixed point count `count` applies per frame. Store world XYZ values in frame order with the same numeric encoding as `vertices`. |
| `camera` | Optional three orthonormal rows for screen right, screen up, and toward the camera. Defaults to world +X, +Y, and +Z. |

A mesh's `local` is an optional column-major 4×4 matrix mapping vertices into its track frame, or into world space for a fixed part. Poses interpolate translation linearly and rotation by shortest-path quaternion interpolation. Export closed-chain poses at sufficient frequency to keep mating pins visually together between samples. The viewer only plays supplied motion. It can display precomputed body or STL motion produced by any simulator or tracker that supplies these transforms.

Run `node viewer/verify.cjs fitted.json.gz` to check the demo, both STL encodings, and all five digit mechanisms in a local fitted export.

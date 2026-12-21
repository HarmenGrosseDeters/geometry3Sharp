# Sculptor Commands (`g3cli sculpt`)

The `sculpt` command group (`sculpt_new`, `sculpt_apply`, `sculpt_undo`, `sculpt_show`, `sculpt_export`) manages a deterministic JSON op-log session so a caller or LLM can construct a closed 3D solid step by step—from starting stock through rough cuts to detail—with exact replay, visual feedback, and strict refusal semantics.

On the CLI, both `g3cli sculpt <subcommand>` and `g3cli sculpt_<subcommand>` invoke the same command definition. Over MCP (`g3cli mcp`), the flat tool names `sculpt_new`, `sculpt_apply`, `sculpt_undo`, `sculpt_show`, and `sculpt_export` are exposed.

---

## Commands

| CLI | MCP tool | Summary |
|---|---|---|
| `g3cli sculpt new` | `sculpt_new` | Initialize a versioned `session.json` with a closed procedural starting stock |
| `g3cli sculpt apply` | `sculpt_apply` | Validate and apply one op (`add`, `subtract`, `intersect`, `offset`, `fillet`, `mirror`); refused ops leave the session byte-for-byte unchanged |
| `g3cli sculpt undo` | `sculpt_undo` | Remove the trailing `count` ops (default `1`) and replay the remaining log |
| `g3cli sculpt show` | `sculpt_show` | Replay the session, report metrics (including bounded ray `min_wall_thickness`), and optionally render a 4-view PNG (`FRONT`, `SIDE`, `TOP`, `ISO`) |
| `g3cli sculpt export` | `sculpt_export` | Replay deterministically and write the clean closed solid to `stl`, `obj`, `off`, `ply`, `3mf`, `gltf`, `glb`, or `g3mesh` |

---

## Session Schema & Determinism

`session.json` (`schema_version: 1`) is the sole source of truth and is always written atomically via temp file + replace:

- `start_stock`: primitive specification (`primitive`, `params`, optional `transform`)
- `ops[]`: ordered array of `{ id, type, label?, params }`
- `max_ops` (default `64`, hard cap `256`) and `max_triangles` (default `200000`, hard cap `1000000`)

Replaying the same log uses `ExactMeshBoolean.Seed = 31337` and invariant-culture JSON, yielding bit-identical meshes, metrics, and PNG bytes.

---

## Primitives & Transforms

Every primitive is generated in double precision in a Z-up frame and verified closed, manifold, and positive-volume before use:

- `box`: `{ "size": [sx, sy, sz], "center"?: [cx, cy, cz] }`
- `cylinder`: `{ "radius": r | ("bottom_radius": r0, "top_radius": r1), "height": h, "segments"?: 32, "centered"?: false }`
- `cone`: `{ "radius": r, "height": h, "segments"?: 32, "centered"?: false }`
- `sphere`: `{ "radius": r, "segments"?: 24, "center"?: [cx, cy, cz] }` (normalized-cube sphere via `Sphere3Generator_NormalizedCube`)
- `torus`: `{ "major_radius": R, "minor_radius": r, "major_segments"?: 32, "minor_segments"?: 16 }` (`r < R`)
- `extrude_polygon`: `{ "points": [[x, y], ...], "height": h, "centered"?: false }` (simple polygon validated against 2D self-intersection)

Optional `transform` (applied in order `scale` → `rotate` → `translate`):
- `scale`: positive finite scalar or `[sx, sy, sz]` (negative scale is rejected; use `mirror`)
- `rotate_euler_deg`: `[rx, ry, rz]` (degrees, X then Y then Z) or `rotate_axis_angle_deg`: `{ "axis": [ax, ay, az], "angle_deg": deg }`
- `translate`: `[tx, ty, tz]`

---

## Operations & Exactness Labels

Every op reports `exactness` (`"exact"` or `"band_certified"`), `exactness_method` (`"exact_arrangement"`, `"exact_reflection"`, or `"band_certified"`), `clean`, `volume`, `volume_delta`, and `triangles`. Sessions track `all_exact` and `band_certified_ops`.

- `add`, `subtract`, `intersect`: `ExactMeshBoolean` with `SafeRounding = true` (`exact` / `exact_arrangement`).
- `mirror`: reflection across `axis` (`"x" | "y" | "z"`) at `offset` (default `0`) with winding flip:
  - `mode: "flip"` (`exact` / `exact_reflection`, zero rounding)
  - `mode: "union"` (default; `ExactMeshBoolean` union with reflected copy, `exact` / `exact_arrangement`)
- `offset`: `distance > 0`, `direction: "outward" | "inward"` (default `"outward"`):
  - `style: "mitered"` (default): `MeshMiteredOffset` with `SafeRounding = true` (`exact` / `exact_arrangement`)
  - `style: "rounded"` (opt-in): `MeshOffset` (`band_certified`; refused when `require_certified: true` and not certified)
- `fillet`: `radius > 0`:
  - `style: "chamfer"` (default, `mode: "convex"` only): local triangular bevel-cut prisms subtracted via `ExactMeshBoolean` (`exact` / `exact_arrangement`, capped at `256` sharp convex edges above `min_dihedral_deg`, default `30`; endpoints incident to sharp concave edges are not padded so interior faces stay untouched; `mode: "concave"` / `"both"` are rejected)
  - `style: "round"` (opt-in): morphological opening/closing (`mode: "convex" | "concave" | "both"`) via `MeshOffset` (`band_certified`; refused when `require_certified: true` and not certified; `max_triangles` enforced after each intermediate pass)

---

## 4-View Feedback (`sculpt_show`)

- Renders a deterministic 2×2 RGB PNG (`FRONT`, `SIDE`, `TOP`, `ISO`, default `1024×1024`, bounds `128..2048`) framed uniformly from `MeshRepairMetrics.TriangleBounds` with power-of-two coordinate normalization (scale-invariant across `2^k`), two-light flat shading, silhouette/crease darkening, orientation triads, and bitmap labels.
- Pass `image` to write a `.png` file, or `inline_image: true` over MCP to receive the PNG as an MCP `image` content block alongside JSON metrics.
- Computes bounded ray-based `min_wall_thickness` (`MeshWallThickness.Methods.Ray` on triangle centroids) when `closed == true` and `triangles <= wall_max_triangles` (default `20000`, hard cap `100000`). Otherwise reports `min_wall_thickness: null` with `wall_thickness_skipped_reason`.

---

## Export Precision & Component Count

- `clean: true` means closed, manifold, consistently oriented, non-degenerate, non-inverted, and free of self-intersections; it allows multiple disjoint solids (e.g. mirrored parts before bridging). Every `sculpt_*` response reports top-level `single_component` (`components == 1`), `sculpt_apply`, `sculpt_undo`, `sculpt_show`, and `sculpt_export` emit a warning when `components > 1`, and `sculpt_apply` / `sculpt_export` accept `require_single_component: true` to refuse disconnected outputs.
- Binary `.stl` stores **float32** coordinates and may collapse near-degenerate slivers or introduce crossings on read-back (`sculpt_export` sets `float32_coordinates: true` and surfaces `MeshFiles.CheckFloat32Stl` warnings). Prefer `obj`, `ply`, `off`, `g3mesh`, or ASCII STL (`binary: false`) to preserve the exact double-precision mesh.

---

## MCP Validation & Caps

Over MCP (`args.IsMcp == true`):
- **Path containment:** `session`, `image`, and `output` must be relative paths inside the server working directory; absolute paths, `..` segments, and symbolic links (including dangling links) resolving outside the server working directory are rejected with `invalid_arguments`.
- **Strict JSON validation:** wrong JSON types, missing required keys, unknown properties, `NaN`/`±Infinity`, non-positive dimensions, negative scales, and out-of-range counts fail atomically before mutating state.
- **Hard caps:** `max_ops <= 256`, `max_triangles <= 1000000`, `max_pieces <= 2000000` (MCP default `500000` when omitted/`0`), session file size `<= 4 MiB` (bounded stream read), inline JSON payload `<= 256 KiB`, primitive `segments <= 128` (`sphere <= 64`), polygon vertices `<= 256`, chamfer edges `<= 256`, render size `<= 2048`.
- **Cancellation:** `timeout_ms` (and server `--timeout-ms`) propagates through `ExactMeshBoolean`, `MeshMiteredOffset`, `MeshOffset`, `MeshWallThickness`, and `SculptRenderer`.

# Sculptor M4 Evaluation Harness

Pre-registered evaluation of `g3cli sculpt` across 20 generic, non-branded 3D modeling prompts plus 1 analytic canary and 2 blind-judge decoy controls.

No mesh files or PNG renders are committed in this directory.

## Files

- `prompts.json` — fixed canary, 20 stratified prompts (`solids`, `mechanical`, `turned`, `figurative`), 2 decoys, seeds (`31337` geometry, `20261220` shuffle), step budget (`<= 20` committed `sculpt_apply` ops, `<= 30` tool calls), and pass score (`>= 4 / 5`).
- `prepare_judge_queue.py` — builds the 2 decoys via `g3cli sculpt`, shuffles all 22 renders with the pre-registered seed, and writes an anonymized `blind_judge/queue.json` containing only `item_id`, PNG filename, and text prompt (no op logs, no metrics, no decoy labels).
- `score_eval.py` — joins builder reports, blind-judge scores, and the private key map into deterministic summary statistics.

## M4 Results (`f618cc4f034a44fd73e8c52cc99b7e570bbe2bb3`)

- **Model configuration:** `invoke_subagent` (`Model: "inherit"` from the host session; exact backend model identifier is not exposed to agent tools) for both 4 parallel builder batches and 1 separate fresh blind-judge session.
- **Canary (`cube 20 mm with a 5 mm through-hole`, `segments = 32`):** **PASS**
  - Measured volume: `7609.819355967736 mm³`
  - Exact regular-32-gon tessellated volume: `7609.819355967744 mm³` (relative error `1.076e-15`)
  - Smooth analytic volume: `7607.300918301275 mm³` (relative error `0.033%`, limit `1%`)
  - `genus = 1`, `clean = true`, `all_exact = true`, `band_certified_ops = 0`
- **Blind-judge decoy calibration:** **2 / 2 caught**
  - `d01` (plain 20 mm cube vs `"chess pawn"`): **`1 / 5`**
  - `d02` (plain sphere vs `"L-bracket with bolt holes"`): **`1 / 5`**
- **Overall (20 prompts):** **`20 / 20 (100.0%)`** passed all three gates
  - Valid closed clean output (`clean == true`): `20 / 20`
  - Every committed op `exact` (`band_certified_ops == 0`): `20 / 20`
  - Blind-judge prompt fit `>= 4 / 5`: `20 / 20` (`18` scored `5 / 5`, `2` scored `4 / 5`: `p16` humanoid figurine, `p20` blacksmith anvil)
  - Committed `sculpt_apply` ops: median `4.0`, p90 `10.0`, max `12` (budget `20`)
  - Total tool calls: min `3`, median `6`, max `18` (budget `30`)
  - Triangles: min `24`, max `4410`, total `23394`
  - Failures by cause: none (`0`)

## Per-Prompt Table

| ID | Group | Ops | Calls | Tris | Genus | Min wall | Judge | Pass |
|---|---|---:|---:|---:|---:|---:|---:|:---:|
| `p01` | solids | 1 | 3 | 24 | 0 | 12.000 | 5 | yes |
| `p02` | solids | 1 | 3 | 60 | 0 | 20.000 | 5 | yes |
| `p03` | solids | 1 | 3 | 512 | 0 | 3.995 | 5 | yes |
| `p04` | solids | 2 | 4 | 896 | 1 | 3.000 | 5 | yes |
| `p05` | solids | 1 | 3 | 152 | 1 | 6.000 | 5 | yes |
| `p06` | mechanical | 5 | 7 | 668 | 4 | 4.526 | 5 | yes |
| `p07` | mechanical | 1 | 3 | 36 | 0 | 14.000 | 5 | yes |
| `p08` | mechanical | 2 | 4 | 388 | 1 | 5.822 | 5 | yes |
| `p09` | mechanical | 2 | 4 | 272 | 1 | 9.000 | 5 | yes |
| `p10` | mechanical | 1 | 3 | 140 | 0 | 7.064 | 5 | yes |
| `p11` | turned | 7 | 12 | 3260 | 0 | 2.303 | 5 | yes |
| `p12` | turned | 4 | 7 | 1176 | 1 | 4.976 | 5 | yes |
| `p13` | turned | 10 | 12 | 4156 | 0 | 3.734 | 5 | yes |
| `p14` | turned | 12 | 14 | 4410 | 2 | 5.000 | 5 | yes |
| `p15` | turned | 10 | 12 | 3338 | 0 | 2.674 | 5 | yes |
| `p16` | figurative | 7 | 18 | 1458 | 0 | 4.000 | 4 | yes |
| `p17` | figurative | 4 | 6 | 584 | 0 | 5.000 | 5 | yes |
| `p18` | figurative | 4 | 6 | 1322 | 0 | 7.932 | 5 | yes |
| `p19` | figurative | 4 | 6 | 264 | 0 | 1.583 | 5 | yes |
| `p20` | figurative | 4 | 9 | 278 | 0 | 5.418 | 4 | yes |

## Weak Points

1. **Same-family builder and judge:** both ran with `Model: "inherit"` (exact backend version string not exposed by the harness). Although the blind judge had no op logs and caught both decoys at `1 / 5`, a cross-model judge would reduce correlated blind spots.
2. **No `revolve` primitive or exact rolling-ball fillet:** turned parts (`p11`, `p13`–`p15`) required `7–12` stacked frustums/cylinders (`3,260–4,410` tris), and figurative parts (`p16`, `p20`) scored `4 / 5` due to slab-like torso/joint simplification and horn-junction facets.
3. **Full replay on every `apply`:** deterministic replay re-runs `ops[0..k-1]` on each step; fast here (`<= 12` ops, `<= 4.4k` tris), but long sessions would benefit from optional content-addressed checkpoint caching.
4. **Judge JSON syntax fix:** 3 entries in raw judge output omitted the `"item_id":` key name; repaired purely syntactically before scoring without changing any score or justification.

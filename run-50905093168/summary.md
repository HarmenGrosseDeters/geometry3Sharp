# QuadRemesher against quadriflow, tmesh

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 8 | 4 (50.0 %) | 0.952 | 0.874 | 0.114 | 20.5 | 1.56 | 3.14 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 1 (50.0 %) | 0.97 | 0.845 | 0.121 | 23.3 | 1.6 | 3.21 |
| 2-10k | 1 | 0 (0.0 %) | - | - | - | - | - | 1.23 |
| <2k | 4 | 3 (75.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 3.14 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 14.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 3 | 1 (33.3 %) | 0.97 | 0.845 | 0.121 | 23.3 | 1.6 | 3.13 |
| genus 1 | 3 | 2 (66.7 %) | 0.961 | 0.812 | 0.179 | 20.3 | 1.58 | 1.23 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.848 | 0.904 | 0.108 | 17.6 | 1.44 | 3.17 |
| genus 4+ | 1 | 0 (0.0 %) | - | - | - | - | - | 4.09 |

### ours — validity, quality (faces/target <= 1.5 & Hausdorff <= 0.5 s), and split

- **all** (N=8): Status==Success `4/8 (50.0 %)`, validity `oracle_ok` `0/8 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/8 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/8` (failures: `0/8`, ex `[]`)
- **preview(50:120)** (N=1): Status==Success `0/1 (0.0 %)`, validity `oracle_ok` `0/1 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/1 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/1` (failures: `0/1`, ex `[]`)
- **held-out(120:850)** (N=7): Status==Success `4/7 (57.1 %)`, validity `oracle_ok` `0/7 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/7 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/7` (failures: `0/7`, ex `[]`)

Failure classes (ours):
- `NoFaces`: 4 (examples: ['188498', '45562', '822696', '87687'])
- `Success_Failed_Strict_Oracle`: 4 (examples: ['1620064', '358257', '70561', '94153'])

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 8 | 8 (100.0 %) | 0.907 | 1 | 0.0526 | 31.7 | 2.05 | 0.966 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 2 (100.0 %) | 0.852 | 1 | 0.0467 | 31.7 | 2.03 | 0.847 |
| 2-10k | 1 | 1 (100.0 %) | 0.943 | 1 | 0.127 | 62.6 | 3.27 | 0.192 |
| <2k | 4 | 4 (100.0 %) | 0.982 | 1 | 0.0574 | 24.8 | 1.64 | 1.55 |
| >100k | 1 | 1 (100.0 %) | 0.848 | 1 | 0.0434 | 66.1 | 3.41 | 8.27 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 3 | 3 (100.0 %) | 0.834 | 1 | 0.0434 | 48.8 | 2.84 | 1.05 |
| genus 1 | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0758 | 23.6 | 1.73 | 0.342 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.943 | 1 | 0.0389 | 25.9 | 1.55 | 3.08 |
| genus 4+ | 1 | 1 (100.0 %) | 0.871 | 1 | 0.0618 | 34.5 | 2.37 | 0.876 |

## tmesh

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 8 | 0 (0.0 %) | - | - | - | - | - | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| <2k | 8 | 0 (0.0 %) | - | - | - | - | - | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 1 | 1 | 0 (0.0 %) | - | - | - | - | - | 3.06 |
| genus 2-3 | 1 | 0 (0.0 %) | - | - | - | - | - | 2.28 |
| genus ? | 6 | 0 (0.0 %) | - | - | - | - | - | 0 |

### tmesh — validity, quality (faces/target <= 1.5 & Hausdorff <= 0.5 s), and split

- **all** (N=8): Status==Success `0/8 (0.0 %)`, validity `oracle_ok` `0/8 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/8 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `1/8` (failures: `1/8`, ex `['70561']`)
- **preview(50:120)** (N=1): Status==Success `0/1 (0.0 %)`, validity `oracle_ok` `0/1 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/1 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/1` (failures: `0/1`, ex `[]`)
- **held-out(120:850)** (N=7): Status==Success `0/7 (0.0 %)`, validity `oracle_ok` `0/7 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/7 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `1/7` (failures: `1/7`, ex `['70561']`)

Failure classes (tmesh):
- `Skipped`: 6 (examples: ['188498', '45562', '358257', '822696', '87687', '94153'])
- `flipped_quads`: 2 (examples: ['1620064', '70561'])


## Canaries
````
CANARY genus-2 (tmesh): status=Success used=True F=443 Q=1 man=True b=0 triClosed=True finite=True chi=-2 topoOk=True diagFlips=0 normFlips=0 nonConvex=13 evalDegen=0 H=0.0100 ok=True
CANARY 79241 (baseline): in=(C=1, chi=-2) status=NoFaces err=the input is closed but the extracted faces have the wrong topology (Euler characteristic 2 instead of -2, 578 faces); Result is those faces ok=True
CANARY 79241 (tmesh): status=NoFaces used=False F= Q= man= b= triClosed=False finite=False chi= topoOk=False diagFlips=0 normFlips=0 nonConvex=0 evalDegen=0 H=NaN ok=True
CANARYVAR genus-2 fix1 {"status":"Success","reason":"","lib_flipped":0,"lib_degen":0,"patches":65,"faces":403,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":true,"ms":219}
CANARYVAR genus-2 fix2 {"status":"Success","reason":"","lib_flipped":0,"lib_degen":0,"patches":26,"faces":413,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":true,"ms":171}
CANARYVAR genus-2 both {"status":"Success","reason":"","lib_flipped":0,"lib_degen":0,"patches":59,"faces":374,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":true,"ms":167}
CANARYVAR 79241 fix1 {"status":"NoFaces","reason":"degenerate_quads: 127","lib_flipped":30,"lib_degen":127,"patches":582,"faces":0,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":false,"ms":4370}
CANARYVAR 79241 fix2 {"status":"NoFaces","reason":"flipped_quads: 13","lib_flipped":13,"lib_degen":0,"patches":507,"faces":0,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":false,"ms":4167}
CANARYVAR 79241 both {"status":"NoFaces","reason":"degenerate_quads: 135","lib_flipped":21,"lib_degen":135,"patches":598,"faces":0,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":false,"ms":4236}
````

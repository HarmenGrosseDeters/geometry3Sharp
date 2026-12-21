# QuadRemesher against tmesh

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## tmesh

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 30 (3.5 %) | 2.63 | 1 | 0.419 | 69 | 5.29 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 29 | 11 (37.9 %) | 2.76 | 1 | 0.479 | 71.5 | 5.44 | 3.95 |
| 2-10k | 23 | 9 (39.1 %) | 2.21 | 1 | 0.417 | 71.7 | 5.47 | 1.99 |
| 40-100k | 9 | 3 (33.3 %) | 2.94 | 1 | 0.421 | 62.8 | 4.82 | 6.02 |
| <2k | 786 | 6 (0.8 %) | 1.98 | 1 | 0.385 | 70.6 | 5.38 | 0 |
| >100k | 3 | 1 (33.3 %) | 2.95 | 1 | 0.604 | 58.2 | 4.78 | 19.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 34 | 19 (55.9 %) | 2.61 | 1 | 0.454 | 69.3 | 5.28 | 2.95 |
| genus 1 | 19 | 7 (36.8 %) | 2.62 | 1 | 0.376 | 63.3 | 4.82 | 3.21 |
| genus 2-3 | 6 | 2 (33.3 %) | 2.3 | 1 | 0.445 | 68 | 5.21 | 3.31 |
| genus 4+ | 18 | 2 (11.1 %) | 2.97 | 1 | 0.468 | 81.1 | 8.42 | 3.13 |
| genus ? | 773 | 0 (0.0 %) | - | - | - | - | - | 0 |

### tmesh — validity, quality (faces/target <= 1.5 & Hausdorff <= 0.5 s), and split

- **all** (N=850): Status==Success `30/850 (3.5 %)`, validity `oracle_ok` `28/850 (3.3 %)`, quality (`f/t<=1.5 & H<=0.5s`) `1/850 (0.1 %)`, `2^k` bit-identical `28/28`, Hausdorff max/s median `0.315`, faces/target median `2.61`, irregular/v median `0.414`, UV fold-over pre-round `36/850` (failures: `30/822`, ex `['1146169', '98660', '60517', '133991', '107434', '135066', '1681124', '81290', '200080', '70561']`)
- **tuning(0:50)** (N=50): Status==Success `2/50 (4.0 %)`, validity `oracle_ok` `2/50 (4.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/50 (0.0 %)`, `2^k` bit-identical `2/2`, Hausdorff max/s median `0.559`, faces/target median `2`, irregular/v median `0.396`, UV fold-over pre-round `1/50` (failures: `1/48`, ex `['1681124']`)
- **preview(50:120)** (N=70): Status==Success `1/70 (1.4 %)`, validity `oracle_ok` `1/70 (1.4 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/70 (0.0 %)`, `2^k` bit-identical `1/1`, Hausdorff max/s median `0.67`, faces/target median `3.32`, irregular/v median `0.619`, UV fold-over pre-round `1/70` (failures: `1/69`, ex `['1036318']`)
- **held-out(120:850)** (N=730): Status==Success `27/730 (3.7 %)`, validity `oracle_ok` `25/730 (3.4 %)`, quality (`f/t<=1.5 & H<=0.5s`) `1/730 (0.1 %)`, `2^k` bit-identical `25/25`, Hausdorff max/s median `0.299`, faces/target median `2.62`, irregular/v median `0.411`, UV fold-over pre-round `34/730` (failures: `28/705`, ex `['1146169', '98660', '60517', '133991', '107434', '135066', '81290', '200080', '70561', '162861']`)

Failure classes (tmesh):
- `Skipped`: 773 (examples: ['57191', '94203', '518093', '269123', '111048', '37881'])
- `flipped_quads`: 49 (examples: ['1146169', '98660', '702420', '60517', '201959', '133991'])


## Canaries
````
CANARY genus-2 (tmesh): status=Success used=True F=443 Q=1 man=True b=0 triClosed=True finite=True chi=-2 topoOk=True diagFlips=0 normFlips=0 nonConvex=13 evalDegen=0 H=0.0100 ok=True
CANARY 79241 (baseline): in=(C=1, chi=-2) status=NoFaces err=the input is closed but the extracted faces have the wrong topology (Euler characteristic 2 instead of -2, 578 faces); Result is those faces ok=True
CANARY 79241 (tmesh): status=NoFaces used=False F= Q= man= b= triClosed=False finite=False chi= topoOk=False diagFlips=0 normFlips=0 nonConvex=0 evalDegen=0 H=NaN ok=True
CANARYVAR genus-2 fix1 {"status":"Success","reason":"","lib_flipped":0,"lib_degen":0,"patches":65,"faces":403,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":true,"ms":278}
CANARYVAR genus-2 fix2 {"status":"Success","reason":"","lib_flipped":0,"lib_degen":0,"patches":26,"faces":413,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":true,"ms":233}
CANARYVAR genus-2 both {"status":"Success","reason":"","lib_flipped":0,"lib_degen":0,"patches":59,"faces":374,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":true,"ms":211}
CANARYVAR 79241 fix1 {"status":"NoFaces","reason":"degenerate_quads: 127","lib_flipped":30,"lib_degen":127,"patches":582,"faces":0,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":false,"ms":4914}
CANARYVAR 79241 fix2 {"status":"NoFaces","reason":"flipped_quads: 13","lib_flipped":13,"lib_degen":0,"patches":507,"faces":0,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":false,"ms":4790}
CANARYVAR 79241 both {"status":"NoFaces","reason":"degenerate_quads: 135","lib_flipped":21,"lib_degen":135,"patches":598,"faces":0,"f_over_t":null,"eval_diag_flipped":0,"eval_normal_flipped":0,"eval_degen":0,"oracle_ok":false,"ms":4740}
== canary genus2 (voxel block, creases)
canary base: status=Success oracle_ok=True faces=443 hausdorff=0.0100
canary noop: folds=0 identical=True
canary injected hausdorff=0.0100 (base 0.0100)
canary inject: moved=12 folds_injected=18 after=0 stop=converged sweeps=7 oracle_ok=True dHausdorff=0.0000
canary negative: oracle_ok=False (must be False)
CANARY OK
== canary sphere (smooth)
canary base: status=Success oracle_ok=True faces=413 hausdorff=0.4865
canary noop: folds=0 identical=True
canary injected hausdorff=0.4865 (base 0.4865)
canary inject: moved=12 folds_injected=27 after=0 stop=converged sweeps=7 oracle_ok=True dHausdorff=0.0298
canary negative: oracle_ok=False (must be False)
CANARY OK
````

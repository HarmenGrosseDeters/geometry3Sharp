# QuadRemesher against tmesh

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 452 (53.2 %) | 0.915 | 0.862 | 0.146 | 22 | 1.54 | 3.35 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 136 (54.6 %) | 0.923 | 0.86 | 0.145 | 22.1 | 1.54 | 3.3 |
| 2-10k | 251 | 119 (47.4 %) | 0.921 | 0.852 | 0.162 | 22.4 | 1.54 | 2.99 |
| 40-100k | 150 | 85 (56.7 %) | 0.919 | 0.856 | 0.156 | 22.3 | 1.55 | 4.43 |
| <2k | 120 | 66 (55.0 %) | 0.918 | 0.865 | 0.142 | 21.8 | 1.52 | 2.47 |
| >100k | 80 | 46 (57.5 %) | 0.895 | 0.89 | 0.116 | 18.9 | 1.48 | 8.06 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 273 (74.8 %) | 0.91 | 0.864 | 0.141 | 21.5 | 1.53 | 3.19 |
| genus 1 | 177 | 106 (59.9 %) | 0.933 | 0.868 | 0.145 | 22 | 1.54 | 3.15 |
| genus 2-3 | 98 | 44 (44.9 %) | 0.91 | 0.855 | 0.163 | 23.9 | 1.56 | 3.52 |
| genus 4+ | 210 | 29 (13.8 %) | 0.914 | 0.83 | 0.191 | 25.6 | 1.62 | 3.63 |

### ours — strict oracle & held-out split

- **all** (N=850): Status==Success `452/850 (53.2 %)`, strict `oracle_ok` `0/850 (0.0 %)`, `2^k` bit-identical `452/452`, Hausdorff max/s median `0.827`, faces/target median `0.915`, irregular/v median `0.146`, UV fold-over pre-round `0/850` (failures: `0/398`, ex `[]`)
- **preview(0:120)** (N=120): Status==Success `62/120 (51.7 %)`, strict `oracle_ok` `0/120 (0.0 %)`, `2^k` bit-identical `62/62`, Hausdorff max/s median `0.75`, faces/target median `0.913`, irregular/v median `0.145`, UV fold-over pre-round `0/120` (failures: `0/58`, ex `[]`)
- **held-out(120:850)** (N=730): Status==Success `390/730 (53.4 %)`, strict `oracle_ok` `0/730 (0.0 %)`, `2^k` bit-identical `390/390`, Hausdorff max/s median `0.828`, faces/target median `0.916`, irregular/v median `0.146`, UV fold-over pre-round `0/730` (failures: `0/340`, ex `[]`)

Failure classes (ours):
- `Success_Failed_Strict_Oracle`: 452 (examples: ['1148449', '95180', '68370', '762604', '422369', '78736'])
- `NoFaces`: 398 (examples: ['57191', '102250', '130046', '111048', '548868', '66479'])

## tmesh

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 794 (93.4 %) | 3.8 | 1 | 0.299 | 86.5 | 13 | 1.95 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 230 (92.4 %) | 3.94 | 1 | 0.313 | 86.6 | 14.1 | 2.08 |
| 2-10k | 251 | 241 (96.0 %) | 3.19 | 1 | 0.28 | 87 | 13.7 | 1.09 |
| 40-100k | 150 | 139 (92.7 %) | 5.29 | 1 | 0.353 | 85 | 12.1 | 4.22 |
| <2k | 120 | 115 (95.8 %) | 2.6 | 1 | 0.234 | 86.8 | 11.2 | 0.709 |
| >100k | 80 | 69 (86.2 %) | 6.32 | 1 | 0.39 | 85.3 | 12.5 | 11.4 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 336 (92.1 %) | 3.53 | 1 | 0.295 | 85.9 | 12.5 | 2.08 |
| genus 1 | 177 | 172 (97.2 %) | 3.73 | 1 | 0.285 | 86.4 | 12.9 | 1.68 |
| genus 2-3 | 98 | 93 (94.9 %) | 3.65 | 1 | 0.291 | 86.8 | 13.8 | 1.79 |
| genus 4+ | 210 | 193 (91.9 %) | 4.39 | 1 | 0.327 | 87.2 | 14.5 | 2.08 |

### tmesh — strict oracle & held-out split

- **all** (N=850): Status==Success `794/850 (93.4 %)`, strict `oracle_ok` `794/850 (93.4 %)`, `2^k` bit-identical `794/794`, Hausdorff max/s median `0.421`, faces/target median `3.8`, irregular/v median `0.299`, UV fold-over pre-round `464/850` (failures: `47/56`, ex `['66479', '548860', '78295', '70921', '1172870', '384373', '1501548', '69701', '58009', '1504272']`)
- **preview(0:120)** (N=120): Status==Success `109/120 (90.8 %)`, strict `oracle_ok` `109/120 (90.8 %)`, `2^k` bit-identical `109/109`, Hausdorff max/s median `0.432`, faces/target median `3.7`, irregular/v median `0.299`, UV fold-over pre-round `66/120` (failures: `10/11`, ex `['384373', '69701', '1504272', '1458685', '1436278', '796150', '354371', '1483721', '109015', '472130']`)
- **held-out(120:850)** (N=730): Status==Success `685/730 (93.8 %)`, strict `oracle_ok` `685/730 (93.8 %)`, `2^k` bit-identical `685/685`, Hausdorff max/s median `0.417`, faces/target median `3.83`, irregular/v median `0.301`, UV fold-over pre-round `398/730` (failures: `37/45`, ex `['66479', '548860', '78295', '70921', '1172870', '1501548', '58009', '471998', '113420', '350277']`)

Failure classes (tmesh):
- `flipped_quads`: 56 (examples: ['66479', '548860', '511803', '78295', '70921', '1172870'])


## Canaries
```
CANARY genus-2 (tmesh): status=Success F=499 Q=1 man=True b=0 chi=-2 flips=0 degen=0 ok=True
CANARY 79241 (baseline): in=(C=1, chi=-2) status=NoFaces err=the input is closed but the extracted faces have the wrong topology (Euler characteristic 2 instead of -2, 578 faces); Result is those faces ok=True
CANARY 79241 (tmesh): status=Success F=2935 Q=1 man=True b=0 chi=-2 flips=0 degen=0 ok=True
```

# QuadRemesher against tmesh

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 452 (53.2 %) | 0.915 | 0.862 | 0.146 | 22 | 1.54 | 3.25 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 136 (54.6 %) | 0.923 | 0.86 | 0.145 | 22.1 | 1.54 | 3.15 |
| 2-10k | 251 | 119 (47.4 %) | 0.921 | 0.852 | 0.162 | 22.4 | 1.54 | 2.82 |
| 40-100k | 150 | 85 (56.7 %) | 0.919 | 0.856 | 0.156 | 22.3 | 1.55 | 4.31 |
| <2k | 120 | 66 (55.0 %) | 0.918 | 0.865 | 0.142 | 21.8 | 1.52 | 2.49 |
| >100k | 80 | 46 (57.5 %) | 0.895 | 0.89 | 0.116 | 18.9 | 1.48 | 7.77 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 273 (74.8 %) | 0.91 | 0.864 | 0.141 | 21.5 | 1.53 | 3.15 |
| genus 1 | 177 | 106 (59.9 %) | 0.933 | 0.868 | 0.145 | 22 | 1.54 | 3.13 |
| genus 2-3 | 98 | 44 (44.9 %) | 0.91 | 0.855 | 0.163 | 23.9 | 1.56 | 3.32 |
| genus 4+ | 210 | 29 (13.8 %) | 0.914 | 0.83 | 0.191 | 25.6 | 1.62 | 3.54 |

### ours — validity, quality (faces/target <= 1.5 & Hausdorff <= 0.5 s), and split

- **all** (N=850): Status==Success `452/850 (53.2 %)`, validity `oracle_ok` `0/850 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/850 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/850` (failures: `0/850`, ex `[]`)
- **tuning(0:50)** (N=50): Status==Success `24/50 (48.0 %)`, validity `oracle_ok` `0/50 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/50 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/50` (failures: `0/50`, ex `[]`)
- **preview(50:120)** (N=70): Status==Success `38/70 (54.3 %)`, validity `oracle_ok` `0/70 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/70 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/70` (failures: `0/70`, ex `[]`)
- **held-out(120:850)** (N=730): Status==Success `390/730 (53.4 %)`, validity `oracle_ok` `0/730 (0.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/730 (0.0 %)`, `2^k` bit-identical `0/0`, Hausdorff max/s median `-`, faces/target median `-`, irregular/v median `-`, UV fold-over pre-round `0/730` (failures: `0/730`, ex `[]`)

Failure classes (ours):
- `Success_Failed_Strict_Oracle`: 452 (examples: ['518093', '37881', '399564', '247674', '95180', '762592'])
- `NoFaces`: 398 (examples: ['57191', '94203', '269123', '111048', '49384', '83166'])

## tmesh

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 70 (8.2 %) | 2.57 | 1 | 0.458 | 72.5 | 6.02 | 3.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 19 (7.6 %) | 2.76 | 1 | 0.501 | 72 | 6.3 | 3.61 |
| 2-10k | 251 | 23 (9.2 %) | 2.31 | 1 | 0.433 | 73.7 | 6.58 | 2.34 |
| 40-100k | 150 | 11 (7.3 %) | 3.32 | 1 | 0.588 | 67 | 5.51 | 7.63 |
| <2k | 120 | 14 (11.7 %) | 1.98 | 1 | 0.359 | 74.2 | 5.74 | 1.9 |
| >100k | 80 | 3 (3.8 %) | 2.98 | 1 | 0.579 | 58.2 | 5.54 | 16.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 44 (12.1 %) | 2.6 | 1 | 0.502 | 71.3 | 5.73 | 3.41 |
| genus 1 | 177 | 16 (9.0 %) | 2.25 | 1 | 0.39 | 74.2 | 5.71 | 3 |
| genus 2-3 | 98 | 4 (4.1 %) | 2.25 | 1 | 0.445 | 74 | 6.02 | 2.78 |
| genus 4+ | 210 | 6 (2.9 %) | 3.2 | 1 | 0.516 | 78.1 | 7.93 | 3.62 |

### tmesh — validity, quality (faces/target <= 1.5 & Hausdorff <= 0.5 s), and split

- **all** (N=850): Status==Success `70/850 (8.2 %)`, validity `oracle_ok` `28/850 (3.3 %)`, quality (`f/t<=1.5 & H<=0.5s`) `1/850 (0.1 %)`, `2^k` bit-identical `28/28`, Hausdorff max/s median `0.315`, faces/target median `2.61`, irregular/v median `0.414`, UV fold-over pre-round `521/850` (failures: `515/822`, ex `['269123', '37881', '399564', '247674', '95180', '762592', '45612', '99265', '366361', '762604']`)
- **tuning(0:50)** (N=50): Status==Success `4/50 (8.0 %)`, validity `oracle_ok` `2/50 (4.0 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/50 (0.0 %)`, `2^k` bit-identical `2/2`, Hausdorff max/s median `0.559`, faces/target median `2`, irregular/v median `0.396`, UV fold-over pre-round `32/50` (failures: `32/48`, ex `['269123', '1504272', '77463', '1411169', '1458700', '75269', '399566', '1436278', '1681124', '81291']`)
- **preview(50:120)** (N=70): Status==Success `3/70 (4.3 %)`, validity `oracle_ok` `1/70 (1.4 %)`, quality (`f/t<=1.5 & H<=0.5s`) `0/70 (0.0 %)`, `2^k` bit-identical `1/1`, Hausdorff max/s median `0.67`, faces/target median `3.32`, irregular/v median `0.619`, UV fold-over pre-round `46/70` (failures: `46/69`, ex `['37881', '399564', '247674', '95180', '762592', '472148', '77949', '91392', '123958', '1036315']`)
- **held-out(120:850)** (N=730): Status==Success `63/730 (8.6 %)`, validity `oracle_ok` `25/730 (3.4 %)`, quality (`f/t<=1.5 & H<=0.5s`) `1/730 (0.1 %)`, `2^k` bit-identical `25/25`, Hausdorff max/s median `0.299`, faces/target median `2.62`, irregular/v median `0.411`, UV fold-over pre-round `443/730` (failures: `437/705`, ex `['45612', '99265', '366361', '762604', '601644', '1146169', '314002', '59079', '94492', '98660']`)

Failure classes (tmesh):
- `flipped_quads`: 805 (examples: ['57191', '94203', '518093', '269123', '111048', '37881'])
- `Success_Failed_Strict_Oracle`: 16 (examples: ['117647', '134543', '314439', '69696', '73160', '593383'])
- `open`: 1 (examples: ['267659'])


## Canaries
````
CANARY genus-2 (tmesh): status=Success used=True F=443 Q=1 man=True b=0 triClosed=True finite=True chi=-2 topoOk=True diagFlips=0 normFlips=0 nonConvex=13 evalDegen=0 H=0.0100 ok=True
CANARY 79241 (baseline): in=(C=1, chi=-2) status=NoFaces err=the input is closed but the extracted faces have the wrong topology (Euler characteristic 2 instead of -2, 578 faces); Result is those faces ok=True
CANARY 79241 (tmesh): status=NoFaces used=False F= Q= man= b= triClosed=False finite=False chi= topoOk=False diagFlips=0 normFlips=0 nonConvex=0 evalDegen=0 H=NaN ok=True
````

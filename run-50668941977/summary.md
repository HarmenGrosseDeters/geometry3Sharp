# QuadRemesher against tmesh

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## tmesh

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 70 (8.2 %) | 2.57 | 1 | 0.458 | 72.5 | 6.02 | 3.33 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 19 (7.6 %) | 2.76 | 1 | 0.501 | 72 | 6.3 | 3.58 |
| 2-10k | 251 | 23 (9.2 %) | 2.31 | 1 | 0.433 | 73.7 | 6.58 | 2.47 |
| 40-100k | 150 | 11 (7.3 %) | 3.32 | 1 | 0.588 | 67 | 5.51 | 7.85 |
| <2k | 120 | 14 (11.7 %) | 1.98 | 1 | 0.359 | 74.2 | 5.74 | 1.91 |
| >100k | 80 | 3 (3.8 %) | 2.98 | 1 | 0.579 | 58.2 | 5.54 | 19 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 44 (12.1 %) | 2.6 | 1 | 0.502 | 71.3 | 5.73 | 3.41 |
| genus 1 | 177 | 16 (9.0 %) | 2.25 | 1 | 0.39 | 74.2 | 5.71 | 3.11 |
| genus 2-3 | 98 | 4 (4.1 %) | 2.25 | 1 | 0.445 | 74 | 6.02 | 2.91 |
| genus 4+ | 210 | 6 (2.9 %) | 3.2 | 1 | 0.516 | 78.1 | 7.93 | 3.71 |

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

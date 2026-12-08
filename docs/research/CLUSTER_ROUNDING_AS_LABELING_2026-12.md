# Rounding a defect cluster as a discrete labelling problem: literature from protein side-chain packing (B2, 2026-12-08)

Research only, no code. Question (user, 2026-12-08): can methods from other fields help the rounding repair
(`MeshRoundingRepair`)? This note covers the closest match: protein side-chain packing.

## 1. The analogy

| side-chain packing | rounding a defect cluster |
|---|---|
| a residue's side chain | a vertex of the cluster |
| rotamers: a few discrete conformations per residue | candidate positions per vertex: the current one plus the 26 x 8 of `position_search` (SAFE_ROUNDING.md section 9), within the drift left |
| energy: a sum of single and pairwise terms, a clash is a large pairwise term | the defects M: degenerate triangles (a term over 3 vertices), intersecting triangle pairs (a term over up to 6 vertices) and contacts |
| global minimum energy conformation | an assignment with fewer defects, ideally M = 0 within the drift bound |

Today the repair chooses greedily:
- **Moves of one vertex:** the passes and `position_search`.
- **The joint stage:** pairs of vertices, with levels (section 9.1).

The packing methods choose all the positions of a cluster together, on the sparse interaction graph.

## 2. What the literature has

- **Dead-end elimination (DEE):** discards a rotamer that can never be part of an optimum. The Goldstein and split criteria
  are the standard ones. In FASPR, Goldstein DEE and split DEE remove about 76 % and 4 % of the rotamers, and tree
  decomposition removes another 9 % ([FASPR, Bioinformatics 2020](https://pmc.ncbi.nlm.nih.gov/articles/PMC7320614/)).
  The criteria need an energy that decomposes into single and pair terms.
- **Tree decomposition:** exact, in O(N · r^(tw+1)) for N residues, r rotamers per residue and tw the treewidth of the
  interaction graph. Monomers have tw < 20, and the method was up to 90x faster than SCWRL 3.0
  ([Xu, RECOMB 2005](https://home.ttic.edu/~jinbo/ps/SideChain-RECOMB.pdf); [Xu, Berger, JACM](https://home.ttic.edu/~jinbo/SelectedPubs/TreePack.pdf)).
  Large treewidth (complexes) is handled by dual decomposition into subgraphs of small treewidth
  ([iTreePack](https://arxiv.org/pdf/1504.05467)).
- **Integer and linear programming:** an exact ILP; the LP relaxation is often already integral on native backbones
  ([Kingsford, Chazelle, Singh, Bioinformatics 21(7), 2005](https://www.cs.princeton.edu/~mona/Bioinformatics_SCP.pdf)).
  There is also a semidefinite relaxation with rounding schemes
  ([ResearchGate](https://www.researchgate.net/publication/221351293_The_Side-Chain_Positioning_Problem_A_Semidefinite_Programming_Formulation_With_New_Rounding_Schemes)).
  An exact branch-and-bound for placement in protein design: [arXiv 1103.1503](https://arxiv.org/pdf/1103.1503).
- **MRF labelling (vision):** alpha-expansion and graph cuts for multi-label energies. They need pairwise (and
  submodular-like) terms, and they are not intersection-aware.
- **Continuous alternative:** [PaMO](https://arxiv.org/pdf/2509.05595) (2025) moves vertices with a barrier and
  collision-safe steps. Every step stays intersection-free, but the coordinates are not on a double grid.
- **No paper found** that rounds a mesh by discrete joint labelling under an intersection constraint.

## 3. What transfers, and what does not

- **Higher-order terms.** Our terms are not pairwise. A degenerate triangle depends on 3 vertices, and an intersecting
  pair of triangles on up to 6. So graph cuts and the classic DEE criteria do not apply as they are.
  - Tree decomposition does: on the primal graph (two vertices joined if they share a term), a bag holds every term's
    vertices.
  - ILP does too: a binary variable per (vertex, candidate) and one indicator per term instance, which is large for the
    6-vertex terms.
- **Exact evaluation stays.** Every term is an exact predicate on double positions, as in `improves`, so the result
  stays exact and deterministic. The search order must be fixed, with no parallel reduction.
- **Size.** A cluster that the joint stage leaves has about 5-15 vertices (k36 cluster: 13 degenerate triangles; the
  handle neck of section 9.1.2: 5 vertices within 2.4e-9).
  - With all 209 candidates per vertex, even a treewidth of 3 gives 209^4, about 1.9e9 assignments per bag: too many.
  - With pruning to about 8 candidates per vertex (DEE-like: drop the positions that create a defect with the fixed
    neighbourhood whatever the others do), 8^4 = 4096 per bag.
- **What it can decide:**
  - **A repair the pairs cannot find:** a joint move of 3 to 5 vertices.
  - **A certificate:** no assignment from the candidate set within the bound repairs the cluster. This would make
    the documented limits (section 9.1.2) checkable per case instead of measured.
- **What it cannot change:** the handle neck (9.1.2) needs a change of topology, or a motion that crosses the walls. No
  assignment of positions changes the topology, so there the solver could at most certify the limit.

## 4. Assessment

**Decision point: open, to be decided after the measurement** (coordinator 2026-12-08). No prototype for now. Whether one pays
off depends on two numbers:
- how many clusters remain after O3b;
- stage 1 of the Valque-Lazard comparison (the self-intersecting Thingi10K models, SafeRounding off against on, owner
  approved 2026-12-08).

- **Fit:** good as a replacement for or extension of the joint stage on small clusters. It is not a new rounding
  scheme.
- **Expected gain:** the clusters left after the joint stage, which are few on the measured sets. Their count, not
  time, is the measure.
- **Size of a prototype:** a test-only solver for clusters of at most 8 vertices with at most 8 candidates each:
  - a tree decomposition by a greedy elimination order, or plain branch and bound with exact pruning;
  - run on the cases the joint stage leaves (k36, the `BooleanInputOrder` search states).

  The answer it gives: how many of them it repairs within the bound, and how many it certifies as impossible from that
  candidate set.
- **Licences:**
  - papers only;
  - Rosetta's code has a restrictive licence;
  - TreePack and FASPR code were not read;
  - the AMPL models of Kingsford et al. are a formulation, not needed.

Sources: [FASPR](https://pmc.ncbi.nlm.nih.gov/articles/PMC7320614/), [Zhang group FASPR paper](https://zhanggroup.org/papers/2020_16.pdf),
[Xu RECOMB 2005](https://home.ttic.edu/~jinbo/ps/SideChain-RECOMB.pdf), [Xu TreePack](https://home.ttic.edu/~jinbo/SelectedPubs/TreePack.pdf),
[iTreePack](https://arxiv.org/pdf/1504.05467), [Kingsford et al. 2005](https://www.cs.princeton.edu/~mona/Bioinformatics_SCP.pdf),
[exact placement, arXiv 1103.1503](https://arxiv.org/pdf/1103.1503), [PaMO](https://arxiv.org/pdf/2509.05595),
[multi-label MRF via s-t cuts](https://arxiv.org/pdf/0907.0204).

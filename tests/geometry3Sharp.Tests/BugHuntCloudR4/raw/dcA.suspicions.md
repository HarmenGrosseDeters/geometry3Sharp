# Suspicions (dcA, DualContouring*.cs), from reading; no test was run

Files: mesh_generators/DualContouring*.cs. Status after the second hand trace is in brackets.

**A. Qef.cs:147, solve_restricted, eigenvector of the 2x2 block has its components swapped.** [holds]
For [[a,bb],[bb,c2]] and eigenvalue l1, row 1 gives (a-l1)x + bb y = 0, so the vector is (bb, l1-a). The code has (l1-a, bb).
Check: a=2, c2=1, bb=1, l1=2.618: code (0.618, 1); A e = (2.236, 1.618), not l1 e = (1.618, 2.618). Only right for a = c2 or bb = 0.
Used whenever the free QEF minimum is outside the cell and one coordinate is fixed (six of the 26 candidates).
Input: cell [0,1]^3, planes x=0.4; x+y=1; 0.5x+z=1.4 (points (.4,.5,.5), (.5,.5,.5), (1,.5,.9)). Expected (0.47, 0.53, 0.99), error 0.0294
(hand: z=0.99 fixed, then stationary in x, y). Code: (0.3347, 0.99, 0.99), error 0.1041. Callers: place_vertices (every contour), AdaptiveDualContouring.evaluate.

**B. DualContouring.cs:1535-1548, face_edge_crossing never finds a crossing when F == 1.** [holds]
Crossings of an unrefined grid are stored with Coarse = true (Crossings.cs:110-112, cell_edges), edge_key has the coarse bit. The coarse lookup is
guarded by F > 1, the loop looks up Coarse = false. So the in-face QEF point is never tried on an unrefined grid.
Input: solid with two box voids (half 0.6 cells) at diagonal nodes of one face. Expected face vertices on the creases (0.4,0.4), (0.6,0.6), Clamped 0.
Code: the midpoint fallback (0.2,0.2), (0.8,0.8), Clamped 2.

**C. DualContouring.cs:415, Generate keeps the crossings of an earlier run.** [holds]
Only SetRefinement sets crossings = null. A second Generate on one object with another CellSize / Bounds / IsoValue / Implicit / candidate cells takes
the old edges (and old h, origin, node values). Not on the simplified path (it uses a fresh object).
Input: sphere, Simplify = false, CellSize 0.25 then 0.125. Expected the finer mesh, code: the coarse mesh again.

**D. Crossings.cs:528-540, hiddenResults is never cleared.** [holds]
The key is (node index, axis), so another CellSize, Bounds or HiddenGapF gets the old answers and the old end points.
Input: one cell, all nodes inside, HiddenGapF = true, CellSize 1 then 2. Expected 12 hidden edges of length 2, code: length 1.

**E. DualContouring.cs:912-915 (node_key), no check of the range [-2^20, 2^20).** [holds]
At x >= 2^20, bit 21 of x is or'ed into the lowest bit of y: the nodes (x,0,z) and (x,1,z) get one key. Reached by sparse mode with Bounds.Min 0,
CellSize 1 and world coordinates above 1048576. Expected a closed ball, code: about half the crossings are lost, an open mesh, no error.

**F. DualContouring.cs:838-844, the volume safety net turns over an open contour.** [holds as code; the contract is arguable]
Plane z = 0.3 in the box [0,1]^3, inside below: (p - centre).n = -0.2, volume < 0, all triangles turned to -z. At z = 0.7 they are right.

**G. DualContouring.cs:378-400, simplified run copies counters of the uniform contour.** [holds, small]
CoveredTriangles is larger than the mesh; CheckedTriangles is 0 although the check is on.

**H. DualContouring.cs:417, a cancelled uniform Generate leaves the previous Mesh.** [holds as code; contract weak]
The default path sets Mesh = null. Callers in the library read null as cancelled.

Own small Python scripts (not the library) checked the hand values: A (exact optimum by brute force on a 99^3 grid: 0.0294 at (0.47, 0.53, 0.99); the
code's formula: 0.1041), E (sign-changing edges found with the colliding keys: 66 instead of 192), C (270 / 1110 sign-changing edges at 0.25 / 0.125).

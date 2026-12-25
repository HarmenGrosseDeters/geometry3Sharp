# Suspicions (written while reading, before any test)

S1 Qef.cs:147 `e1 = (l1 - a, bb)`: not an eigenvector of [[a,bb],[bb,c2]] unless a == c2 (it is (l1 - c2, bb)). The minimum on a cell face is wrong.
   Promise Qef.cs:61-65 "minimize the QEF over the cell instead". Input: solve_qef with a crease outside the cell. Expected: brute force minimum. Callers: every
   cell vertex of Generate, AdaptiveDualContouring.evaluate. Severe (silent loss of sharpness).
S2 DualContouring.cs:415 `if (crossings == null) FindCrossings()`: after a uniform Generate (Simplify=false, HermiteF, ...) the crossings stay, a second Generate with another
   IsoValue / CellSize / Bounds / Implicit uses the old ones. Sphere R 1, then IsoValue 0.3: expected volume 4/3 pi 1.3^3 = 9.20. Returned as success. Severe.
S3 DualContouring.cs:1541 `len == F && F > 1`: without refinement F = 1 and every edge has Coarse = true, so the in-face QEF never finds its crossings: every face
   vertex of a uniform grid is "clamped" (doc :1441-1452, DC_INTERSECTION_FREE.md:278). Medium.
S4 DualContouring.cs:841 safety net: a cavity (field > iso around a ball, InsideIsLess=false) is turned inside out. "inside is where the field is greater than IsoValue". Medium.
S5 DualContouring.cs:909 / Crossings.cs:528 hiddenResults never cleared: keyed by node index, so another CellSize / Bounds / HiddenGapF returns the results (and end points) of the old grid. Medium.
S6 DualContouring.cs:913 node_key wraps above index 2^20: nodes with y even / odd share a key; no refusal. Sparse, Bounds.Min 0, object at x = 600000 with cell 0.5. Severe but rare.
S7 DualContouring.cs:311 a cancelled FindCrossings has already replaced origin / h / grid values but keeps the old crossings; the next Generate combines both. Medium.
S8 DualContouring.cs:279 dense mode after SetRefinement: F stays, h = CellSize / F on a grid sampled at CellSize. Low.
S9 DualContouring.cs:417 a cancelled uniform Generate keeps the Mesh of the run before (with Simplify it is null). Low.
S10 SelfIntersections.cs:262 SelfIntersectionsLeft is the count before the last move when the rounds run out. Low.
S11 DualContouring.cs:342 PhaseMilliseconds adds up over Generates (with Simplify it does not). Low.

Second check: all of S1-S9 held in the hand trace (S1 also in a Python port of the formula). S10, S11 moved to "Contract unclear" in report.md.
Numbers there: S1=S1, S2=S2, S3=S3, S4 cavity=S7, S5=S5, S6 keys=S4, S7 cancel=S6, S8=S8, S9=S9.

using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Normals of an unoriented point cloud (docs/design/POINT_CLOUD_RECONSTRUCTION.md, step B): the normal axis of every
    /// point from a PCA of its nearest neighbours (the tangent plane of Hoppe et al. 1992), and the sign from an alpha wrap
    /// of the cloud: of the two probe points p + d n and p - d n the one outside the wrap is on the outer side, and a point
    /// whose probes do not tell them apart (both outside: a thin wall or an open sheet; both inside: a point buried
    /// in the wrap) is reported, not guessed. The wrap is closed and free of self-intersections (MeshAlphaWrap), so the
    /// inside test is exact (the parity of the crossings of a ray).
    ///
    /// Alpha is chosen from the cloud when it is not given: the larger of SpacingFactor (2.5) times the estimated sampling
    /// spacing and NoiseFactor (6.5) times the estimated noise, which is about 4 noise sigmas (measured on procedural torus samplings: orientation was right
    /// for 97-100 % of the points above this, 56-93 % below). A given Alpha below that condition is not changed; the result
    /// says so (Status AlphaBelowCondition, AlphaConditionMet). Spacing is the median distance to the 6th nearest neighbour
    /// divided by sqrt(6/pi) (the value for a uniform sampling of a surface); NoiseSigma is the square root of the median of
    /// the smallest eigenvalues of the neighbourhood covariances (sum of squares about the fitted plane over k - 3), so it also
    /// contains the curvature and the sampling gaps. It underestimates the true noise: about 0.6 of it on a noisy sphere (sigma 0.02-0.05,
    /// k = 16), because the fitted plane absorbs part of the noise; NoiseFactor makes up for that.
    ///
    /// A hole or a gap in the sampling larger than Alpha lets the wrap into the solid, so that both probes of every point are
    /// outside. If Alpha was chosen by the class and fewer than MinConfidentFraction of the points are confident, the wrap is
    /// redone with a larger Alpha (EscalationFactor, up to MaxEscalations times): orientation needs no detail. Measured on the
    /// torus samplings: without it 0 % confident (and 91-94 % right by the nearest wrap point alone) with a removed patch or a
    /// 10:1 density ratio, with it 99-100 % confident and right.
    ///
    /// Exact duplicates are merged before everything else (repeated scanner samples); their normals are those of the point they
    /// repeat. The neighbourhoods are found in a frame scaled by a power of two to extent 1, so coordinates of any
    /// finite magnitude work for the axes (the wrap itself has its own supported range, see MeshAlphaWrap); a finite cloud
    /// whose extent overflows, or is below 2.3e-308, is InvalidInput. The neighbours come from a k-d tree: exact, O(n log n),
    /// not sensitive to clusters or outliers.
    ///
    /// A wrap that reaches MaxSteinerPoints (WrapStatus PointLimitReached) is used only if it is closed, valid, without bowtie vertices and without
    /// self-intersections; otherwise a coarser Alpha is tried (Alpha chosen by the class, up to MaxEscalations times), and then the status is WrapFailed. DegenerateCount tells how many
    /// points have a zero normal also when the run is a Success.
    ///
    /// Scanner positions (ScannerPositions, optional): a scanner sees each point it measures, so each axis is turned toward the
    /// position that measured its point; the probes do not decide. This also orients walls thinner than the probes can tell apart.
    /// A point is blocked if other points lie along its line of sight (within Spacing / 3, from 1.5 Spacing and at least
    /// 4 NoiseSigma off the point up to the scanner); it is not confident, as is a point seen at a grazing angle. With more than
    /// MaxBlockedFraction of the points blocked the positions contradict the points (ScannerContradicts). The check cannot see
    /// positions that look at an open sheet from the wrong side. No alpha escalation; the wrap is still built.
    /// Positions inside the solid (never set, so zero; another unit) block nothing and would turn normals inward. They are
    /// refused where the probes are sure of the opposite (CheckScannerAgainstProbes, on by default; turn it off for a cavity
    /// scanned from inside). Zero positions are otherwise taken as given. Views at a small angle to a face also block lines of
    /// sight and can be refused. As without positions, a wall of less than about 2 Spacing can come out with wrong signs.
    ///
    /// Two checks take back the confidence of points whose probes can agree on the wrong side (#3428); neither changes a sign.
    /// A point farther than 0.9 Alpha from the wrap (with a larger Offset, the excess over the default is added) was not reached by
    /// it, eg beside a narrow gap. A point whose outward ray leaves the wrap next to other samples, farther out than the noise,
    /// would leave the solid through its own thin wall, eg the inner side of a hollow body.
    ///
    /// How far a Success can be trusted, if both sides of a wall are sampled about equally densely (with ten times fewer points on
    /// one side even a thick wall can come out inside-out): walls of at least 2.5 Spacing (measured on 840 generated clouds: no Success with more
    /// than 5 % wrong signs). A wall of 1 to 2.5 Spacing is about as thin as the points are apart, is not told apart from
    /// noise, and can end as Success with about half of its signs wrong. Spacing alone does not show this: the thickness of
    /// the thinnest wall has to be known from the object. Thin walls above the limit are mostly refused, not oriented.
    ///
    /// A Success also needs the confident points to stand for at least 75 % of the area, each point counted with the square of the
    /// distance to its 6th neighbour (at most 16 times the median's): a sparsely sampled part holds few points but much area
    /// (AmbiguousOrientation, #3465).
    ///
    /// A wall with very few points on one side is often refused too: if the points the wrap only bubbles around form a surface of
    /// their own that lies outward of most of the confident ones (#3529). Not detected, among others: a wall thinner than the point spacing of its sparse side; the dense side can then come out inverted
    /// with Success.
    ///
    /// Limits: a surface that is not the boundary of a solid has no outside (an open sheet, a wall thinner than about
    /// 2 * (Alpha + Offset) * ProbeFactor); its points are reported as not confident. Holes larger than Alpha that the wrap enters
    /// make the points near them not confident. Normals of points whose neighbourhood is degenerate (coincident or collinear
    /// points) are zero.
    ///
    /// Invariance: the result is the same, scaled and rotated, for a similarity of the input (bit for bit for a power of two
    /// scale). With Orient false the sign is arbitrary (the largest component is positive), which depends on the rotation.
    /// Parallel and serial runs give the same result. Compute() can be called again.
    /// </summary>
    public class PointCloudNormals
    {
        public enum NormalsStatus
        {
            /// <summary> axes oriented, the alpha condition met, at least MinConfidentFraction of the points confident (or Orient false) </summary>
            Success = 0,
            /// <summary> a point is not finite, or Points is null </summary>
            InvalidInput = 1,
            /// <summary> fewer than Neighbors + 1 points </summary>
            TooFewPoints = 2,
            /// <summary> the wrap did not succeed (see WrapStatus); the axes are set, the signs are not reliable </summary>
            WrapFailed = 3,
            /// <summary> a given Alpha is below the condition (SpacingFactor * Spacing, NoiseFactor * NoiseSigma): the signs are a heuristic with a lower success rate </summary>
            AlphaBelowCondition = 4,
            /// <summary> fewer than MinConfidentFraction of the points have probes that tell the sides apart (an open sheet, thin walls, holes) </summary>
            AmbiguousOrientation = 5,
            /// <summary> fewer than MinConfidentFraction of the points have a normal axis (collinear or coincident neighbourhoods, eg a line, or a few points repeated); the axes that exist are set </summary>
            DegenerateInput = 6,
            /// <summary> more than MaxBlockedFraction of the points have other points between them and their scanner position (ScannerPositions) </summary>
            ScannerContradicts = 7
        }

        /// <summary> the input points (not changed) </summary>
        public IList<Vector3d> Points;

        /// <summary>
        /// optional, null by default: ScannerPositions[i] is where the scanner stood (or was on its path) when it measured
        /// Points[i], in the units and frame of the points. A scanner far away in a known direction is a position far along it.
        /// </summary>
        public IList<Vector3d> ScannerPositions;
        /// <summary> with ScannerPositions: the largest share of points whose line of sight other points block </summary>
        public double MaxBlockedFraction = 0.04;
        /// <summary> with ScannerPositions: number of points (duplicates counted) whose line of sight is blocked </summary>
        public int BlockedCount;
        /// <summary>
        /// with ScannerPositions: also refuse (ScannerContradicts) positions that turn more than 3 % of the points against what the
        /// probes against the wrap say where they are sure, eg positions inside the solid (never set, another unit), from where no
        /// line of sight is blocked. Set false for a cloud scanned from inside a cavity, eg a room, where the scanner is right and
        /// the probes are not
        /// </summary>
        public bool CheckScannerAgainstProbes = true;

        /// <summary> number of neighbours of the PCA, including the point itself; clamped to [8, 256] (default 16) </summary>
        public int Neighbors = 16;
        /// <summary> orient the axes with the wrap (default); false: axes only, no wrap </summary>
        public bool Orient = true;
        /// <summary> the ball radius of the wrap; not positive: chosen from the cloud (see the class comment) </summary>
        public double Alpha = 0;
        /// <summary> the wrap's offset; not positive: Alpha / OffsetDivisor </summary>
        public double Offset = 0;
        public double OffsetDivisor = 30;
        public double SpacingFactor = 2.5;
        /// <summary> NoiseSigma is about 0.6 of the true noise (measured on a noisy sphere, sigma 0.02-0.05, k = 16): 6.5 times it is about 4 sigma </summary>
        public double NoiseFactor = 6.5;
        /// <summary> probe distance in units of (Alpha + Offset); the outer probe must lie beyond the wrap, the inner one inside the solid </summary>
        public double ProbeFactor = 1.5;
        /// <summary> Success needs at least this fraction of confident points </summary>
        public double MinConfidentFraction = 0.9;
        /// <summary>
        /// Alpha chosen by the class (Alpha not positive): if fewer than MinConfidentFraction of the points are confident (a
        /// hole or a gap in the sampling larger than Alpha lets the wrap into the solid, so that both probes are outside),
        /// the wrap is redone with Alpha times EscalationFactor, at most this many times. Orientation needs no detail, so a
        /// coarser wrap is fine. 0 = never. A given Alpha is never changed.
        /// </summary>
        public int MaxEscalations = 3;
        /// <summary> stop refining the wrap after this many Steiner points (MeshAlphaWrap.MaxSteinerPoints); a wrap that reaches it is used if it is clean (WrapStatus PointLimitReached tells) </summary>
        public int MaxSteinerPoints = 2000000;
        public double EscalationFactor = 1.6;
        public bool Parallel = true;

        // results
        public NormalsStatus Status;
        /// <summary> unit normals, or zero for a point with a degenerate neighbourhood; set also if Status is not Success, except for InvalidInput and TooFewPoints (null) </summary>
        public Vector3d[] Normals;
        /// <summary> the sign of Normals[i] is certain by the probes (false: ambiguous or degenerate) </summary>
        public bool[] Confident;
        public int ConfidentCount;
        /// <summary> number of points (duplicates counted) that have a normal axis (the neighbourhood is not collinear or coincident) </summary>
        public int AxisCount;
        /// <summary>
        /// the area that each input point stands for, in the units of the input: pi * d^2 / (j + 1), d the distance to its j-th
        /// nearest neighbour (j = 8, or the largest the neighbour count allows); the area weight of the fast winding number of
        /// an oriented point cloud. Set together with Normals (also for the failure statuses that set them); null otherwise.
        /// </summary>
        public double[] PointArea;
        /// <summary> number of points (duplicates counted) without a normal axis, whose normal is zero; also set if Status is Success (a few degenerate neighbourhoods do not fail the run) </summary>
        public int DegenerateCount { get { return Normals == null ? 0 : Normals.Length - AxisCount; } }
        public double ConfidentFraction { get { return Points == null || Points.Count == 0 ? 0 : (double)ConfidentCount / Points.Count; } }
        /// <summary>
        /// A warning that a Success may have wrong signs (#3529): a part of the points forms a second surface inside the wrap,
        /// or at one small distance off a denser one, or neighbours on one surface point in opposite directions (#3428). Check the normals if you know that the object has a hollow or a thin wall.
        /// It changes neither Status nor Normals, and is set only for a Success with Orient true and without ScannerPositions (a
        /// scanner orients both sheets of a wall).
        ///
        /// On generated clouds it marked 67 of 80 wrong Success results of hollow bodies with one sparsely sampled side, so 13
        /// of 80 stay wrong and unmarked, and all 83 with an equally sampled wall of about one Spacing or less and almost no noise. A wall with one sparsely sampled side and far
        /// thinner than the spacing can stay wrong and unmarked. It marked 2 of 678 results whose
        /// normals were all right, and 24 in which only the 2 % of the points on an inner side were wrong. A noisy surface can be
        /// marked too. With noise of 0.2 to 0.5 Spacing per coordinate the opposite neighbours marked 262 of 266 wrong results of
        /// thin shells and slabs from about 1.2 Spacing and 7 of 484 right results; noisy walls of about one Spacing or less come
        /// out inside-out evenly and stay unmarked. These numbers are for points spread at random. With evenly spaced or
        /// voxel-filtered points the opposite neighbours find only about one wrong result in five, and on clouds of scan lines
        /// they also mark about a quarter of the right results. false does not mean that the normals are right.
        /// </summary>
        public bool SecondSheetSuspected;
        /// <summary> estimated sampling spacing and noise (upper bound), see the class comment </summary>
        public double Spacing, NoiseSigma;
        /// <summary> Alpha and Offset used, whether Alpha meets the condition </summary>
        public double UsedAlpha, UsedOffset;
        public bool AlphaConditionMet;
        /// <summary> how often Alpha was enlarged (MaxEscalations) </summary>
        public int Escalations;
        /// <summary> the wrap of the points (Orient true), for further use; null otherwise </summary>
        public DMesh3 Wrap;
        public MeshAlphaWrap.WrapStatus WrapStatus;
        public string Error = "";

        public PointCloudNormals(IList<Vector3d> points)
        {
            Points = points;
        }

        public bool Compute()
        {
            Normals = null; Confident = null; Wrap = null; ConfidentCount = 0; AxisCount = 0; PointArea = null; Error = "";
            BlockedCount = 0; int againstProbes = 0; SecondSheetSuspected = false;
            Spacing = NoiseSigma = UsedAlpha = UsedOffset = 0; AlphaConditionMet = false; Escalations = 0;
            WrapStatus = MeshAlphaWrap.WrapStatus.Success;
            if (Points == null) { Status = NormalsStatus.InvalidInput; Error = "Points is null"; return false; }
            if (double.IsNaN(Alpha) || double.IsInfinity(Alpha) || double.IsNaN(Offset) || double.IsInfinity(Offset)) {
                Status = NormalsStatus.InvalidInput; Error = "Alpha or Offset is not finite"; return false;
            }
            int n = Points.Count;
            int k = Math.Min(256, Math.Max(8, Neighbors));
            for (int i = 0; i < n; ++i) {
                Vector3d p = Points[i];
                if (double.IsNaN(p.x + p.y + p.z) || double.IsInfinity(p.x) || double.IsInfinity(p.y) || double.IsInfinity(p.z)) {
                    Status = NormalsStatus.InvalidInput; Error = "point " + i + " is not finite"; return false;
                }
            }

            IList<Vector3d> scanner = ScannerPositions;
            if (scanner != null) {
                if (scanner.Count != n) { Status = NormalsStatus.InvalidInput; Error = "ScannerPositions has " + scanner.Count + " entries, Points " + n; return false; }
                for (int i = 0; i < n; ++i)
                    if (!scanner[i].IsFinite || !(scanner[i] - Points[i]).IsFinite || scanner[i] == Points[i]) {
                        Status = NormalsStatus.InvalidInput; Error = "scanner position " + i + " is not finite or equals its point"; return false;
                    }
            }

            // merge exact duplicates: unique points U, map[i] = index in U
            int[] map = new int[n];
            Vector3d[] pts = UniquePoints(Points, map);
            int m = pts.Length;
            if (m <= k) { Status = NormalsStatus.TooFewPoints; Error = m + " different points, need " + (k + 1); return false; }

            // the frame of the neighbourhoods: centred, scaled by a power of two to an extent in [1, 2)
            double fromUnit;
            Vector3d[] unit;
            string frameError = UnitFrame(pts, out unit, out fromUnit);
            if (frameError != null) { Status = NormalsStatus.InvalidInput; Error = frameError; return false; }

            // neighbourhoods, PCA axes, spacing and noise
            PointTree tree = new PointTree(unit);
            Vector3d[] axes = new Vector3d[m];
            double[] d6 = new double[m], lambdaMin = new double[m], areaUnit = new double[m];
            bool[] degenerate = new bool[m];
            Action<int, Work> body = (i, work) => {
                tree.Nearest(i, k, work.Index, work.Dist2);
                d6[i] = Math.Sqrt(work.Dist2[Math.Min(SpacingNeighbour, k - 1)]);        // [0] is the point itself
                int jn = Math.Min(8, k - 1);
                areaUnit[i] = Math.PI * work.Dist2[jn] / (jn + 1);
                double lmin;
                axes[i] = PcaAxis(unit, work.Index, k, work.Solver, out lmin, out degenerate[i]);
                lambdaMin[i] = lmin;
            };
            if (Parallel)
                gParallel.ForRange(m, () => new Work(k), body);
            else {
                Work w = new Work(k);
                for (int i = 0; i < m; ++i) body(i, w);
            }
            List<double> d6Valid = new List<double>(), lambdaValid = new List<double>();
            int validUnique = 0;
            for (int i = 0; i < m; ++i) {
                if (degenerate[i]) { axes[i] = Vector3d.Zero; continue; }
                validUnique++;
                d6Valid.Add(d6[i]); lambdaValid.Add(lambdaMin[i]);
            }
            Normals = new Vector3d[n];
            Confident = new bool[n];
            double areaScale = fromUnit * fromUnit;
            PointArea = new double[n];
            for (int i = 0; i < n; ++i) PointArea[i] = areaUnit[map[i]] * areaScale;
            Action<Vector3d[]> expand = (u) => { for (int i = 0; i < n; ++i) Normals[i] = u[map[i]]; };
            for (int i = 0; i < n; ++i) if (!degenerate[map[i]]) AxisCount++;
            if (validUnique == 0 || (double)AxisCount / n < MinConfidentFraction) {
                Vector3d[] sign = new Vector3d[m];
                for (int i = 0; i < m; ++i) sign[i] = CanonicalSign(axes[i]);
                expand(sign);
                if (validUnique > 0) {
                    Spacing = SpacingFromNeighbourDistances(d6Valid.ToArray(), fromUnit);
                    NoiseSigma = Math.Sqrt(Math.Max(0, Median(lambdaValid.ToArray()))) * fromUnit;
                }
                Status = NormalsStatus.DegenerateInput;
                Error = AxisCount + " of " + n + " points have a normal axis";
                return false;
            }
            Spacing = SpacingFromNeighbourDistances(d6Valid.ToArray(), fromUnit);
            NoiseSigma = Math.Sqrt(Math.Max(0, Median(lambdaValid.ToArray()))) * fromUnit;
            double condition = Math.Max(SpacingFactor * Spacing, NoiseFactor * NoiseSigma);

            if (!Orient) {
                Vector3d[] sign = new Vector3d[m];
                for (int i = 0; i < m; ++i) sign[i] = CanonicalSign(axes[i]);
                expand(sign);
                UsedAlpha = Alpha;
                Status = NormalsStatus.Success;
                return true;
            }

            Vector3d[] oriented = new Vector3d[m];
            bool[] confident = new bool[m];
            // the direction from each different point to its scanner (of its first occurrence) and the distance, in the unit frame
            Vector3d[] toScanner = null;
            double[] range = null;
            if (scanner != null) {
                toScanner = new Vector3d[m];
                range = new double[m];
                for (int i = n - 1; i >= 0; --i) {
                    Vector3d d = scanner[i] - Points[i];
                    double largest = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                    Vector3d scaled = d / largest;        // (the length of d itself may overflow)
                    double length = scaled.Length;
                    toScanner[map[i]] = scaled / length;
                    range[map[i]] = length * (largest / fromUnit);
                }
            }
            UsedAlpha = Alpha > 0 ? Alpha : condition;
            for (int attempt = 0; ; ++attempt) {
                UsedOffset = Offset > 0 ? Offset : UsedAlpha / OffsetDivisor;
                AlphaConditionMet = UsedAlpha >= condition;
                MeshAlphaWrap wrap = new MeshAlphaWrap(pts) { Alpha = UsedAlpha, Offset = UsedOffset, MaxSteinerPoints = MaxSteinerPoints,
                    MaxThreads = Parallel ? 0 : 1 };
                bool ok = wrap.Compute();
                WrapStatus = wrap.Status;
                bool limited = wrap.Status == MeshAlphaWrap.WrapStatus.PointLimitReached;
                bool usable = (ok || limited) && wrap.Result != null && wrap.Result.IsClosed();
                string notClean = "";
                if (usable && limited) {
                    // a wrap that stopped early keeps its guarantees (class comment of MeshAlphaWrap), but the exact parity test of the
                    // probes needs a closed, manifold wrap without self-intersections: check it, it is the rare case
                    notClean = WrapProblemF(wrap.Result);
                    usable = notClean == "";
                    if (!usable && Alpha <= 0 && attempt < MaxEscalations) {
                        // a coarser wrap needs fewer Steiner points: try it before giving up
                        UsedAlpha *= EscalationFactor;
                        Escalations++;
                        continue;
                    }
                }
                if (!usable) {
                    Error = "alpha wrap: " + wrap.Status + " " + wrap.Error + (notClean == "" ? "" : " (not clean: " + notClean + ")");
                    Vector3d[] sign = new Vector3d[m];
                    for (int i = 0; i < m; ++i) sign[i] = CanonicalSign(axes[i]);
                    expand(sign);
                    Array.Clear(Confident, 0, n);
                    ConfidentCount = 0;
                    Wrap = null;             // (an earlier attempt of the escalation may have set it)
                    Status = NormalsStatus.WrapFailed;
                    return false;
                }
                Wrap = wrap.Result;
                Array.Copy(axes, oriented, m);
                Array.Clear(confident, 0, m);
                if (toScanner == null)
                    OrientWithWrap(pts, degenerate, oriented, confident, tree, unit, fromUnit);
                else {
                    bool[] blocked = OrientWithScanner(tree, unit, degenerate, toScanner, range,
                        SightRadiusInSpacings * Spacing / fromUnit,
                        Math.Max(SightStartInSpacings * Spacing, SightStartInNoiseSigma * NoiseSigma) / fromUnit, oriented, confident);
                    for (int i = 0; i < n; ++i) if (blocked[map[i]]) ++BlockedCount;
                    if (CheckScannerAgainstProbes) {
                        Vector3d[] probed = (Vector3d[])axes.Clone();
                        bool[] sure = new bool[m];
                        OrientWithWrap(pts, degenerate, probed, sure, tree, unit, fromUnit);
                        for (int i = 0; i < n; ++i)
                            if (sure[map[i]] && confident[map[i]] && probed[map[i]].Dot(oriented[map[i]]) < 0) ++againstProbes;
                    }
                }
                int count = 0;
                for (int i = 0; i < n; ++i) if (confident[map[i]]) ++count;
                ConfidentCount = count;
                if (toScanner != null || ConfidentFraction >= MinConfidentFraction || Alpha > 0 || attempt >= MaxEscalations)
                    break;
                UsedAlpha *= EscalationFactor;
                Escalations++;
            }
            expand(oriented);
            for (int i = 0; i < n; ++i) Confident[i] = confident[map[i]];

            if ((double)BlockedCount / n > MaxBlockedFraction) {
                Status = NormalsStatus.ScannerContradicts;
                Error = BlockedCount + " of " + n + " points have other points between them and their scanner position";
            }
            else if (againstProbes > MaxAgainstProbesFraction * n) {
                Status = NormalsStatus.ScannerContradicts;
                Error = againstProbes + " of " + n + " normals toward the scanner point into the solid that the points enclose";
            }
            else if (!AlphaConditionMet) Status = NormalsStatus.AlphaBelowCondition;
            else if (ConfidentFraction < MinConfidentFraction || toScanner == null
                && (ConfidentShareByArea(d6, map, tree, unit) < Math.Min(MinConfidentShareByArea, MinConfidentFraction)
                    || ConfidentShareBesideBubbles(d6, map, pts, unit) < Math.Min(MinConfidentShareByArea, MinConfidentFraction)))
                Status = NormalsStatus.AmbiguousOrientation;
            else {
                Status = NormalsStatus.Success;
                SecondSheetSuspected = toScanner == null
                    && (HasSheetInsideWrap(map, pts) || HasSheetOffNeighbours(map, unit, tree) || HasOpposedNeighbours(map, unit, tree));
            }
            return Status == NormalsStatus.Success;
        }

        // a sheet inside the wrap: many points lie more than a few offsets from it, most of them at about the same distance.
        // Points scattered at all depths do not; a noise tail just above the threshold can
        bool HasSheetInsideWrap(int[] map, Vector3d[] pts)
        {
            DMeshAABBTree3 wrapTree = new DMeshAABBTree3(Wrap, true);
            double[] distance = new double[pts.Length];
            for (int u = 0; u < pts.Length; ++u) {
                int t = wrapTree.FindNearestTriangle(pts[u]);
                if (t == DMesh3.InvalidID) continue;
                Triangle3d triangle = new Triangle3d();
                Wrap.GetTriVertices(t, ref triangle.V0, ref triangle.V1, ref triangle.V2);
                distance[u] = Math.Sqrt(new DistPoint3Triangle3(pts[u], triangle).GetSquared());
            }
            List<double> deep = new List<double>();
            for (int i = 0; i < map.Length; ++i)
                if (distance[map[i]] > DeepInOffsets * UsedOffset) deep.Add(distance[map[i]]);
            return deep.Count >= MinDeepPoints && ShareAtMedian(deep) >= DeepShareAtMedian;
        }

        // a sheet close beside another one: points lie off the plane of their neighbours by much more than the neighbours'
        // own thickness, most of them by about the same distance
        bool HasSheetOffNeighbours(int[] map, Vector3d[] unit, PointTree tree)
        {
            const int k = PlaneNeighbours;
            if (unit.Length <= k) return false;
            double[] offset = new double[unit.Length];
            Work work = new Work(k + 1);
            int[] others = new int[k];
            for (int u = 0; u < unit.Length; ++u) {
                offset[u] = -1;
                tree.Nearest(u, k + 1, work.Index, work.Dist2);
                Array.Copy(work.Index, 1, others, 0, k);
                Vector3d axis = PcaAxis(unit, others, k, work.Solver, out double lambdaMin, out bool degenerate);
                if (degenerate) continue;
                Vector3d mean = Vector3d.Zero;
                for (int j = 0; j < k; ++j) mean += unit[others[j]];
                double distance = Math.Abs((unit[u] - mean / k).Dot(axis));
                double thickness = Math.Sqrt(lambdaMin * (k - 3) / k);
                if (distance > OffPlaneInThickness * thickness && distance > OffPlaneInRadius * Math.Sqrt(work.Dist2[k])) offset[u] = distance;
            }
            List<double> off = new List<double>();
            for (int i = 0; i < map.Length; ++i)
                if (offset[map[i]] >= 0) off.Add(offset[map[i]]);
            return off.Count >= MinOffPlanePoints && ShareAtMedian(off) > OffPlaneShareAtMedian;
        }

        // signs mixed on one sheet (a thin wall in noise, which blurs the two sheets so that neither rule above sees them): a
        // confident point has, among its nearest confident neighbours, one beside it (not across) with an opposite normal
        bool HasOpposedNeighbours(int[] map, Vector3d[] unit, PointTree tree)
        {
            int[] first = new int[unit.Length];     // an input point of each unique one
            for (int i = map.Length - 1; i >= 0; --i) first[map[i]] = i;
            bool[] opposed = new bool[unit.Length];
            Work work = new Work(Math.Min(2 * PlaneNeighbours, unit.Length - 1) + 1);
            for (int u = 0; u < unit.Length; ++u) {
                if (!Confident[first[u]]) continue;
                tree.Nearest(u, work.Index.Length, work.Index, work.Dist2);
                for (int j = 1, seen = 0; j < work.Index.Length && seen < OpposedNeighbours; ++j) {
                    int v = work.Index[j];
                    if (!Confident[first[v]]) continue;
                    ++seen;
                    Vector3d d = unit[v] - unit[u], normal = Normals[first[u]];
                    if (normal.Dot(Normals[first[v]]) < -0.5 && Math.Abs(d.Dot(normal)) <= 0.5 * d.Length) { opposed[u] = true; break; }
                }
            }
            int confident = 0, hits = 0;
            for (int i = 0; i < map.Length; ++i)
                if (Confident[i]) { ++confident; if (opposed[map[i]]) ++hits; }
            return hits > OpposedShare * confident;
        }

        const int OpposedNeighbours = 8;
        const double OpposedShare = 0.0054;

        static double ShareAtMedian(List<double> values)
        {
            double median = Median(values.ToArray());
            int near = 0;
            foreach (double v in values)
                if (Math.Abs(v - median) < AtMedian * median) ++near;
            return (double)near / values.Count;
        }

        const int MinDeepPoints = 40, PlaneNeighbours = 16, MinOffPlanePoints = 8;
        const double DeepInOffsets = 3, DeepShareAtMedian = 0.7, OffPlaneInThickness = 4, OffPlaneInRadius = 0.3, OffPlaneShareAtMedian = 0.6,
            AtMedian = 0.08;

        // The share of the confident points with each point weighted by the area it stands for (the square of the distance to its 6th
        // neighbour, at most AreaWeightCap times the median's). A sparsely sampled side of a wall holds few points but much area: the
        // wrap is chosen for the dense side, goes through the sparse one and gives the dense side the signs of a solid body (#3465).
        // A point that is not confident counts only if it lies flat with its 6 nearest neighbours: a sparse side does, a stray point
        // off the surface stands for no area. The cap keeps a few far points that do pass for flat from deciding alone.
        double ConfidentShareByArea(double[] d6, int[] map, PointTree tree, Vector3d[] unit)
        {
            double median = Median(d6.ToArray()), cap = AreaWeightCap * median * median, total = 0, confidentArea = 0;
            Work work = new Work(SpacingNeighbour + 1);
            for (int i = 0; i < map.Length; ++i) {
                if (!Confident[i] && unit.Length >= 8 && IsStray(map[i], d6, tree, unit, work))
                    continue;
                double d = d6[map[i]], w = Math.Min(d * d, cap);
                total += w;
                if (Confident[i]) confidentArea += w;
            }
            return total > 0 ? confidentArea / total : 0;
        }

        // A wall with very few points on one side: the wrap follows the dense side and only puts a small bubble around each point of
        // the sparse one. Those points are not confident, lie far apart (so they look stray to the area check) and are few. Among
        // themselves they still lie on a surface (their tangent planes agree), whose area is the square of the distance to the 6th of them.
        // It counts only if it lies outward of at least three quarters of the confident area: a sparse floor, ring or corner of a room
        // near an object does not. (Cylinder length and radius and the weights are tuning values.)
        double ConfidentShareBesideBubbles(double[] d6, int[] map, Vector3d[] pts, Vector3d[] unit)
        {
            if (Wrap == null) return 1;
            MeshConnectedComponents parts = new MeshConnectedComponents(Wrap);
            parts.FindConnectedT();
            int[] part = new int[Wrap.MaxTriangleID];
            double[] area = new double[parts.Count];
            for (int c = 0; c < parts.Count; ++c)
                foreach (int t in parts.Components[c].Indices) { part[t] = c; area[c] += Wrap.GetTriArea(t); }
            double largest = area.Length > 0 ? area.Max() : 0;

            DMeshAABBTree3 tree = null;
            List<Vector3d> loose = new List<Vector3d>();
            bool[] seen = new bool[unit.Length];
            for (int i = 0; i < map.Length; ++i) {
                int u = map[i];
                if (Confident[i] || seen[u]) continue;
                seen[u] = true;
                if (tree == null) tree = new DMeshAABBTree3(Wrap, true);
                int t = tree.FindNearestTriangle(pts[u]);
                if (t != DMesh3.InvalidID && area[part[t]] < BubbleArea * largest)
                    loose.Add(unit[u]);
            }
            if (loose.Count < MinSheetPoints) return 1;

            // on a surface, neighbouring points agree on their tangent plane; stray points in a volume do not
            Vector3d[] points = loose.ToArray();
            PointTree near = new PointTree(points);
            Work work = new Work(SpacingNeighbour + 1);
            Vector3d[] axes = new Vector3d[points.Length];
            int[] neighbours = new int[points.Length * (SpacingNeighbour + 1)];
            double looseArea = 0, confidentArea = 0, squares = 0;
            int flat = 0;
            for (int i = 0; i < points.Length; ++i) {
                near.Nearest(i, SpacingNeighbour + 1, work.Index, work.Dist2);
                axes[i] = PcaAxis(points, work.Index, SpacingNeighbour + 1, work.Solver, out double lambdaMin, out bool degenerate);
                if (degenerate || lambdaMin <= SheetFlatness * work.Dist2[SpacingNeighbour]) ++flat;
                Array.Copy(work.Index, 0, neighbours, i * (SpacingNeighbour + 1), SpacingNeighbour + 1);
                looseArea += work.Dist2[SpacingNeighbour];
                squares += work.Dist2[SpacingNeighbour];
            }
            int pairs = 0, agree = 0;
            for (int i = 0; i < neighbours.Length; ++i) {
                int u = i / (SpacingNeighbour + 1), v = neighbours[i];
                if (u == v) continue;
                ++pairs;
                if (Math.Abs(axes[u].Dot(axes[v])) > SameTangentCosine) ++agree;
            }
            if (agree < SurfaceAgreement * pairs || flat < SurfaceFlat * points.Length) return 1;
            // the other side of an inverted wall lies outward of nearly every confident point; a floor or a wall beside an object
            // only of the points on that side
            double median = Median(d6.ToArray()), cap = AreaWeightCap * median * median;
            double radius = FacingRadius * Math.Sqrt(squares / points.Length), facingArea = 0;
            for (int i = 0; i < map.Length; ++i) {
                if (!Confident[i]) continue;
                int u = map[i];
                double weight = Math.Min(d6[u] * d6[u], cap);
                confidentArea += weight;
                // (the unit frame is within [-1, 1]^3: beyond 4 there is no point)
                if (near.AnyInCylinder(unit[u], unit[u] + 4 * Normals[i], radius)) facingArea += weight;
            }
            if (facingArea < FacingShare * confidentArea) return 1;
            return confidentArea + looseArea > 0 ? confidentArea / (confidentArea + looseArea) : 1;
        }

        const double BubbleArea = 0.02, SameTangentCosine = 0.8, SurfaceAgreement = 0.75;
        const int MinSheetPoints = 40;
        const double SheetFlatness = 0.025, SurfaceFlat = 0.6, FacingRadius = 0.7, FacingShare = 0.75;

        // the point and its 6 nearest neighbours fill a volume rather than lie flat, or the point is far from most of them on their
        // own spacing: a stray point beside a sparsely sampled body has its neighbours on a small patch of it, which looks flat
        static bool IsStray(int i, double[] d6, PointTree tree, Vector3d[] unit, Work work)
        {
            tree.Nearest(i, SpacingNeighbour + 1, work.Index, work.Dist2);
            PcaAxis(unit, work.Index, SpacingNeighbour + 1, work.Solver, out double lambdaMin, out bool degenerate);
            if (!degenerate && lambdaMin > StrayFlatness * work.Dist2[SpacingNeighbour])
                return true;
            int far = 0;
            for (int t = 0; t <= SpacingNeighbour; ++t) {
                int j = work.Index[t];
                if (j != i && unit[i].Distance(unit[j]) > StrayDistance * d6[j])
                    ++far;
            }
            return far > SpacingNeighbour / 2;
        }

        const double StrayFlatness = 0.02, StrayDistance = 3;
        const double AreaWeightCap = 16, MinConfidentShareByArea = 0.75;

        /// <summary> 2^e as a double, exact, for e in [-1023, 1023] </summary>
        static double PowerOfTwo(int e)
        {
            if (e == -1023) return BitConverter.Int64BitsToDouble(1L << 51);
            return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52);
        }

        /// <summary> for tests: what is checked of a wrap that stopped at MaxSteinerPoints (replaceable to simulate an unclean one) </summary>
        internal Func<DMesh3, string> WrapProblemF = WrapProblem;

        /// <summary> "" if the wrap is closed, valid, without bowtie vertices and without self-intersections (what the parity test of the probes needs), else the reason </summary>
        internal static string WrapProblem(DMesh3 wrap)
        {
            if (!wrap.IsClosed()) return "not closed";
            if (!wrap.CheckValidity(false, FailMode.ReturnOnly)) return "invalid mesh";
            if (MeshIterators.BowtieVertices(wrap).Any()) return "bowtie vertices";
            if (MeshRepairMetrics.HasSelfIntersections(wrap)) return "self-intersections";       // (stops at the first pair)
            return "";
        }

        void OrientWithWrap(Vector3d[] pts, bool[] degenerate, Vector3d[] normals, bool[] confident, PointTree points, Vector3d[] unit, double fromUnit)
        {
            int n = pts.Length;
            double probe = ProbeFactor * (UsedAlpha + UsedOffset);
            DMeshAABBTree3 tree = new DMeshAABBTree3(Wrap, true);
            // the probes of the points with a normal axis: index 2j = outer candidate (p + d n), 2j+1 = p - d n
            int[] ids = Enumerable.Range(0, n).Where(i => !degenerate[i]).ToArray();
            Vector3d[] probes = new Vector3d[2 * ids.Length];
            for (int j = 0; j < ids.Length; ++j) {
                int i = ids[j];
                probes[2 * j] = pts[i] + probe * normals[i];
                probes[2 * j + 1] = pts[i] - probe * normals[i];
            }
            InsideStatus[] inside = new InsideStatus[probes.Length];
            BatchOptions options = new BatchOptions() { Parallel = Parallel };
            MeshBatchQueries.IsInsideBatch(tree, probes, inside, InsideMethod.Crossings, options);

            // ambiguous points (both probes on the same side, or a probe that is not finite): the direction to the
            // nearest wrap point decides (not confident)
            List<int> ambiguous = new List<int>();
            for (int j = 0; j < ids.Length; ++j) {
                int i = ids[j];
                InsideStatus plus = inside[2 * j], minus = inside[2 * j + 1];
                if (plus == InsideStatus.Outside && minus == InsideStatus.Inside) confident[i] = true;
                else if (plus == InsideStatus.Inside && minus == InsideStatus.Outside) { normals[i] = -normals[i]; confident[i] = true; }
                else ambiguous.Add(i);
            }
            RejectFarFromWrap(tree, pts, ids, confident, options);
            RejectExitThroughSamples(tree, points, pts, unit, fromUnit, ids, normals, confident, options);
            if (ambiguous.Count > 0) {
                Vector3d[] amb = ambiguous.Select(i => pts[i]).ToArray();
                NearestPointResult[] near = new NearestPointResult[amb.Length];
                MeshBatchQueries.NearestPointBatch(tree, amb, near, null, options);
                for (int a = 0; a < amb.Length; ++a) {
                    int i = ambiguous[a];
                    if (near[a].Triangle != DMesh3.InvalidID && (near[a].Point - pts[i]).Dot(normals[i]) < 0)
                        normals[i] = -normals[i];
                }
            }
        }

        const double MaxAgainstProbesFraction = 0.03;
        const double SightRadiusInSpacings = 1.0 / 3, SightStartInSpacings = 1.5, SightStartInNoiseSigma = 4, GrazingCosine = 0.2;

        // each axis toward its scanner; confident unless seen at a grazing angle or blocked. Returns the blocked points.
        bool[] OrientWithScanner(PointTree tree, Vector3d[] unit, bool[] degenerate, Vector3d[] toScanner, double[] range,
            double radius, double start, Vector3d[] normals, bool[] confident)
        {
            bool[] blocked = new bool[unit.Length];
            Action<int> body = i => {
                double cos = normals[i].Dot(toScanner[i]);
                if (cos < 0) normals[i] = -normals[i];
                // (the unit frame is within [-1, 1]^3: beyond 4 there is no point, and a far scanner stays representable)
                double end = Math.Min(range[i], 4);
                blocked[i] = end > start && tree.AnyNearSegment(unit[i] + start * toScanner[i], unit[i] + end * toScanner[i], radius);
                confident[i] = !degenerate[i] && !blocked[i] && Math.Abs(cos) >= GrazingCosine;
            };
            if (Parallel)
                gParallel.ForRange(unit.Length, () => 0, (i, unused) => body(i));
            else
                for (int i = 0; i < unit.Length; ++i) body(i);
            return blocked;
        }

        // A normal with the wrong sign leaves the solid through the point's own wall: where the outward ray leaves the wrap, the samples
        // of the other face of that wall lie. With the right sign the ray leaves the wrap next to the point, or where nothing else was
        // sampled. A wall about as thin as the spacing or the noise is not told apart from noise (#3428).
        void RejectExitThroughSamples(DMeshAABBTree3 tree, PointTree points, Vector3d[] pts, Vector3d[] unit, double fromUnit, int[] ids,
            Vector3d[] normals, bool[] confident, BatchOptions options)
        {
            int[] check = ids.Where(i => confident[i]).ToArray();
            if (check.Length == 0) return;
            Ray3d[] rays = check.Select(i => new Ray3d(pts[i], normals[i])).ToArray();
            RayHit[] hits = new RayHit[rays.Length];
            MeshBatchQueries.IntersectBatch(tree, rays, hits, null, options);
            double near = UsedOffset + Math.Max(ExitMinInSpacings * Spacing, ExitMinInNoiseSigma * NoiseSigma);
            double radius = ExitRadiusInSpacings * Spacing;
            bool[] reject = new bool[check.Length];
            Action<int> body = (j) => {
                double h = hits[j].T;
                if (hits[j].Triangle == DMesh3.InvalidID || !(h > near))
                    return;
                double half = Math.Min(h / 2, Spacing);
                Vector3d from = unit[check[j]] + (h - half) / fromUnit * normals[check[j]];
                Vector3d to = unit[check[j]] + (h + half) / fromUnit * normals[check[j]];
                reject[j] = points.AnyInCylinder(from, to, radius / fromUnit);
            };
            if (Parallel) gParallel.ForRange(check.Length, () => 0, (j, unused) => body(j));
            else for (int j = 0; j < check.Length; ++j) body(j);
            for (int j = 0; j < check.Length; ++j)
                if (reject[j])
                    confident[check[j]] = false;
        }

        const double ExitMinInSpacings = 0.3, ExitMinInNoiseSigma = 8, ExitRadiusInSpacings = 0.7;

        // The probes speak for a point only if the wrap comes near it. A point behind a gap that the wrap bridges lies inside the wrap,
        // and can pass both probes with the wrong sign: the outer one ends in the body across the gap and the inner one leaves
        // through the point's own thin wall (#3428). Alpha is at least 6.5 NoiseSigma (the condition), so noisy points stay within
        // reach. A wall thinner than the limit is not caught. The sign is not changed.
        void RejectFarFromWrap(DMeshAABBTree3 tree, Vector3d[] pts, int[] ids, bool[] confident, BatchOptions options)
        {
            // the wrap lies Offset away from the points: the default Offset is part of the 0.9 Alpha, a larger one adds to the limit
            double limit = (WrapReachInAlpha - 1.0 / OffsetDivisor) * UsedAlpha + UsedOffset;
            int[] check = ids.Where(i => confident[i]).ToArray();
            if (check.Length == 0) return;
            NearestPointResult[] near = new NearestPointResult[check.Length];
            MeshBatchQueries.NearestPointBatch(tree, check.Select(i => pts[i]).ToArray(), near, null, options);
            for (int j = 0; j < check.Length; ++j)
                if (!(near[j].Point.Distance(pts[check[j]]) <= limit))
                    confident[check[j]] = false;
        }

        const double WrapReachInAlpha = 0.9;

        static Vector3d CanonicalSign(Vector3d v)
        {
            double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
            double m = ax >= ay && ax >= az ? v.x : (ay >= az ? v.y : v.z);
            return m < 0 ? -v : v;
        }

        // ---- the spacing estimate, shared with ClothSimulationFilter.LengthsInPointSpacings (#1786)

        /// <summary> the neighbour whose distance gives the spacing: the 6th ([0] of a query is the point itself) </summary>
        internal const int SpacingNeighbour = 6;

        /// <summary>
        /// the points without exact duplicates, in (x, y, z) order; map[i] (if map is not null) is the index of points[i] in them.
        /// The points must be finite.
        /// </summary>
        internal static Vector3d[] UniquePoints(IList<Vector3d> points, int[] map)
        {
            int n = points.Count;
            int[] order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            Vector3d[] all = new Vector3d[n];
            for (int i = 0; i < n; ++i) all[i] = points[i];
            Array.Sort(order, (a, b) => {
                int c = all[a].x.CompareTo(all[b].x);
                if (c == 0) c = all[a].y.CompareTo(all[b].y);
                if (c == 0) c = all[a].z.CompareTo(all[b].z);
                return c != 0 ? c : a.CompareTo(b);
            });
            List<Vector3d> unique = new List<Vector3d>();
            for (int j = 0; j < n; ++j) {
                int i = order[j];
                if (j == 0 || all[i].x != all[order[j - 1]].x || all[i].y != all[order[j - 1]].y || all[i].z != all[order[j - 1]].z)
                    unique.Add(all[i]);
                if (map != null) map[i] = unique.Count - 1;
            }
            return unique.ToArray();
        }

        /// <summary>
        /// the points in a frame centred on their bounds and scaled by a power of two to an extent in [1, 2) (exact: results computed
        /// there scale bit for bit with the input at power-of-two scales); fromUnit maps lengths back. Null, or why the extent is
        /// outside the supported range.
        /// </summary>
        internal static string UnitFrame(Vector3d[] pts, out Vector3d[] unit, out double fromUnit)
        {
            unit = null; fromUnit = 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (Vector3d p in pts) box.Contain(p);
            double ex = box.Max.x - box.Min.x, ey = box.Max.y - box.Min.y, ez = box.Max.z - box.Min.z;
            double extent = Math.Max(ex, Math.Max(ey, ez));
            if (double.IsInfinity(extent) || double.IsNaN(extent)) return "the extent of the points overflows";
            if (!(extent >= 2.3e-308)) return "the extent of the points is below the supported range";
            int exponent = (int)((BitConverter.DoubleToInt64Bits(extent) >> 52) & 0x7FF) - 1023;
            double toUnit = PowerOfTwo(-exponent);
            fromUnit = PowerOfTwo(exponent);
            Vector3d center = new Vector3d(box.Min.x + 0.5 * ex, box.Min.y + 0.5 * ey, box.Min.z + 0.5 * ez);
            unit = new Vector3d[pts.Length];
            for (int i = 0; i < pts.Length; ++i) unit[i] = (pts[i] - center) * toUnit;
            return null;
        }

        /// <summary> the spacing from the distances (in the unit frame) to the SpacingNeighbour-th neighbour: their median divided by
        /// sqrt(6 / pi), the radius of 6 points of area spacing^2 each, in the units of the input </summary>
        internal static double SpacingFromNeighbourDistances(double[] d6, double fromUnit)
        {
            return Median(d6) / Math.Sqrt(6.0 / Math.PI) * fromUnit;
        }

        /// <summary>
        /// the spacing of finite points alone (ClothSimulationFilter): as Spacing, but over every distinct point (Compute leaves out the
        /// points without a normal axis, which it finds with the PCA that this does not run). NaN for fewer than SpacingNeighbour + 1
        /// distinct points or an extent outside the supported range.
        /// </summary>
        internal static double EstimateSpacing(IList<Vector3d> points)
        {
            Vector3d[] pts = UniquePoints(points, null);
            int m = pts.Length, k = SpacingNeighbour + 1;
            if (m < k) return double.NaN;
            Vector3d[] unit;
            double fromUnit;
            if (UnitFrame(pts, out unit, out fromUnit) != null) return double.NaN;
            PointTree tree = new PointTree(unit);
            double[] d6 = new double[m], dist2 = new double[k];
            int[] index = new int[k];
            for (int i = 0; i < m; ++i) {
                tree.Nearest(i, k, index, dist2);
                d6[i] = Math.Sqrt(dist2[SpacingNeighbour]);
            }
            return SpacingFromNeighbourDistances(d6, fromUnit);
        }

        static double Median(double[] values)
        {
            double[] sorted = (double[])values.Clone();
            Array.Sort(sorted);
            int n = sorted.Length;
            return n % 2 == 1 ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
        }

        class Work
        {
            public int[] Index; public double[] Dist2; public SymmetricEigenSolver Solver = new SymmetricEigenSolver(3, 4096);
            public Work(int k) { Index = new int[k]; Dist2 = new double[k]; }
        }

        /// <summary>
        /// The unit eigenvector of the smallest eigenvalue of the covariance of the neighbours (the covariance is divided
        /// by its trace for the solver, so the matrix of a power of two scale is bit for bit the same). lambdaMin is the
        /// smallest eigenvalue per point in length^2. degenerate: coincident points, or collinear ones (the second
        /// eigenvalue below 1e-9 of the largest)
        /// </summary>
        static Vector3d PcaAxis(Vector3d[] pts, int[] index, int k, SymmetricEigenSolver solver, out double lambdaMin, out bool degenerate)
        {
            Vector3d mean = Vector3d.Zero;
            for (int j = 0; j < k; ++j) mean += pts[index[j]];
            mean /= k;
            double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
            for (int j = 0; j < k; ++j) {
                Vector3d d = pts[index[j]] - mean;
                xx += d.x * d.x; xy += d.x * d.y; xz += d.x * d.z; yy += d.y * d.y; yz += d.y * d.z; zz += d.z * d.z;
            }
            double trace = xx + yy + zz;
            lambdaMin = 0; degenerate = true;
            if (!(trace > 0) || double.IsInfinity(trace)) return Vector3d.Zero;
            double inv = 1.0 / trace;
            double[] m = { xx * inv, xy * inv, xz * inv, xy * inv, yy * inv, yz * inv, xz * inv, yz * inv, zz * inv };
            if (solver.Solve(m, SymmetricEigenSolver.SortType.Increasing) == SymmetricEigenSolver.NO_CONVERGENCE)
                return Vector3d.Zero;
            double[] ev = solver.GetEigenvalues();       // increasing
            double[] vec = new double[3];
            solver.GetEigenvector(0, vec);
            lambdaMin = Math.Max(0, ev[0]) * trace / (k - 3);       // (k points, the fitted plane takes 3 degrees of freedom)
            degenerate = !(ev[1] > 1e-9 * ev[2]);
            Vector3d axis = new Vector3d(vec[0], vec[1], vec[2]);
            double len = axis.Length;
            return len > 0 ? axis / len : Vector3d.Zero;
        }

        /// <summary>
        /// A k-d tree for exact k-nearest-neighbour queries (ties by index): median splits along the widest axis of the
        /// node, leaves of up to 16 points; a subtree is skipped only if its splitting plane is strictly farther than
        /// the k-th distance found, so equal distances are all visited.
        /// </summary>
        internal class PointTree
        {
            const int LeafSize = 16;
            readonly Vector3d[] pts;
            readonly int[] idx;
            readonly byte[] axisAt;

            public PointTree(Vector3d[] points)
            {
                pts = points;
                idx = new int[points.Length];
                for (int i = 0; i < idx.Length; ++i) idx[i] = i;
                axisAt = new byte[points.Length];
                Build(0, points.Length);
            }

            /// <summary> whether a point lies within radius of the segment a-b </summary>
            public bool AnyNearSegment(Vector3d a, Vector3d b, double radius) { return Walk(a, b, radius, false); }

            /// <summary> a point within radius of the line through a and b, between a and b </summary>
            public bool AnyInCylinder(Vector3d a, Vector3d b, double radius) { return Walk(a, b, radius, true); }

            bool Walk(Vector3d a, Vector3d b, double radius, bool cylinder)
            {
                Vector3d min = new Vector3d(-double.MaxValue, -double.MaxValue, -double.MaxValue), max = -min;
                return Walk(0, pts.Length, min, max, a, b - a, radius, cylinder);
            }

            bool Walk(int lo, int hi, Vector3d min, Vector3d max, Vector3d a, Vector3d d, double radius, bool cylinder)
            {
                // the segment against the cell grown by radius (slabs)
                double t0 = 0, t1 = 1;
                for (int k = 0; k < 3; ++k) {
                    if (d[k] == 0) {
                        if (a[k] < min[k] - radius || a[k] > max[k] + radius) return false;
                        continue;
                    }
                    double u = (min[k] - radius - a[k]) / d[k], v = (max[k] + radius - a[k]) / d[k];
                    if (u > v) { double swap = u; u = v; v = swap; }
                    if (u > t0) t0 = u;
                    if (v < t1) t1 = v;
                    if (t0 > t1) return false;
                }
                if (hi - lo <= LeafSize) {
                    for (int s = lo; s < hi; ++s)
                        if (Hit(pts[idx[s]], a, d, radius, cylinder)) return true;
                    return false;
                }
                int mid = (lo + hi) / 2, axis = axisAt[mid];
                Vector3d split = pts[idx[mid]];
                if (Hit(split, a, d, radius, cylinder)) return true;
                Vector3d below = max, above = min;
                below[axis] = split[axis];
                above[axis] = split[axis];
                return Walk(lo, mid, min, below, a, d, radius, cylinder) || Walk(mid + 1, hi, above, max, a, d, radius, cylinder);
            }

            // within radius of the segment; cylinder: of its line, and between its ends
            static bool Hit(Vector3d p, Vector3d a, Vector3d d, double radius, bool cylinder)
            {
                double length2 = d.LengthSquared;
                double t = length2 > 0 ? (p - a).Dot(d) / length2 : 0;
                if (cylinder && !(length2 > 0 && t >= 0 && t <= 1)) return false;
                t = Math.Max(0, Math.Min(1, t));
                return (p - a - t * d).LengthSquared <= radius * radius;
            }

            double Coord(int i, int axis) { return axis == 0 ? pts[i].x : (axis == 1 ? pts[i].y : pts[i].z); }

            // (coordinate, index) order: a total order, so the splits do not depend on the algorithm's internals
            bool Less(int a, int b, int axis)
            {
                double ca = Coord(a, axis), cb = Coord(b, axis);
                return ca < cb || (ca == cb && a < b);
            }

            void Build(int lo, int hi)
            {
                if (hi - lo <= LeafSize) return;
                double minx = double.MaxValue, miny = double.MaxValue, minz = double.MaxValue, maxx = -double.MaxValue, maxy = -double.MaxValue, maxz = -double.MaxValue;
                for (int s = lo; s < hi; ++s) {
                    Vector3d p = pts[idx[s]];
                    if (p.x < minx) minx = p.x; if (p.x > maxx) maxx = p.x;
                    if (p.y < miny) miny = p.y; if (p.y > maxy) maxy = p.y;
                    if (p.z < minz) minz = p.z; if (p.z > maxz) maxz = p.z;
                }
                double wx = maxx - minx, wy = maxy - miny, wz = maxz - minz;
                int axis = wx >= wy && wx >= wz ? 0 : (wy >= wz ? 1 : 2);
                int mid = (lo + hi) / 2;
                Select(lo, hi - 1, mid, axis);
                axisAt[mid] = (byte)axis;
                Build(lo, mid);
                Build(mid + 1, hi);
            }

            // quickselect: afterwards idx[mid] is the element of rank mid in idx[lo..hi], smaller ones before, larger after
            void Select(int lo, int hi, int mid, int axis)
            {
                while (lo < hi) {
                    if (hi - lo == 1) {
                        if (Less(idx[hi], idx[lo], axis)) Swap(lo, hi);
                        return;
                    }
                    int mi = lo + (hi - lo) / 2;
                    // median of three as the pivot
                    if (Less(idx[mi], idx[lo], axis)) Swap(mi, lo);
                    if (Less(idx[hi], idx[lo], axis)) Swap(hi, lo);
                    if (Less(idx[hi], idx[mi], axis)) Swap(hi, mi);
                    int pivot = idx[mi];
                    Swap(mi, hi - 1);
                    int i = lo, j = hi - 1;
                    while (true) {
                        while (Less(idx[++i], pivot, axis)) { }
                        while (Less(pivot, idx[--j], axis)) { }
                        if (i >= j) break;
                        Swap(i, j);
                    }
                    Swap(i, hi - 1);
                    if (mid == i) return;
                    if (mid < i) hi = i - 1; else lo = i + 1;
                }
            }

            void Swap(int a, int b) { int t = idx[a]; idx[a] = idx[b]; idx[b] = t; }

            /// <summary> the k nearest points of point i (itself first), by squared distance and then index; k results in index/dist2 </summary>
            public void Nearest(int i, int k, int[] index, double[] dist2)
            {
                int count = 0;
                Search(0, pts.Length, pts[i], k, index, dist2, ref count);
            }

            void Search(int lo, int hi, Vector3d q, int k, int[] index, double[] dist2, ref int count)
            {
                if (hi - lo <= LeafSize) {
                    for (int s = lo; s < hi; ++s) Consider(idx[s], q, k, index, dist2, ref count);
                    return;
                }
                int mid = (lo + hi) / 2;
                int axis = axisAt[mid];
                int m = idx[mid];
                Consider(m, q, k, index, dist2, ref count);
                double diff = (axis == 0 ? q.x : (axis == 1 ? q.y : q.z)) - Coord(m, axis);
                bool nearLeft = diff < 0;
                if (nearLeft) Search(lo, mid, q, k, index, dist2, ref count); else Search(mid + 1, hi, q, k, index, dist2, ref count);
                if (count < k || diff * diff <= dist2[k - 1]) {
                    if (nearLeft) Search(mid + 1, hi, q, k, index, dist2, ref count); else Search(lo, mid, q, k, index, dist2, ref count);
                }
            }

            void Consider(int j, Vector3d q, int k, int[] index, double[] dist2, ref int count)
            {
                double d2 = (pts[j] - q).LengthSquared;
                int pos = count;
                if (count == k) {
                    if (d2 > dist2[k - 1] || (d2 == dist2[k - 1] && j > index[k - 1])) return;
                    pos = k - 1;
                } else count++;
                while (pos > 0 && (dist2[pos - 1] > d2 || (dist2[pos - 1] == d2 && index[pos - 1] > j))) {
                    dist2[pos] = dist2[pos - 1]; index[pos] = index[pos - 1]; --pos;
                }
                dist2[pos] = d2; index[pos] = j;
            }
        }
    }
}

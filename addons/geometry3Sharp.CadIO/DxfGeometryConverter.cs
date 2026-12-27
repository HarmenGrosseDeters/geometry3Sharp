// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>Outcome status of converting a <see cref="DxfDocument"/> into geometry3Sharp types.</summary>
    public enum DxfConvertStatus
    {
        /// <summary>Conversion completed without error.</summary>
        Ok = 0,
        /// <summary>An <c>INSERT</c> chain referenced an ancestor <c>BLOCK</c> cyclically.</summary>
        CyclicBlockReference,
        /// <summary>Block nesting depth exceeded <see cref="DxfConvertOptions.MaxBlockNestingDepth"/>.</summary>
        BlockDepthExceeded,
        /// <summary>Expanded entity count exceeded <see cref="DxfConvertOptions.MaxExpandedEntities"/>.</summary>
        LimitExceeded,
        /// <summary>Strict block resolution encountered an undefined block name.</summary>
        MissingBlock,
        /// <summary>Input document or options were invalid or contained non-finite geometry.</summary>
        InvalidGeometry,
        /// <summary>The operation was cancelled.</summary>
        Cancelled
    }

    /// <summary>Options controlling block expansion, curve tessellation, and coordinate offsetting in <see cref="DxfGeometryConverter"/>.</summary>
    public sealed class DxfConvertOptions
    {
        /// <summary>Optional chord/sagitta error tolerance for arcs, circles, bulges, and ellipses (0 = angle step only).</summary>
        public double ChordTolerance { get; set; }

        /// <summary>Maximum angular step in degrees for circular/elliptical arc tessellation. Default is 15°.</summary>
        public double MaxAngleStepDeg { get; set; } = 15.0;

        /// <summary>Maximum subdivision segments allowed per individual arc, circle, ellipse, or bulge span. Default is 4096.</summary>
        public int MaxSegmentsPerCurve { get; set; } = 4096;

        /// <summary>Number of samples per non-empty knot span when evaluating B-spline/NURBS curves. Default is 16.</summary>
        public int SplineSamplesPerSpan { get; set; } = 16;

        /// <summary>Maximum allowed <c>INSERT</c> nesting depth. Default is 32.</summary>
        public int MaxBlockNestingDepth { get; set; } = 32;

        /// <summary>Global cap on expanded entities (guards against exponential DAG expansion). Default is 1,000,000.</summary>
        public int MaxExpandedEntities { get; set; } = 1_000_000;

        /// <summary>
        /// World offset subtracted in <c>double</c> precision from all converted coordinates (<c>local = world - OriginOffset</c>).
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// When true and <see cref="OriginOffset"/> is zero, picks an integer-rounded anchor from the first finite coordinate
        /// to keep UTM-scale drawings well-conditioned around the origin.
        /// </summary>
        public bool AutoOriginOffset { get; set; }

        /// <summary>When true, fail on undefined block references instead of emitting a warning.</summary>
        public bool StrictBlockReferences { get; set; }

        /// <summary>Optional case-insensitive layer filter (null = include all layers).</summary>
        public string? LayerFilter { get; set; }
    }

    /// <summary>Converted geometry produced by <see cref="DxfGeometryConverter.Convert"/>.</summary>
    public sealed class DxfConvertResult
    {
        /// <summary>Conversion status code.</summary>
        public DxfConvertStatus Status { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="DxfConvertStatus.Ok"/>.</summary>
        public bool Ok => Status == DxfConvertStatus.Ok;

        /// <summary>Origin offset subtracted in double precision from converted coordinates.</summary>
        public Vector3d UsedOriginOffset { get; }

        /// <summary>Converted 2D open/closed polylines (projected to XY after transforms).</summary>
        public List<PolyLine2d> PolyLines2d { get; }

        /// <summary>Converted 3D polylines (all linear/curve entities after transforms).</summary>
        public List<PolyLine3d> PolyLines3d { get; }

        /// <summary>Closed 2D loops nested into CCW outer rings and CW holes using exact <see cref="ExactPredicates.Orient2d"/>.</summary>
        public List<GeneralPolygon2d> Polygons { get; }

        /// <summary>Triangle mesh assembled from <c>3DFACE</c> and <c>SOLID</c> entities with bit-exact vertex welding.</summary>
        public DMesh3 Mesh { get; }

        /// <summary>Non-fatal diagnostic warnings.</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>Error message when <see cref="Ok"/> is false; otherwise null.</summary>
        public string? Error { get; }

        internal DxfConvertResult(
            DxfConvertStatus status,
            Vector3d usedOriginOffset,
            List<PolyLine2d> polyLines2d,
            List<PolyLine3d> polyLines3d,
            List<GeneralPolygon2d> polygons,
            DMesh3 mesh,
            List<string> warnings,
            string? error)
        {
            Status = status;
            UsedOriginOffset = usedOriginOffset;
            PolyLines2d = polyLines2d;
            PolyLines3d = polyLines3d;
            Polygons = polygons;
            Mesh = mesh;
            Warnings = warnings;
            Error = error;
        }
    }

    /// <summary>
    /// Converts a <see cref="DxfDocument"/> into geometry3Sharp curves, nested polygons, and triangle meshes,
    /// expanding <c>INSERT</c>/<c>BLOCK</c> transforms and tessellating curved DXF entities deterministically.
    /// </summary>
    public static class DxfGeometryConverter
    {
        /// <summary>Converts all supported entities in <paramref name="document"/> and returns a structured <see cref="DxfConvertResult"/>.</summary>
        public static DxfConvertResult Convert(DxfDocument document, DxfConvertOptions? options = null, CancellationToken cancellationToken = default)
        {
            var opts = options ?? new DxfConvertOptions();
            var emptyMesh = new DMesh3(false, false, false, false);
            if (document == null) {
                return new DxfConvertResult(DxfConvertStatus.InvalidGeometry, Vector3d.Zero,
                    new List<PolyLine2d>(), new List<PolyLine3d>(), new List<GeneralPolygon2d>(), emptyMesh,
                    new List<string>(), "Document is null.");
            }
            if (!CadInternalMath.IsFinite(opts.OriginOffset)) {
                return new DxfConvertResult(DxfConvertStatus.InvalidGeometry, Vector3d.Zero,
                    new List<PolyLine2d>(), new List<PolyLine3d>(), new List<GeneralPolygon2d>(), emptyMesh,
                    new List<string>(), "OriginOffset is non-finite.");
            }

            try {
                var converter = new Converter(document, opts, cancellationToken);
                return converter.Run();
            } catch (OperationCanceledException) {
                return new DxfConvertResult(DxfConvertStatus.Cancelled, opts.OriginOffset,
                    new List<PolyLine2d>(), new List<PolyLine3d>(), new List<GeneralPolygon2d>(), emptyMesh,
                    new List<string>(), "DXF conversion was cancelled.");
            }
        }

        /// <summary>Converts <paramref name="document"/> to 2D polylines; throws <see cref="InvalidOperationException"/> on failure.</summary>
        public static List<PolyLine2d> ToPolyLines2d(DxfDocument document, DxfConvertOptions? options = null, CancellationToken cancellationToken = default)
        {
            DxfConvertResult res = Convert(document, options, cancellationToken);
            if (!res.Ok) throw new InvalidOperationException(res.Error ?? ("DXF conversion failed: " + res.Status));
            return res.PolyLines2d;
        }

        /// <summary>Converts <paramref name="document"/> to 3D polylines; throws <see cref="InvalidOperationException"/> on failure.</summary>
        public static List<PolyLine3d> ToPolyLines3d(DxfDocument document, DxfConvertOptions? options = null, CancellationToken cancellationToken = default)
        {
            DxfConvertResult res = Convert(document, options, cancellationToken);
            if (!res.Ok) throw new InvalidOperationException(res.Error ?? ("DXF conversion failed: " + res.Status));
            return res.PolyLines3d;
        }

        /// <summary>Converts closed 2D loops in <paramref name="document"/> to nested <see cref="GeneralPolygon2d"/> instances.</summary>
        public static List<GeneralPolygon2d> ToPolygons(DxfDocument document, DxfConvertOptions? options = null, CancellationToken cancellationToken = default)
        {
            DxfConvertResult res = Convert(document, options, cancellationToken);
            if (!res.Ok) throw new InvalidOperationException(res.Error ?? ("DXF conversion failed: " + res.Status));
            return res.Polygons;
        }

        /// <summary>Converts <c>3DFACE</c> and <c>SOLID</c> entities in <paramref name="document"/> to a <see cref="DMesh3"/>.</summary>
        public static DMesh3 ToMesh(DxfDocument document, DxfConvertOptions? options = null, CancellationToken cancellationToken = default)
        {
            DxfConvertResult res = Convert(document, options, cancellationToken);
            if (!res.Ok) throw new InvalidOperationException(res.Error ?? ("DXF conversion failed: " + res.Status));
            return res.Mesh;
        }

        internal static Vector3d[]? SampleEllipse(
            DxfEllipse ellipse,
            double maxAngleStepRad,
            int maxSegments,
            double chordTolerance,
            out bool isClosed,
            out string? skipReason)
        {
            isClosed = false;
            skipReason = null;

            Vector3d aVec = ellipse.MajorAxisEndpoint;
            Vector3d aDir = CadInternalMath.ScaleAndNormalize(aVec, out double aLen);
            if (!(aLen > 0.0) || !(ellipse.MinorToMajorRatio > 0.0) || !CadInternalMath.IsFinite(ellipse.MinorToMajorRatio)) {
                skipReason = "degenerate ELLIPSE";
                return null;
            }
            Vector3d normal = CadInternalMath.ScaleAndNormalize(ellipse.Extrusion);
            if (normal.x == 0.0 && normal.y == 0.0 && normal.z == 0.0)
                normal = Vector3d.AxisZ;
            Vector3d cross = normal.Cross(aDir);
            if (!(cross.Length >= 1e-12)) {
                skipReason = "ELLIPSE whose major axis is collinear with extrusion";
                return null;
            }
            Vector3d bDir = CadInternalMath.ScaleAndNormalize(cross);
            double bLen = aLen * ellipse.MinorToMajorRatio;

            double start = ellipse.StartParameter;
            double end = ellipse.EndParameter;
            if (!CadInternalMath.IsFinite(start) || !CadInternalMath.IsFinite(end)) {
                skipReason = "ELLIPSE with non-finite parameter range";
                return null;
            }
            double sweep = (end - start) % MathUtil.TwoPI;
            if (!CadInternalMath.IsFinite(sweep)) {
                skipReason = "ELLIPSE with non-finite parameter sweep";
                return null;
            }
            if (sweep <= 0.0) sweep += MathUtil.TwoPI;
            isClosed = Math.Abs(sweep - MathUtil.TwoPI) <= 1e-9;

            double rMax = Math.Max(aLen, bLen);
            int segs = isClosed
                ? Math.Max(4, ComputeArcSegmentsCore(rMax, MathUtil.TwoPI, maxAngleStepRad, maxSegments, chordTolerance))
                : ComputeArcSegmentsCore(rMax, Math.Abs(sweep), maxAngleStepRad, maxSegments, chordTolerance);

            int count = isClosed ? segs : segs + 1;
            var pts = new Vector3d[count];
            for (int i = 0; i < segs; ++i) {
                double t = start + sweep * ((double)i / segs);
                pts[i] = ellipse.Center + (Math.Cos(t) * aLen) * aDir + (Math.Sin(t) * bLen) * bDir;
            }
            if (!isClosed) {
                double tEnd = start + sweep;
                pts[segs] = ellipse.Center + (Math.Cos(tEnd) * aLen) * aDir + (Math.Sin(tEnd) * bLen) * bDir;
            }
            return pts;
        }

        internal static List<Vector3d>? SampleSpline(
            DxfSpline spline,
            int samplesPerSpan,
            out bool usedFitPointsOnly,
            out string? skipReason)
        {
            usedFitPointsOnly = false;
            skipReason = null;

            int cpCount = spline.ControlPoints.Count;
            int p = spline.Degree;

            if (cpCount == 0) {
                if (spline.FitPoints.Count >= 2) {
                    usedFitPointsOnly = true;
                    return new List<Vector3d>(spline.FitPoints);
                }
                return null;
            }

            if (p < 1 || p >= cpCount || spline.Knots.Count != cpCount + p + 1) {
                skipReason = "invalid degree/knot/control-point counts";
                return null;
            }

            for (int i = 0; i < spline.Knots.Count; ++i) {
                if (!CadInternalMath.IsFinite(spline.Knots[i]) || (i > 0 && spline.Knots[i] < spline.Knots[i - 1])) {
                    skipReason = "non-monotonic or non-finite knot vector";
                    return null;
                }
            }

            List<double>? weights = null;
            if (spline.Weights.Count > 0) {
                if (spline.Weights.Count != cpCount) {
                    skipReason = "mismatched weight and control-point counts";
                    return null;
                }
                for (int i = 0; i < spline.Weights.Count; ++i) {
                    double w = spline.Weights[i];
                    if (!CadInternalMath.IsFinite(w) || !(w > 0.0)) {
                        skipReason = "non-positive or non-finite weight";
                        return null;
                    }
                }
                weights = spline.Weights;
            }

            int n = cpCount - 1;
            int steps = Math.Max(1, Math.Min(samplesPerSpan, 1024));
            double[] basis = new double[p + 1];
            double[] left = new double[p + 1];
            double[] right = new double[p + 1];

            var sampled = new List<Vector3d>();
            for (int k = p; k < cpCount; ++k) {
                double u0 = spline.Knots[k];
                double u1 = spline.Knots[k + 1];
                if (!(u1 > u0)) continue;
                for (int s = 0; s < steps; ++s) {
                    double u = u0 + (u1 - u0) * ((double)s / steps);
                    if (!TryEvalNurbsCore(n, p, u, spline.Knots, spline.ControlPoints, weights, basis, left, right, out Vector3d pt)) {
                        skipReason = "zero or non-finite homogeneous weight";
                        return null;
                    }
                    sampled.Add(pt);
                }
            }
            if (TryEvalNurbsCore(n, p, spline.Knots[cpCount], spline.Knots, spline.ControlPoints, weights, basis, left, right, out Vector3d endPt)) {
                sampled.Add(endPt);
            }

            return sampled.Count >= 2 ? sampled : null;
        }

        private static int ComputeArcSegmentsCore(double radius, double absSweepRad, double maxAngleStepRad, int maxSegmentsPerCurve, double chordTolerance)
        {
            double stepRad = maxAngleStepRad;
            if (chordTolerance > 0.0 && CadInternalMath.IsFinite(chordTolerance) && radius > 0.0) {
                double ratio = chordTolerance / radius;
                if (ratio < 2.0) {
                    double cosArg = 1.0 - ratio;
                    if (cosArg > -1.0 && cosArg < 1.0) {
                        double chordStep = 2.0 * Math.Acos(cosArg);
                        if (chordStep > 0.0 && chordStep < stepRad)
                            stepRad = chordStep;
                    }
                }
            }
            double raw = Math.Ceiling(absSweepRad / stepRad);
            if (!CadInternalMath.IsFinite(raw) || raw > maxSegmentsPerCurve)
                return maxSegmentsPerCurve;
            return Math.Max(1, (int)raw);
        }

        private static int FindSpanCore(int n, int p, double u, List<double> knots)
        {
            if (u >= knots[n + 1] || knots[p] == knots[n + 1]) {
                // For trailing knot multiplicity > p + 1, return the last valid non-degenerate span index <= n.
                int last = n;
                while (last > p && knots[last] >= knots[n + 1])
                    --last;
                return last;
            }
            if (u <= knots[p]) return p;
            int low = p;
            int high = n + 1;
            int mid = (low + high) / 2;
            while (u < knots[mid] || u >= knots[mid + 1]) {
                if (u < knots[mid]) high = mid;
                else low = mid;
                if (low >= high) break;
                int nextMid = (low + high) / 2;
                if (nextMid == mid) break;
                mid = nextMid;
            }
            if (mid < p) return p;
            if (mid > n) return n;
            return mid;
        }

        private static bool TryEvalNurbsCore(
            int n,
            int p,
            double u,
            List<double> knots,
            List<Vector3d> controlPoints,
            List<double>? weights,
            double[] basis,
            double[] left,
            double[] right,
            out Vector3d result)
        {
            int span = FindSpanCore(n, p, u, knots);
            basis[0] = 1.0;
            for (int j = 1; j <= p; ++j) {
                left[j] = u - knots[span + 1 - j];
                right[j] = knots[span + j] - u;
                double saved = 0.0;
                for (int r = 0; r < j; ++r) {
                    double denom = right[r + 1] + left[j - r];
                    double temp = (denom != 0.0) ? (basis[r] / denom) : 0.0;
                    basis[r] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                basis[j] = saved;
            }

            double wScale = 1.0;
            if (weights != null) {
                double maxW = 0.0;
                for (int j = 0; j <= p; ++j) {
                    double w = weights[span - p + j];
                    if (w > maxW) maxW = w;
                }
                if (!(maxW > 0.0) || !CadInternalMath.IsFinite(maxW)) {
                    result = Vector3d.Zero;
                    return false;
                }
                wScale = CadInternalMath.Pow2Inv(maxW);
            }

            double x = 0.0, y = 0.0, z = 0.0, wSum = 0.0;
            for (int j = 0; j <= p; ++j) {
                int idx = span - p + j;
                Vector3d cp = controlPoints[idx];
                double w = (weights != null) ? (weights[idx] * wScale) : 1.0;
                double nw = basis[j] * w;
                x += nw * cp.x;
                y += nw * cp.y;
                z += nw * cp.z;
                wSum += nw;
            }
            if (!(wSum > 0.0) || !CadInternalMath.IsFinite(wSum)) {
                result = Vector3d.Zero;
                return false;
            }
            result = new Vector3d(x / wSum, y / wSum, z / wSum);
            return CadInternalMath.IsFinite(result);
        }

        private readonly struct Affine3d
        {
            public readonly Matrix3d Linear;
            public readonly Vector3d Translation;
            public readonly bool FlipsOrientation;

            public Affine3d(Matrix3d linear, Vector3d translation)
                : this(linear, translation, ComputeFlipsOrientation(linear))
            {
            }

            public Affine3d(Matrix3d linear, Vector3d translation, bool flipsOrientation)
            {
                Linear = linear;
                Translation = translation;
                FlipsOrientation = flipsOrientation;
            }

            private static bool ComputeFlipsOrientation(Matrix3d linear)
            {
                // Normalize each row independently so mixed extreme scales (e.g. -1e100, 1e-100, 1e-100) do not underflow.
                Vector3d r0 = CadInternalMath.ScaleAndNormalize(linear.Row0, out double l0);
                Vector3d r1 = CadInternalMath.ScaleAndNormalize(linear.Row1, out double l1);
                Vector3d r2 = CadInternalMath.ScaleAndNormalize(linear.Row2, out double l2);
                if (!(l0 > 0.0) || !(l1 > 0.0) || !(l2 > 0.0))
                    return false;
                return r0.Dot(r1.Cross(r2)) < 0.0;
            }

            public Vector3d Apply(Vector3d p) => Linear * p + Translation;
        }

        private sealed class ConvertAbortException : Exception
        {
            public readonly DxfConvertStatus Status;
            public ConvertAbortException(DxfConvertStatus status, string message) : base(message)
            {
                Status = status;
            }
        }

        private sealed class Converter
        {
            private readonly DxfDocument doc;
            private readonly DxfConvertOptions options;
            private readonly CancellationToken cancellationToken;
            private readonly List<PolyLine2d> polyLines2d = new List<PolyLine2d>();
            private readonly List<PolyLine3d> polyLines3d = new List<PolyLine3d>();
            private readonly List<List<Vector2d>> closedLoops = new List<List<Vector2d>>();
            private readonly DMesh3 mesh = new DMesh3(false, false, false, false);
            private readonly Dictionary<CadVec3Key, int> vertexWeld = new Dictionary<CadVec3Key, int>();
            private readonly HashSet<string> activeBlocks = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            private readonly HashSet<string> emptyAnchorBlocks = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            private readonly List<string> warnings = new List<string>();
            private readonly double maxAngleStepRad;
            private readonly int maxSegmentsPerCurve;
            private readonly int splineSamplesPerSpan;
            private Vector3d originOffset;
            private int expandedEntities;
            private int anchorVisits;

            public Converter(DxfDocument doc, DxfConvertOptions options, CancellationToken cancellationToken)
            {
                this.doc = doc;
                this.options = options;
                this.cancellationToken = cancellationToken;
                double stepDeg = (options.MaxAngleStepDeg > 0.0 && CadInternalMath.IsFinite(options.MaxAngleStepDeg))
                    ? Math.Min(options.MaxAngleStepDeg, 90.0)
                    : 15.0;
                maxAngleStepRad = stepDeg * MathUtil.Deg2Rad;
                maxSegmentsPerCurve = Math.Max(4, Math.Min(options.MaxSegmentsPerCurve, 131072));
                splineSamplesPerSpan = Math.Max(1, Math.Min(options.SplineSamplesPerSpan, 1024));
                originOffset = options.OriginOffset;
            }

            public DxfConvertResult Run()
            {
                try {
                    if (options.AutoOriginOffset &&
                        originOffset.x == 0.0 && originOffset.y == 0.0 && originOffset.z == 0.0) {
                        Vector3d? anchor = FindFirstAnchor(doc.Entities, Matrix3d.Identity, Vector3d.Zero, 0, out _, out _);
                        if (anchor.HasValue && CadInternalMath.IsFinite(anchor.Value)) {
                            Vector3d a = anchor.Value;
                            originOffset = new Vector3d(Math.Round(a.x), Math.Round(a.y), Math.Round(a.z));
                        }
                    }

                    var rootXform = new Affine3d(Matrix3d.Identity, -originOffset, false);
                    ProcessEntities(doc.Entities, rootXform, depth: 0);

                    List<GeneralPolygon2d> polygons = BuildNestedPolygons(closedLoops);
                    return new DxfConvertResult(DxfConvertStatus.Ok, originOffset, polyLines2d, polyLines3d, polygons, mesh, warnings, null);
                } catch (ConvertAbortException ex) {
                    return new DxfConvertResult(ex.Status, originOffset, polyLines2d, polyLines3d, new List<GeneralPolygon2d>(), mesh, warnings, ex.Message);
                }
            }

            private Vector3d? FindFirstAnchor(List<DxfEntity> entities, Matrix3d lin, Vector3d trans, int depth, out bool hitLimit, out bool sawCycle)
            {
                hitLimit = false;
                sawCycle = false;
                if (depth > options.MaxBlockNestingDepth) {
                    hitLimit = true;
                    return null;
                }
                int maxVisits = Math.Max(1, options.MaxExpandedEntities);
                for (int i = 0; i < entities.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (++anchorVisits > maxVisits) {
                        hitLimit = true;
                        return null;
                    }
                    DxfEntity e = entities[i];
                    if (e == null) continue;
                    if (e is DxfInsert ins) {
                        if (emptyAnchorBlocks.Contains(ins.BlockName))
                            continue;
                        if (activeBlocks.Contains(ins.BlockName)) {
                            sawCycle = true;
                            continue;
                        }
                        if (!doc.Blocks.TryGetValue(ins.BlockName, out DxfBlock? blk))
                            continue;
                        if (depth >= options.MaxBlockNestingDepth) {
                            hitLimit = true;
                            continue;
                        }
                        activeBlocks.Add(ins.BlockName);
                        bool childHitLimit;
                        bool childSawCycle;
                        Vector3d? found;
                        try {
                            Affine3d child = ComposeInsertTransform(new Affine3d(lin, trans), ins, blk, 0, 0);
                            found = FindFirstAnchor(blk.Entities, child.Linear, child.Translation, depth + 1, out childHitLimit, out childSawCycle);
                        } finally {
                            activeBlocks.Remove(ins.BlockName);
                        }
                        if (found.HasValue) return found;
                        if (childHitLimit) hitLimit = true;
                        if (childSawCycle) sawCycle = true;
                        if (!childHitLimit && !childSawCycle)
                            emptyAnchorBlocks.Add(ins.BlockName);
                        continue;
                    }

                    if (!MatchesLayer(e.Layer))
                        continue;

                    switch (e) {
                        case DxfLine line:
                            return lin * line.Start + trans;
                        case DxfLwPolyline lw when lw.Vertices.Count > 0: {
                            Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(lw.Extrusion);
                            Vector3d p = basis * new Vector3d(lw.Vertices[0].Position.x, lw.Vertices[0].Position.y, lw.Elevation);
                            return lin * p + trans;
                        }
                        case DxfPolyline pl when pl.Vertices.Count > 0: {
                            Vector3d p = pl.Is3D
                                ? pl.Vertices[0]
                                : CadInternalMath.DxfArbitraryAxisBasis(pl.Extrusion) * new Vector3d(pl.Vertices[0].x, pl.Vertices[0].y, pl.Elevation);
                            return lin * p + trans;
                        }
                        case DxfArc arc:
                            return lin * (CadInternalMath.DxfArbitraryAxisBasis(arc.Extrusion) * arc.Center) + trans;
                        case DxfCircle circle:
                            return lin * (CadInternalMath.DxfArbitraryAxisBasis(circle.Extrusion) * circle.Center) + trans;
                        case DxfEllipse ellipse:
                            return lin * ellipse.Center + trans;
                        case DxfSpline spline when spline.ControlPoints.Count > 0:
                            return lin * spline.ControlPoints[0] + trans;
                        case DxfSpline spline when spline.FitPoints.Count > 0:
                            return lin * spline.FitPoints[0] + trans;
                        case Dxf3DFace face:
                            return lin * face.V0 + trans;
                        case DxfSolid solid:
                            return lin * (CadInternalMath.DxfArbitraryAxisBasis(solid.Extrusion) * solid.V0) + trans;
                    }
                }
                return null;
            }

            private void ProcessEntities(List<DxfEntity> entities, Affine3d xform, int depth)
            {
                for (int i = 0; i < entities.Count; ++i) {
                    cancellationToken.ThrowIfCancellationRequested();
                    DxfEntity e = entities[i];
                    if (e == null) continue;

                    if (++expandedEntities > options.MaxExpandedEntities)
                        throw new ConvertAbortException(DxfConvertStatus.LimitExceeded,
                            "Expanded DXF entity count exceeds MaxExpandedEntities (" + options.MaxExpandedEntities + ").");

                    if (e is DxfInsert ins) {
                        ProcessInsert(ins, xform, depth);
                        continue;
                    }

                    if (!MatchesLayer(e.Layer))
                        continue;

                    switch (e) {
                        case DxfLine line:
                            EmitLine(line, xform);
                            break;
                        case DxfLwPolyline lw:
                            EmitLwPolyline(lw, xform);
                            break;
                        case DxfPolyline pl:
                            EmitPolyline(pl, xform);
                            break;
                        case DxfArc arc:
                            EmitArc(arc, xform);
                            break;
                        case DxfCircle circle:
                            EmitCircle(circle, xform);
                            break;
                        case DxfEllipse ellipse:
                            EmitEllipse(ellipse, xform);
                            break;
                        case DxfSpline spline:
                            EmitSpline(spline, xform);
                            break;
                        case Dxf3DFace face:
                            Emit3DFace(face, xform);
                            break;
                        case DxfSolid solid:
                            EmitSolid(solid, xform);
                            break;
                    }
                }
            }

            private bool MatchesLayer(string layer)
            {
                if (options.LayerFilter == null) return true;
                return string.Equals(layer, options.LayerFilter, StringComparison.OrdinalIgnoreCase);
            }

            private void ProcessInsert(DxfInsert ins, Affine3d parentXform, int depth)
            {
                if (string.IsNullOrEmpty(ins.BlockName) || !doc.Blocks.TryGetValue(ins.BlockName, out DxfBlock? block)) {
                    string msg = "Undefined DXF block reference '" + ins.BlockName + "'.";
                    if (options.StrictBlockReferences)
                        throw new ConvertAbortException(DxfConvertStatus.MissingBlock, msg);
                    AddWarning(msg);
                    return;
                }

                if (activeBlocks.Contains(ins.BlockName))
                    throw new ConvertAbortException(DxfConvertStatus.CyclicBlockReference,
                        "Cyclic DXF block reference detected involving block '" + ins.BlockName + "'.");

                if (depth >= options.MaxBlockNestingDepth)
                    throw new ConvertAbortException(DxfConvertStatus.BlockDepthExceeded,
                        "DXF block nesting depth exceeds MaxBlockNestingDepth (" + options.MaxBlockNestingDepth + ") at block '" + ins.BlockName + "'.");

                int cols = Math.Max(1, ins.ColumnCount);
                int rows = Math.Max(1, ins.RowCount);
                if ((long)cols * rows > Math.Max(1, options.MaxExpandedEntities))
                    throw new ConvertAbortException(DxfConvertStatus.LimitExceeded,
                        "INSERT array exceeds MaxExpandedEntities (" + options.MaxExpandedEntities + ").");

                activeBlocks.Add(ins.BlockName);
                try {
                    for (int r = 0; r < rows; ++r) {
                        for (int c = 0; c < cols; ++c) {
                            cancellationToken.ThrowIfCancellationRequested();
                            if (c > 0 || r > 0) {
                                if (++expandedEntities > options.MaxExpandedEntities)
                                    throw new ConvertAbortException(DxfConvertStatus.LimitExceeded,
                                        "Expanded DXF entity count exceeds MaxExpandedEntities (" + options.MaxExpandedEntities + ").");
                            }
                            Affine3d childXform = ComposeInsertTransform(parentXform, ins, block, c, r);
                            ProcessEntities(block.Entities, childXform, depth + 1);
                        }
                    }
                } finally {
                    activeBlocks.Remove(ins.BlockName);
                }
            }

            private static Affine3d ComposeInsertTransform(Affine3d parent, DxfInsert ins, DxfBlock block, int col, int row)
            {
                Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(ins.Extrusion);
                CadInternalMath.SinCosDeg(ins.RotationDeg, out double sin, out double cos);
                var rz = new Matrix3d(
                    cos, -sin, 0.0,
                    sin, cos, 0.0,
                    0.0, 0.0, 1.0);
                var scale = new Matrix3d(ins.Scale.x, ins.Scale.y, ins.Scale.z);
                Matrix3d rs = rz * scale;
                Matrix3d localLinear = basis * rs;
                Vector3d arrayOffset = rz * new Vector3d(col * ins.ColumnSpacing, row * ins.RowSpacing, 0.0);
                Vector3d localTrans = basis * (ins.Position + arrayOffset) - localLinear * block.BasePoint;
                bool flips = parent.FlipsOrientation ^ ((ins.Scale.x < 0.0) ^ (ins.Scale.y < 0.0) ^ (ins.Scale.z < 0.0));
                return new Affine3d(parent.Linear * localLinear, parent.Linear * localTrans + parent.Translation, flips);
            }

            private void EmitLine(DxfLine line, Affine3d xform)
            {
                Vector3d a = xform.Apply(line.Start);
                Vector3d b = xform.Apply(line.End);
                ValidateFinite(a, "LINE start");
                ValidateFinite(b, "LINE end");
                polyLines3d.Add(new PolyLine3d(new[] { a, b }));
                polyLines2d.Add(new PolyLine2d(new[] { a.xy, b.xy }));
            }

            private void EmitLwPolyline(DxfLwPolyline lw, Affine3d xform)
            {
                int n = lw.Vertices.Count;
                if (n == 0) return;

                Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(lw.Extrusion);
                var ocsPts = new List<Vector2d>(n);
                int segCount = lw.IsClosed ? n : Math.Max(0, n - 1);

                ocsPts.Add(lw.Vertices[0].Position);
                for (int i = 0; i < segCount; ++i) {
                    Vector2d p0 = lw.Vertices[i].Position;
                    Vector2d p1 = lw.Vertices[(i + 1) % n].Position;
                    double bulge = lw.Vertices[i].Bulge;
                    AppendBulgeArc2d(ocsPts, p0, p1, bulge);
                }

                bool emitClosedLoop = lw.IsClosed && ocsPts.Count > 1;
                if (emitClosedLoop) {
                    // Remove trailing duplicate equal to start so closedLoops holds distinct loop vertices.
                    Vector2d first = ocsPts[0];
                    Vector2d last = ocsPts[ocsPts.Count - 1];
                    if (first.x == last.x && first.y == last.y)
                        ocsPts.RemoveAt(ocsPts.Count - 1);
                }

                var pts3 = new Vector3d[emitClosedLoop ? ocsPts.Count + 1 : ocsPts.Count];
                var pts2 = new Vector2d[pts3.Length];
                for (int i = 0; i < ocsPts.Count; ++i) {
                    Vector3d world = xform.Apply(basis * new Vector3d(ocsPts[i].x, ocsPts[i].y, lw.Elevation));
                    ValidateFinite(world, "LWPOLYLINE vertex");
                    pts3[i] = world;
                    pts2[i] = world.xy;
                }
                if (emitClosedLoop) {
                    pts3[pts3.Length - 1] = pts3[0];
                    pts2[pts2.Length - 1] = pts2[0];
                    var loop = new List<Vector2d>(ocsPts.Count);
                    for (int i = 0; i < ocsPts.Count; ++i)
                        loop.Add(pts2[i]);
                    closedLoops.Add(loop);
                }

                polyLines3d.Add(new PolyLine3d(pts3));
                polyLines2d.Add(new PolyLine2d(pts2));
            }

            private void EmitPolyline(DxfPolyline pl, Affine3d xform)
            {
                int n = pl.Vertices.Count;
                if (n == 0) return;

                if (pl.Is3D) {
                    int outCount = pl.IsClosed ? n + 1 : n;
                    var pts3 = new Vector3d[outCount];
                    var pts2 = new Vector2d[outCount];
                    for (int i = 0; i < n; ++i) {
                        Vector3d p = xform.Apply(pl.Vertices[i]);
                        ValidateFinite(p, "POLYLINE vertex");
                        pts3[i] = p;
                        pts2[i] = p.xy;
                    }
                    if (pl.IsClosed) {
                        pts3[n] = pts3[0];
                        pts2[n] = pts2[0];
                    }
                    polyLines3d.Add(new PolyLine3d(pts3));
                    polyLines2d.Add(new PolyLine2d(pts2));
                    return;
                }

                Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(pl.Extrusion);
                var ocsPts = new List<Vector2d>(n);
                int segCount = pl.IsClosed ? n : Math.Max(0, n - 1);
                ocsPts.Add(pl.Vertices[0].xy);
                for (int i = 0; i < segCount; ++i) {
                    Vector2d p0 = pl.Vertices[i].xy;
                    Vector2d p1 = pl.Vertices[(i + 1) % n].xy;
                    double bulge = i < pl.Bulges.Count ? pl.Bulges[i] : 0.0;
                    AppendBulgeArc2d(ocsPts, p0, p1, bulge);
                }

                bool emitClosedLoop = pl.IsClosed && ocsPts.Count > 1;
                if (emitClosedLoop) {
                    Vector2d first = ocsPts[0];
                    Vector2d last = ocsPts[ocsPts.Count - 1];
                    if (first.x == last.x && first.y == last.y)
                        ocsPts.RemoveAt(ocsPts.Count - 1);
                }

                var out3 = new Vector3d[emitClosedLoop ? ocsPts.Count + 1 : ocsPts.Count];
                var out2 = new Vector2d[out3.Length];
                for (int i = 0; i < ocsPts.Count; ++i) {
                    Vector3d p = xform.Apply(basis * new Vector3d(ocsPts[i].x, ocsPts[i].y, pl.Elevation));
                    ValidateFinite(p, "POLYLINE vertex");
                    out3[i] = p;
                    out2[i] = p.xy;
                }
                if (emitClosedLoop) {
                    out3[out3.Length - 1] = out3[0];
                    out2[out2.Length - 1] = out2[0];
                    var loop = new List<Vector2d>(ocsPts.Count);
                    for (int i = 0; i < ocsPts.Count; ++i) loop.Add(out2[i]);
                    closedLoops.Add(loop);
                }

                polyLines3d.Add(new PolyLine3d(out3));
                polyLines2d.Add(new PolyLine2d(out2));
            }

            private void EmitArc(DxfArc arc, Affine3d xform)
            {
                if (!(arc.Radius > 0.0) || !CadInternalMath.IsFinite(arc.Radius)) {
                    AddWarning("Skipped ARC with non-positive or non-finite radius.");
                    return;
                }
                double start = arc.StartAngleDeg;
                double sweep = (arc.EndAngleDeg - arc.StartAngleDeg) % 360.0;
                if (sweep <= 0.0) sweep += 360.0;
                double sweepRad = sweep * MathUtil.Deg2Rad;
                int segs = ComputeArcSegments(arc.Radius, Math.Abs(sweepRad));

                Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(arc.Extrusion);
                var pts3 = new Vector3d[segs + 1];
                var pts2 = new Vector2d[segs + 1];
                for (int i = 0; i <= segs; ++i) {
                    double angleDeg = (i == segs) ? (start + sweep) : (start + sweep * ((double)i / segs));
                    CadInternalMath.SinCosDeg(angleDeg, out double s, out double c);
                    Vector3d ocs = new Vector3d(arc.Center.x + arc.Radius * c, arc.Center.y + arc.Radius * s, arc.Center.z);
                    Vector3d p = xform.Apply(basis * ocs);
                    ValidateFinite(p, "ARC point");
                    pts3[i] = p;
                    pts2[i] = p.xy;
                }
                polyLines3d.Add(new PolyLine3d(pts3));
                polyLines2d.Add(new PolyLine2d(pts2));
            }

            private void EmitCircle(DxfCircle circle, Affine3d xform)
            {
                if (!(circle.Radius > 0.0) || !CadInternalMath.IsFinite(circle.Radius)) {
                    AddWarning("Skipped CIRCLE with non-positive or non-finite radius.");
                    return;
                }
                int segs = Math.Max(4, ComputeArcSegments(circle.Radius, MathUtil.TwoPI));
                Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(circle.Extrusion);

                var pts3 = new Vector3d[segs + 1];
                var pts2 = new Vector2d[segs + 1];
                var loop = new List<Vector2d>(segs);
                for (int i = 0; i < segs; ++i) {
                    double angleDeg = 360.0 * ((double)i / segs);
                    CadInternalMath.SinCosDeg(angleDeg, out double s, out double c);
                    Vector3d ocs = new Vector3d(circle.Center.x + circle.Radius * c, circle.Center.y + circle.Radius * s, circle.Center.z);
                    Vector3d p = xform.Apply(basis * ocs);
                    ValidateFinite(p, "CIRCLE point");
                    pts3[i] = p;
                    pts2[i] = p.xy;
                    loop.Add(p.xy);
                }
                pts3[segs] = pts3[0];
                pts2[segs] = pts2[0];

                polyLines3d.Add(new PolyLine3d(pts3));
                polyLines2d.Add(new PolyLine2d(pts2));
                closedLoops.Add(loop);
            }

            private void EmitEllipse(DxfEllipse ellipse, Affine3d xform)
            {
                Vector3d[]? worldPts = SampleEllipse(ellipse, maxAngleStepRad, maxSegmentsPerCurve, options.ChordTolerance, out bool isClosed, out string? skipReason);
                if (worldPts == null) {
                    if (skipReason != null)
                        AddWarning("Skipped " + skipReason + ".");
                    return;
                }

                int count = worldPts.Length;
                var pts3 = new Vector3d[isClosed ? count + 1 : count];
                var pts2 = new Vector2d[pts3.Length];
                var loop = isClosed ? new List<Vector2d>(count) : null;
                for (int i = 0; i < count; ++i) {
                    Vector3d p = xform.Apply(worldPts[i]);
                    ValidateFinite(p, "ELLIPSE point");
                    pts3[i] = p;
                    pts2[i] = p.xy;
                    if (loop != null) loop.Add(p.xy);
                }
                if (isClosed) {
                    pts3[count] = pts3[0];
                    pts2[count] = pts2[0];
                    closedLoops.Add(loop!);
                }

                polyLines3d.Add(new PolyLine3d(pts3));
                polyLines2d.Add(new PolyLine2d(pts2));
            }

            private void EmitSpline(DxfSpline spline, Affine3d xform)
            {
                List<Vector3d>? rawPts = SampleSpline(spline, splineSamplesPerSpan, out bool usedFitPointsOnly, out string? skipReason);
                if (rawPts == null) {
                    if (skipReason != null)
                        AddWarning("Skipped SPLINE with " + skipReason + ".");
                    return;
                }
                if (usedFitPointsOnly)
                    AddWarning("SPLINE has fit points only (no control points/knots); emitted polyline through fit points.");
                EmitPointList(rawPts, spline.IsClosed, xform);
            }

            private void EmitPointList(List<Vector3d> pts, bool isClosed, Affine3d xform)
            {
                var transformed = new List<Vector3d>(pts.Count);
                for (int i = 0; i < pts.Count; ++i)
                    transformed.Add(xform.Apply(pts[i]));
                EmitPointList(transformed, isClosed);
            }

            private void EmitPointList(List<Vector3d> pts, bool isClosed)
            {
                if (pts.Count == 0) return;
                for (int i = 0; i < pts.Count; ++i)
                    ValidateFinite(pts[i], "SPLINE point");

                bool appendClose = isClosed && pts.Count >= 2 &&
                    (pts[pts.Count - 1].x != pts[0].x || pts[pts.Count - 1].y != pts[0].y || pts[pts.Count - 1].z != pts[0].z);
                int outCount = appendClose ? pts.Count + 1 : pts.Count;

                var pts3 = new Vector3d[outCount];
                var pts2 = new Vector2d[outCount];
                for (int i = 0; i < pts.Count; ++i) {
                    pts3[i] = pts[i];
                    pts2[i] = pts[i].xy;
                }
                if (appendClose) {
                    pts3[outCount - 1] = pts3[0];
                    pts2[outCount - 1] = pts2[0];
                }
                polyLines3d.Add(new PolyLine3d(pts3));
                polyLines2d.Add(new PolyLine2d(pts2));

                if (isClosed && pts.Count >= 3) {
                    var loop = new List<Vector2d>(pts.Count);
                    for (int i = 0; i < pts.Count; ++i) loop.Add(pts2[i]);
                    closedLoops.Add(loop);
                }
            }

            private void Emit3DFace(Dxf3DFace face, Affine3d xform)
            {
                Vector3d v0 = xform.Apply(face.V0);
                Vector3d v1 = xform.Apply(face.V1);
                Vector3d v2 = xform.Apply(face.V2);
                ValidateFinite(v0, "3DFACE V0");
                ValidateFinite(v1, "3DFACE V1");
                ValidateFinite(v2, "3DFACE V2");

                if (xform.FlipsOrientation) {
                    if (face.IsQuad) {
                        Vector3d v3 = xform.Apply(face.V3);
                        ValidateFinite(v3, "3DFACE V3");
                        AppendMeshTriangle(v0, v2, v1);
                        AppendMeshTriangle(v0, v3, v2);
                    } else {
                        AppendMeshTriangle(v0, v2, v1);
                    }
                } else {
                    if (face.IsQuad) {
                        Vector3d v3 = xform.Apply(face.V3);
                        ValidateFinite(v3, "3DFACE V3");
                        AppendMeshTriangle(v0, v1, v2);
                        AppendMeshTriangle(v0, v2, v3);
                    } else {
                        AppendMeshTriangle(v0, v1, v2);
                    }
                }
            }

            private void EmitSolid(DxfSolid solid, Affine3d xform)
            {
                Matrix3d basis = CadInternalMath.DxfArbitraryAxisBasis(solid.Extrusion);
                Vector3d v0 = xform.Apply(basis * solid.V0);
                Vector3d v1 = xform.Apply(basis * solid.V1);
                Vector3d v2 = xform.Apply(basis * solid.V2);
                ValidateFinite(v0, "SOLID V0");
                ValidateFinite(v1, "SOLID V1");
                ValidateFinite(v2, "SOLID V2");

                // DXF SOLID stores quad vertices in Z-order (V0, V1, V2, V3) whose cyclic perimeter is (V0, V1, V3, V2).
                if (solid.IsQuad) {
                    Vector3d v3 = xform.Apply(basis * solid.V3);
                    ValidateFinite(v3, "SOLID V3");
                    if (xform.FlipsOrientation) {
                        AppendMeshTriangle(v0, v3, v1);
                        AppendMeshTriangle(v0, v2, v3);
                    } else {
                        AppendMeshTriangle(v0, v1, v3);
                        AppendMeshTriangle(v0, v3, v2);
                    }
                } else {
                    if (xform.FlipsOrientation)
                        AppendMeshTriangle(v0, v2, v1);
                    else
                        AppendMeshTriangle(v0, v1, v2);
                }
            }

            private int GetOrAddWeldedVertex(Vector3d p)
            {
                Vector3d norm = CadInternalMath.NormalizeZero(p);
                var key = new CadVec3Key(norm);
                if (vertexWeld.TryGetValue(key, out int vid))
                    return vid;
                vid = mesh.AppendVertex(norm);
                vertexWeld[key] = vid;
                return vid;
            }

            private void AppendMeshTriangle(Vector3d p0, Vector3d p1, Vector3d p2)
            {
                int v0 = GetOrAddWeldedVertex(p0);
                int v1 = GetOrAddWeldedVertex(p1);
                int v2 = GetOrAddWeldedVertex(p2);
                if (v0 == v1 || v1 == v2 || v0 == v2)
                    return;

                int tid = mesh.AppendTriangle(v0, v1, v2);
                if (tid >= 0)
                    return;

                // Preserve geometry without dropping triangles if a face touches an edge non-manifoldly.
                int u0 = mesh.AppendVertex(CadInternalMath.NormalizeZero(p0));
                int u1 = mesh.AppendVertex(CadInternalMath.NormalizeZero(p1));
                int u2 = mesh.AppendVertex(CadInternalMath.NormalizeZero(p2));
                mesh.AppendTriangle(u0, u1, u2);
                AddWarning("Detached triangle vertices due to non-manifold or duplicate edge in DXF face soup.");
            }

            private void AppendBulgeArc2d(List<Vector2d> dest, Vector2d p0, Vector2d p1, double bulge)
            {
                if (bulge == 0.0 || !CadInternalMath.IsFinite(bulge) || Math.Abs(bulge) < 1e-12) {
                    dest.Add(p1);
                    return;
                }

                double dx = p1.x - p0.x;
                double dy = p1.y - p0.y;
                if (dx == 0.0 && dy == 0.0)
                    return;
                if (!CadInternalMath.IsFinite(dx) || !CadInternalMath.IsFinite(dy)) {
                    dest.Add(p1);
                    return;
                }

                double maxD = Math.Max(Math.Abs(dx), Math.Abs(dy));
                int dExp = CadInternalMath.ExtractExp2(maxD);
                double sdx, sdy;
                if (dExp >= -1022 && dExp <= 1022) {
                    double ds = CadInternalMath.Pow2(-dExp);
                    sdx = dx * ds;
                    sdy = dy * ds;
                } else {
                    int s1 = dExp > 0 ? -512 : 512;
                    int s2 = -dExp - s1;
                    double f1 = CadInternalMath.Pow2(s1);
                    double f2 = CadInternalMath.Pow2(s2);
                    sdx = (dx * f1) * f2;
                    sdy = (dy * f1) * f2;
                }

                double sChord = Math.Sqrt(sdx * sdx + sdy * sdy);
                if (!(sChord > 0.0) || !CadInternalMath.IsFinite(sChord)) {
                    dest.Add(p1);
                    return;
                }

                double absBulge = Math.Abs(bulge);
                double theta = 4.0 * Math.Atan(bulge);
                double factor = absBulge + 1.0 / absBulge;
                double rScaled = 0.25 * sChord * factor;
                if (!(rScaled > 0.0) || !CadInternalMath.IsFinite(rScaled)) {
                    dest.Add(p1);
                    return;
                }

                // True world radius used only for ChordTolerance; huge radii may stay safe via scaled fallback.
                double radius = (dExp >= -1022 && dExp <= 1022)
                    ? rScaled * CadInternalMath.Pow2(dExp)
                    : (rScaled * CadInternalMath.Pow2(dExp > 0 ? 512 : -512)) * CadInternalMath.Pow2(dExp - (dExp > 0 ? 512 : -512));

                // Center offset relative to p0 in scaled units avoids cancellation at 2^+-540 and huge |bulge|.
                double perpX = -sdy / sChord;
                double perpY = sdx / sChord;
                double sh = 0.25 * sChord * (1.0 / bulge - bulge);
                double vx = 0.5 * sdx + sh * perpX;
                double vy = 0.5 * sdy + sh * perpY;
                if (!CadInternalMath.IsFinite(vx) || !CadInternalMath.IsFinite(vy)) {
                    dest.Add(p1);
                    return;
                }

                // For extreme |bulge| where radius >> chord, evaluate chord points cleanly without losing precision.
                if (absBulge > 1e8 && !CadInternalMath.IsFinite(radius)) {
                    dest.Add(p1);
                    return;
                }

                int segs = ComputeArcSegments(CadInternalMath.IsFinite(radius) ? radius : 0.0, Math.Abs(theta));
                var arcPts = new Vector2d[Math.Max(0, segs - 1)];
                double invScale1 = (dExp >= -1022 && dExp <= 1022) ? CadInternalMath.Pow2(dExp) : CadInternalMath.Pow2(dExp > 0 ? 512 : -512);
                double invScale2 = (dExp >= -1022 && dExp <= 1022) ? 1.0 : CadInternalMath.Pow2(dExp - (dExp > 0 ? 512 : -512));
                bool useTwoStep = !(dExp >= -1022 && dExp <= 1022);

                for (int i = 1; i < segs; ++i) {
                    double phi = theta * ((double)i / segs);
                    double sinHalf = Math.Sin(0.5 * phi);
                    double oneMinusCos = 2.0 * sinHalf * sinHalf;
                    double sinPhi = Math.Sin(phi);
                    // P(phi) = p0 + (I - R(phi)) * (center - p0).
                    double sdpX = oneMinusCos * vx + sinPhi * vy;
                    double sdpY = -sinPhi * vx + oneMinusCos * vy;
                    double dpX = useTwoStep ? (sdpX * invScale1) * invScale2 : sdpX * invScale1;
                    double dpY = useTwoStep ? (sdpY * invScale1) * invScale2 : sdpY * invScale1;
                    Vector2d pt = new Vector2d(p0.x + dpX, p0.y + dpY);
                    if (!CadInternalMath.IsFinite(pt)) {
                        dest.Add(p1);
                        return;
                    }
                    arcPts[i - 1] = pt;
                }
                for (int i = 0; i < arcPts.Length; ++i)
                    dest.Add(arcPts[i]);
                dest.Add(p1);
            }

            private int ComputeArcSegments(double radius, double absSweepRad)
            {
                return ComputeArcSegmentsCore(radius, absSweepRad, maxAngleStepRad, maxSegmentsPerCurve, options.ChordTolerance);
            }

            private List<GeneralPolygon2d> BuildNestedPolygons(List<List<Vector2d>> rawLoops)
            {
                var cleaned = new List<List<Vector2d>>(rawLoops.Count);
                var areas = new List<(double mant, int exp)>(rawLoops.Count);
                var isClockwise = new List<bool>(rawLoops.Count);
                var bounds = new List<AxisAlignedBox2d>(rawLoops.Count);

                for (int i = 0; i < rawLoops.Count; ++i) {
                    var src = rawLoops[i];
                    var dst = new List<Vector2d>(src.Count);
                    for (int k = 0; k < src.Count; ++k) {
                        Vector2d pt = CadInternalMath.NormalizeZero(src[k]);
                        if (dst.Count == 0 || pt.x != dst[dst.Count - 1].x || pt.y != dst[dst.Count - 1].y)
                            dst.Add(pt);
                    }
                    if (dst.Count > 1 && dst[dst.Count - 1].x == dst[0].x && dst[dst.Count - 1].y == dst[0].y)
                        dst.RemoveAt(dst.Count - 1);
                    if (dst.Count < 3)
                        continue;

                    if (!CadInternalMath.TryComputeScaledSignedArea2d(dst, out double signedMant, out int areaExp)) {
                        AddWarning("Skipped zero-area closed DXF loop during polygon nesting.");
                        continue;
                    }

                    AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
                    for (int k = 0; k < dst.Count; ++k)
                        box.Contain(dst[k]);

                    cleaned.Add(dst);
                    areas.Add((Math.Abs(signedMant), areaExp));
                    isClockwise.Add(signedMant < 0.0);
                    bounds.Add(box);
                }

                int m = cleaned.Count;
                if (m == 0)
                    return new List<GeneralPolygon2d>();

                var order = new int[m];
                for (int i = 0; i < m; ++i) order[i] = i;
                Array.Sort(order, (a, b) => {
                    int cmp = CadInternalMath.CompareScaledArea(areas[b], areas[a]);
                    return cmp != 0 ? cmp : a.CompareTo(b);
                });

                var parent = new int[m];
                var depth = new int[m];
                for (int i = 0; i < m; ++i) parent[i] = -1;

                for (int oi = 0; oi < m; ++oi) {
                    cancellationToken.ThrowIfCancellationRequested();
                    int idx = order[oi];
                    // Walk already-placed loops from smallest enclosing area up to find immediate parent.
                    for (int oj = oi - 1; oj >= 0; --oj) {
                        int cand = order[oj];
                        if (CadInternalMath.CompareScaledArea(areas[cand], areas[idx]) <= 0) continue;
                        // Non-strict inclusive AABB check allows holes touching the outer bounding box (e.g. inscribed diamond).
                        if (bounds[cand].Min.x > bounds[idx].Min.x || bounds[cand].Max.x < bounds[idx].Max.x ||
                            bounds[cand].Min.y > bounds[idx].Min.y || bounds[cand].Max.y < bounds[idx].Max.y)
                            continue;
                        if (IsLoopInsideLoop(cleaned[idx], cleaned[cand])) {
                            parent[idx] = cand;
                            depth[idx] = depth[cand] + 1;
                            break;
                        }
                    }
                }

                var result = new List<GeneralPolygon2d>();
                var outerMap = new Dictionary<int, GeneralPolygon2d>();
                for (int oi = 0; oi < m; ++oi) {
                    int idx = order[oi];
                    if ((depth[idx] & 1) == 0) {
                        var poly = new Polygon2d(cleaned[idx]);
                        if (isClockwise[idx]) poly.Reverse();
                        var gp = new GeneralPolygon2d(poly);
                        outerMap[idx] = gp;
                        result.Add(gp);
                    }
                }
                for (int oi = 0; oi < m; ++oi) {
                    int idx = order[oi];
                    if ((depth[idx] & 1) == 1) {
                        int pIdx = parent[idx];
                        if (pIdx >= 0 && outerMap.TryGetValue(pIdx, out GeneralPolygon2d? owner)) {
                            var hole = new Polygon2d(cleaned[idx]);
                            if (!isClockwise[idx]) hole.Reverse();
                            // bCheckOrientation:false avoids unscaled Polygon2d.IsClockwise overflow/underflow at 2^+-540.
                            owner.AddHole(hole, bCheckContainment: false, bCheckOrientation: false);
                        }
                    }
                }
                return result;
            }

            private static bool IsLoopInsideLoop(List<Vector2d> inner, List<Vector2d> outer)
            {
                const double limit = 1e60;
                double maxCoord = 0.0;
                for (int i = 0; i < outer.Count; ++i)
                    maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(outer[i].x), Math.Abs(outer[i].y)));
                for (int i = 0; i < inner.Count; ++i)
                    maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(inner[i].x), Math.Abs(inner[i].y)));

                bool shift = maxCoord > limit;
                Vector2d origin = outer[0];
                double scale = 1.0;
                bool useShiftOnly = shift;
                if (shift) {
                    for (int i = 0; i < outer.Count; ++i) {
                        Vector2d d = outer[i] - origin;
                        if (!CadInternalMath.IsFinite(d) || Math.Abs(d.x) > limit || Math.Abs(d.y) > limit) {
                            useShiftOnly = false;
                            break;
                        }
                    }
                    if (useShiftOnly) {
                        for (int i = 0; i < inner.Count; ++i) {
                            Vector2d d = inner[i] - origin;
                            if (!CadInternalMath.IsFinite(d) || Math.Abs(d.x) > limit || Math.Abs(d.y) > limit) {
                                useShiftOnly = false;
                                break;
                            }
                        }
                    }
                    if (!useShiftOnly)
                        scale = CadInternalMath.Pow2Inv(maxCoord);
                }

                IReadOnlyList<Vector2d> outerPts;
                if (!shift) {
                    outerPts = outer;
                } else {
                    var shifted = new List<Vector2d>(outer.Count);
                    for (int i = 0; i < outer.Count; ++i)
                        shifted.Add(useShiftOnly ? (outer[i] - origin) : new Vector2d(outer[i].x * scale, outer[i].y * scale));
                    outerPts = shifted;
                }

                for (int i = 0; i < inner.Count; ++i) {
                    Vector2d p = !shift ? inner[i]
                        : useShiftOnly ? (inner[i] - origin)
                        : new Vector2d(inner[i].x * scale, inner[i].y * scale);
                    int verdict = CadInternalMath.ExactPointInPolygon2d(p, outerPts);
                    if (verdict != 0)
                        return verdict > 0;
                }
                for (int i = 0; i < inner.Count; ++i) {
                    Vector2d a = inner[i];
                    Vector2d b = inner[(i + 1) % inner.Count];
                    Vector2d p;
                    if (!shift) {
                        p = new Vector2d(0.5 * a.x + 0.5 * b.x, 0.5 * a.y + 0.5 * b.y);
                    } else if (useShiftOnly) {
                        Vector2d sa = a - origin;
                        Vector2d sb = b - origin;
                        p = new Vector2d(0.5 * sa.x + 0.5 * sb.x, 0.5 * sa.y + 0.5 * sb.y);
                    } else {
                        Vector2d sa = new Vector2d(a.x * scale, a.y * scale);
                        Vector2d sb = new Vector2d(b.x * scale, b.y * scale);
                        p = new Vector2d(0.5 * sa.x + 0.5 * sb.x, 0.5 * sa.y + 0.5 * sb.y);
                    }
                    int verdict = CadInternalMath.ExactPointInPolygon2d(p, outerPts);
                    if (verdict != 0)
                        return verdict > 0;
                }
                return false;
            }

            private static void ValidateFinite(Vector3d p, string label)
            {
                if (!CadInternalMath.IsFinite(p))
                    throw new ConvertAbortException(DxfConvertStatus.InvalidGeometry, "Non-finite coordinate encountered in " + label + ".");
            }

            private void AddWarning(string message)
            {
                if (warnings.Count < 1000)
                    warnings.Add(message);
            }
        }
    }
}

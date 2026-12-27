// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Threading;
using g3.CoreMathPort;
using gs;

namespace g3
{
    /// <summary> Frame propagation mode along the rail of <see cref="RailSweepGenerator"/>. </summary>
    public enum RailFrameMode
    {
        /// <summary> Double-reflection Rotation Minimizing Frames (Wang et al. 2008); free of Frenet 180-degree flips. </summary>
        RotationMinimizing = 0,
        /// <summary> Aligns profile +Y with a fixed reference up vector (falls back to RMF where tangent is parallel to up). </summary>
        FixedUpVector = 1,
        /// <summary> Aligns profile +X toward a companion guide curve sampled at each rail station. </summary>
        GuideCurve = 2
    }

    /// <summary> Completion or refusal status of <see cref="RailSweepGenerator"/>. </summary>
    public enum RailSweepStatus
    {
        /// <summary> Sweep mesh generated successfully (and passed cleanliness verification when <see cref="RailSweepGenerator.VerifyClean"/> is true). </summary>
        Success = 0,
        /// <summary> Profile, rail, guide curve, frame options, or scale/twist callback returned invalid input. </summary>
        InvalidInput = 1,
        /// <summary> End-cap constrained Delaunay triangulation or wall triangle insertion failed. </summary>
        TriangulationFailed = 2,
        /// <summary> Output mesh failed <see cref="MeshRobustRepair.NotCleanReason(DMesh3, bool)"/> verification. </summary>
        NotClean = 3,
        /// <summary> Operation was cancelled via <see cref="RailSweepGenerator.Cancel"/>. </summary>
        Cancelled = 4
    }

    /// <summary> Double-precision orthonormal frame along a swept rail station. </summary>
    public readonly struct RailFrame
    {
        /// <summary> Station position on the 3D rail. </summary>
        public Vector3d Origin { get; }
        /// <summary> Profile +X axis (unit vector). </summary>
        public Vector3d Normal { get; }
        /// <summary> Profile +Y axis (unit vector, <c>Tangent x Normal</c>). </summary>
        public Vector3d Binormal { get; }
        /// <summary> Rail tangent (+Z) axis (unit vector). </summary>
        public Vector3d Tangent { get; }

        /// <summary> Constructs an orthonormal rail frame. </summary>
        public RailFrame(Vector3d origin, Vector3d normal, Vector3d binormal, Vector3d tangent)
        {
            Origin = origin;
            Normal = normal;
            Binormal = binormal;
            Tangent = tangent;
        }
    }

    /// <summary> Result produced by <see cref="RailSweepGenerator.Compute"/>. </summary>
    public sealed class RailSweepResult
    {
        /// <summary> Completion or failure status. </summary>
        public RailSweepStatus Status { get; }

        /// <summary> True iff <see cref="Status"/> is <see cref="RailSweepStatus.Success"/>. </summary>
        public bool Ok => Status == RailSweepStatus.Success;

        /// <summary> Human-readable diagnostic message (empty on success). </summary>
        public string Error { get; }

        /// <summary> Swept <see cref="DMesh3"/> on success (or inspecting mesh on <see cref="RailSweepStatus.NotClean"/>); null on earlier failure. </summary>
        public DMesh3? Mesh { get; }

        /// <summary> Orthonormal frames computed at each rail station. </summary>
        public IReadOnlyList<RailFrame> Frames { get; }

        /// <summary> Number of unique rail stations swept. </summary>
        public int RailSampleCount { get; }

        /// <summary> Total Euclidean arc length of the swept rail polyline. </summary>
        public double TotalRailLength { get; }

        /// <summary> Residual end-to-start RMF twist angle in radians on closed loops before loop-twist closure. </summary>
        public double ResidualLoopTwistRadians { get; }

        /// <summary> Cleanliness failure reason returned by <see cref="MeshRobustRepair.NotCleanReason(DMesh3, bool)"/> when <see cref="RailSweepGenerator.VerifyClean"/> is enabled. </summary>
        public string NotCleanReason { get; }

        internal RailSweepResult(
            RailSweepStatus status,
            string error,
            DMesh3? mesh,
            IReadOnlyList<RailFrame> frames,
            int railSampleCount,
            double totalRailLength,
            double residualLoopTwistRadians,
            string notCleanReason)
        {
            Status = status;
            Error = error ?? "";
            Mesh = mesh;
            Frames = frames;
            RailSampleCount = railSampleCount;
            TotalRailLength = totalRailLength;
            ResidualLoopTwistRadians = residualLoopTwistRadians;
            NotCleanReason = notCleanReason ?? "";
        }

        internal static RailSweepResult Failed(RailSweepStatus status, string error)
        {
            return new RailSweepResult(status, error, null, Array.Empty<RailFrame>(), 0, 0.0, 0.0, "");
        }
    }

    /// <summary>
    /// Sweeps a 2D <see cref="GeneralPolygon2d"/> (supporting non-convex outer rings and interior holes) along a
    /// 3D rail polyline or spline using double-reflection Rotation Minimizing Frames (Wang et al. 2008),
    /// fixed-up, or guide-curve framing, with watertight locked-boundary end caps via <see cref="ConstrainedDelaunayMesh2"/>.
    /// Guarantees outward-consistent winding, continuous normalized UVs guarded against float overflow,
    /// deterministic output, clean instance reuse, and power-of-two scale invariance.
    /// </summary>
    public sealed class RailSweepGenerator
    {
        /// <summary> Triangle group ID for outer swept walls. </summary>
        public const int WallGroupId = 1;

        /// <summary> Triangle group ID for interior hole swept walls. </summary>
        public const int HoleWallGroupId = 2;

        /// <summary> Triangle group ID for the start end cap. </summary>
        public const int StartCapGroupId = 3;

        /// <summary> Triangle group ID for the end end cap. </summary>
        public const int EndCapGroupId = 4;

        /// <summary> 2D cross-section profile (non-convex outer ring and optional holes; never mutated). </summary>
        public GeneralPolygon2d? Profile;

        /// <summary> 3D rail vertices. </summary>
        public IReadOnlyList<Vector3d>? RailPoints;

        /// <summary> True to close the rail into a seamless loop (caps are skipped when closed). </summary>
        public bool ClosedLoop = false;

        /// <summary> Frame transport mode along the rail. </summary>
        public RailFrameMode FrameMode = RailFrameMode.RotationMinimizing;

        /// <summary> Reference up vector used when <see cref="FrameMode"/> is <see cref="RailFrameMode.FixedUpVector"/>. </summary>
        public Vector3d UpVector = Vector3d.AxisZ;

        /// <summary>
        /// Optional initial profile +X normal direction (projected orthogonal to the starting tangent).
        /// Overrides station 0 across all frame modes; in <see cref="RailFrameMode.FixedUpVector"/> and
        /// <see cref="RailFrameMode.GuideCurve"/> modes, stations 1..m-1 follow <see cref="UpVector"/> / <see cref="GuidePoints"/>.
        /// </summary>
        public Vector3d? InitialNormal = null;

        /// <summary> Companion guide-curve positions used when <see cref="FrameMode"/> is <see cref="RailFrameMode.GuideCurve"/>. </summary>
        public IReadOnlyList<Vector3d>? GuidePoints = null;

        /// <summary> Smoothly distributes residual end-to-start RMF twist across closed loops so the seam matches. </summary>
        public bool CloseLoopTwist = true;

        /// <summary> Optional twist law mapping normalized rail arc length s in [0, 1] to radians. </summary>
        public Func<double, double>? TwistRadiansF = null;

        /// <summary> Optional uniform scale law mapping normalized rail arc length s in [0, 1] to a positive finite factor. </summary>
        public Func<double, double>? ScaleF = null;

        /// <summary> Optional anisotropic (x, y) scale law mapping normalized rail arc length s in [0, 1] to positive finite factors. </summary>
        public Func<double, Vector2d>? Scale2DF = null;

        /// <summary> Caps open rails with watertight constrained Delaunay end caps (ignored for closed loops). </summary>
        public bool Capped = true;

        /// <summary> Computes smooth area-weighted unit vertex normals when true; omits vertex normals when false to keep topology watertight. </summary>
        public bool SmoothNormals = true;

        /// <summary>
        /// Writes continuous normalized arc-length vertex UVs (always finite and bounded in [0, 1]).
        /// Closed rings and closed loops share seam vertices without duplication, so the closing quad wraps back to u = 0 / v = 0.
        /// </summary>
        public bool EnableUVs = true;

        /// <summary>
        /// Runs <see cref="MeshRobustRepair.NotCleanReason(DMesh3, bool)"/> on the output mesh and returns <see cref="RailSweepStatus.NotClean"/> if non-clean.
        /// Setting <see cref="Capped"/> = false on an open rail fails this check with <c>NotCleanReason == "not closed"</c>.
        /// </summary>
        public bool VerifyClean = false;

        /// <summary>
        /// Optional cancellation source checked across computation phases. Polled immediately before and after
        /// <see cref="ConstrainedDelaunayMesh2.Compute"/> (cap triangulation completes its call before observing cancellation).
        /// </summary>
        public ProgressCancel? Cancel = null;

        /// <summary> Result of the most recent <see cref="Compute"/> call. </summary>
        public RailSweepResult? Result { get; private set; }

        /// <summary> Creates a new unconfigured generator. </summary>
        public RailSweepGenerator()
        {
        }

        /// <summary> Creates a generator configured with a <see cref="GeneralPolygon2d"/> profile and rail points. </summary>
        public RailSweepGenerator(GeneralPolygon2d profile, IReadOnlyList<Vector3d> railPoints, bool closedLoop = false)
        {
            Profile = profile;
            RailPoints = railPoints;
            ClosedLoop = closedLoop;
        }

        /// <summary> Creates a generator configured with a simple <see cref="Polygon2d"/> profile and rail points. </summary>
        public RailSweepGenerator(Polygon2d profile, IReadOnlyList<Vector3d> railPoints, bool closedLoop = false)
        {
            Profile = profile != null ? new GeneralPolygon2d(profile) : null;
            RailPoints = railPoints;
            ClosedLoop = closedLoop;
        }

        /// <summary> Sets the cross-section profile from a simple <see cref="Polygon2d"/>. </summary>
        public void SetProfile(Polygon2d outer)
        {
            Profile = outer != null ? new GeneralPolygon2d(outer) : null;
        }

        /// <summary> Sets the rail from a vertex list. </summary>
        public void SetRail(IReadOnlyList<Vector3d> points, bool closedLoop = false)
        {
            RailPoints = points;
            ClosedLoop = closedLoop;
        }

        /// <summary> Sets the rail from a <see cref="PolyLine3d"/>. </summary>
        public void SetRail(PolyLine3d polyLine, bool closedLoop = false)
        {
            if (polyLine == null) throw new ArgumentNullException(nameof(polyLine));
            RailPoints = polyLine.Vertices;
            ClosedLoop = closedLoop;
        }

        /// <summary> Sets the rail by uniformly sampling a <see cref="NURBSCurve3"/>. </summary>
        public void SetRail(NURBSCurve3 curve, int sampleCount = 64)
        {
            if (curve == null) throw new ArgumentNullException(nameof(curve));
            PolyLine3d sampled = curve.SampleUniform(sampleCount);
            RailPoints = sampled.Vertices;
            ClosedLoop = curve.IsClosed;
        }

        /// <summary> Sets the rail by adaptively sampling a <see cref="NURBSCurve3"/>. </summary>
        public void SetRailAdaptive(NURBSCurve3 curve, double maxChordError, double maxAngleDegrees = 15.0, int maxSamples = 100_000)
        {
            if (curve == null) throw new ArgumentNullException(nameof(curve));
            PolyLine3d sampled = curve.SampleAdaptive(maxChordError, maxAngleDegrees, maxSamples);
            RailPoints = sampled.Vertices;
            ClosedLoop = curve.IsClosed;
        }

        /// <summary> Sets the rail by uniformly sampling a <see cref="CatmullRomCurve3"/>. </summary>
        public void SetRail(CatmullRomCurve3 curve, int sampleCount = 64)
        {
            if (curve == null) throw new ArgumentNullException(nameof(curve));
            PolyLine3d sampled = curve.SampleUniform(sampleCount);
            RailPoints = sampled.Vertices;
            ClosedLoop = curve.IsClosed;
        }

        /// <summary> Sets the rail by adaptively sampling a <see cref="CatmullRomCurve3"/>. </summary>
        public void SetRailAdaptive(CatmullRomCurve3 curve, double maxChordError, double maxAngleDegrees = 15.0, int maxSamples = 100_000)
        {
            if (curve == null) throw new ArgumentNullException(nameof(curve));
            PolyLine3d sampled = curve.SampleAdaptive(maxChordError, maxAngleDegrees, maxSamples);
            RailPoints = sampled.Vertices;
            ClosedLoop = curve.IsClosed;
        }

        /// <summary> Executes the rail sweep and returns a typed <see cref="RailSweepResult"/>. </summary>
        public RailSweepResult Compute()
        {
            Result = null;
            if (IsCancelled())
                return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled before start."));

            if (FrameMode != RailFrameMode.RotationMinimizing &&
                FrameMode != RailFrameMode.FixedUpVector &&
                FrameMode != RailFrameMode.GuideCurve)
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Unknown FrameMode."));

            if (!TryExtractProfile(out Vector2d[][]? rings, out int[]? ringStart, out int totalProfileVerts, out string? profileErr))
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, profileErr ?? "Invalid profile."));

            if (!TryExtractRail(out Vector3d[]? rail, out int[]? rawIndices, out string? railErr))
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, railErr ?? "Invalid rail."));

            int m = rail!.Length;
            Vector3d[]? alignedGuide = null;
            if (FrameMode == RailFrameMode.GuideCurve) {
                if (!TryAlignGuide(rawIndices!, m, out alignedGuide, out string? guideErr))
                    return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, guideErr ?? "Invalid guide curve."));
            }

            if (IsCancelled())
                return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during validation."));

            // Shift and power-of-two scale rail for overflow/underflow-safe tangent & RMF computation.
            Vector3d railOrigin = rail[0];
            Vector3d[] relRail = BuildRelativeScaledPoints(rail, railOrigin, out int railExp);

            double[] sParam = new double[m];
            double totalRelLen = 0.0;
            int segCount = ClosedLoop ? m : m - 1;
            double[] segLens = new double[segCount];
            for (int i = 0; i < segCount; ++i) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during rail arc-length computation."));
                int next = (i + 1) % m;
                double d = SafeLength(relRail[next] - relRail[i]);
                segLens[i] = d;
                totalRelLen += d;
            }
            if (!(totalRelLen > 0.0) || !MathUtil.IsFinite(totalRelLen))
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Rail has zero or non-finite total length."));

            double accum = 0.0;
            sParam[0] = 0.0;
            for (int i = 1; i < m; ++i) {
                accum += segLens[i - 1];
                sParam[i] = (!ClosedLoop && i == m - 1) ? 1.0 : accum / totalRelLen;
            }
            double worldTotalLen = CoreMath.Ldexp(totalRelLen, railExp);

            Vector3d[] tangents = new Vector3d[m];
            for (int i = 0; i < m; ++i) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during tangent computation."));
                tangents[i] = ComputeTangent(relRail, i, ClosedLoop);
                if (tangents[i] == Vector3d.Zero)
                    return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Degenerate zero-length rail tangent."));
            }

            if (!TryComputeFrames(rail, relRail, tangents, sParam, alignedGuide, out RailFrame[]? frames, out double residualTwist, out string? frameErr))
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, frameErr ?? "Frame computation failed."));
            if (IsCancelled())
                return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during frame computation."));

            // Evaluate optional twist & scale laws up front so failures happen before mesh allocation.
            double[] sxArr = new double[m];
            double[] syArr = new double[m];
            for (int i = 0; i < m; ++i) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during profile law evaluation."));
                double sVal = sParam[i];
                if (TwistRadiansF != null) {
                    double tw = TwistRadiansF(sVal);
                    if (!MathUtil.IsFinite(tw))
                        return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "TwistRadiansF returned a non-finite value."));
                    frames![i] = RotateFrame(frames[i], tw);
                }
                double sx = 1.0, sy = 1.0;
                if (ScaleF != null) {
                    double sc = ScaleF(sVal);
                    if (!(sc > 0.0) || !MathUtil.IsFinite(sc))
                        return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "ScaleF must return strictly positive finite values."));
                    sx *= sc;
                    sy *= sc;
                }
                if (Scale2DF != null) {
                    Vector2d sc2 = Scale2DF(sVal);
                    if (!(sc2.x > 0.0) || !(sc2.y > 0.0) || !MathUtil.IsFinite(sc2.x) || !MathUtil.IsFinite(sc2.y))
                        return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Scale2DF must return strictly positive finite components."));
                    sx *= sc2.x;
                    sy *= sc2.y;
                }
                if (!(sx > 0.0) || !(sy > 0.0) || !MathUtil.IsFinite(sx) || !MathUtil.IsFinite(sy))
                    return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Combined ScaleF * Scale2DF must remain strictly positive and finite."));
                sxArr[i] = sx;
                syArr[i] = sy;
            }

            // Triangulate end caps if needed (before building walls so failures return cleanly).
            Index3i[]? capTris = null;
            if (Capped && !ClosedLoop) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled before cap triangulation."));
                if (!TryTriangulateCap(rings!, ringStart!, totalProfileVerts, out capTris, out string? capErr))
                    return Finish(RailSweepResult.Failed(RailSweepStatus.TriangulationFailed, capErr ?? "Cap triangulation failed."));
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled after cap triangulation."));
            }

            // Guard against int overflow in total vertex and triangle counts before allocating mesh storage.
            long totalVertsLong = (long)m * totalProfileVerts;
            if (totalVertsLong > int.MaxValue / 2)
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Swept vertex count exceeds supported limit."));
            long totalTrisLong = 2L * segCount * totalProfileVerts + (capTris != null ? 2L * capTris.Length : 0L);
            if (totalTrisLong > int.MaxValue / 2)
                return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Swept triangle count exceeds supported limit."));

            // Compute normalized profile arc lengths per ring for continuous [0, 1] UVs.
            double[][] ringU = new double[rings!.Length][];
            for (int r = 0; r < rings.Length; ++r) {
                Vector2d[] ring = rings[r];
                int len = ring.Length;
                ringU[r] = new double[len];
                double perim = 0.0;
                double[] edgeLens = new double[len];
                for (int j = 0; j < len; ++j) {
                    double d = SafeLength2(ring[(j + 1) % len] - ring[j]);
                    edgeLens[j] = d;
                    perim += d;
                }
                double acc = 0.0;
                for (int j = 0; j < len; ++j) {
                    ringU[r][j] = perim > 0.0 ? acc / perim : 0.0;
                    acc += edgeLens[j];
                }
            }

            var mesh = new DMesh3(bWantNormals: SmoothNormals, bWantColors: false, bWantUVs: EnableUVs, bWantTriGroups: true);

            for (int i = 0; i < m; ++i) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during vertex generation."));
                RailFrame f = frames![i];
                double sx = sxArr[i], sy = syArr[i];
                float vCoord = (float)sParam[i];
                if (!MathUtil.IsFinite(vCoord)) vCoord = 0.0f;

                for (int r = 0; r < rings.Length; ++r) {
                    Vector2d[] ring = rings[r];
                    double[] uArr = ringU[r];
                    for (int j = 0; j < ring.Length; ++j) {
                        Vector2d p2 = ring[j];
                        Vector3d wp = f.Origin + (sx * p2.x) * f.Normal + (sy * p2.y) * f.Binormal;
                        if (!wp.IsFinite)
                            return Finish(RailSweepResult.Failed(RailSweepStatus.InvalidInput, "Swept vertex overflowed to non-finite coordinates."));
                        int vid = mesh.AppendVertex(wp);
                        if (EnableUVs) {
                            float uCoord = (float)uArr[j];
                            if (!MathUtil.IsFinite(uCoord)) uCoord = 0.0f;
                            mesh.SetVertexUV(vid, new Vector2f(uCoord, vCoord));
                        }
                    }
                }
            }

            // Append wall quads (outward orientation verified for CCW outer and CW hole rings).
            for (int i = 0; i < segCount; ++i) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during wall generation."));
                int nextI = (i + 1) % m;
                int base0 = i * totalProfileVerts;
                int base1 = nextI * totalProfileVerts;
                for (int r = 0; r < rings.Length; ++r) {
                    int gid = r == 0 ? WallGroupId : HoleWallGroupId;
                    int rOff = ringStart![r];
                    int rLen = rings[r].Length;
                    for (int j = 0; j < rLen; ++j) {
                        int jNext = (j + 1) % rLen;
                        int a = base0 + rOff + j;
                        int b = base0 + rOff + jNext;
                        int c = base1 + rOff + jNext;
                        int d = base1 + rOff + j;
                        int t0 = mesh.AppendTriangle(a, b, c, gid);
                        int t1 = mesh.AppendTriangle(a, c, d, gid);
                        if (t0 < 0 || t1 < 0)
                            return Finish(RailSweepResult.Failed(RailSweepStatus.TriangulationFailed, "Failed to append wall triangle (non-manifold or duplicate edge)."));
                    }
                }
            }

            // Append watertight start and end caps locked 1-to-1 to wall ring vertices.
            if (capTris != null) {
                int endBase = (m - 1) * totalProfileVerts;
                for (int ti = 0; ti < capTris.Length; ++ti) {
                    if ((ti & 63) == 0 && IsCancelled())
                        return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during start-cap generation."));
                    Index3i tri = capTris[ti];
                    // Start cap normal points along -Tangent[0], so reverse CCW order.
                    int tid = mesh.AppendTriangle(tri.a, tri.c, tri.b, StartCapGroupId);
                    if (tid < 0)
                        return Finish(RailSweepResult.Failed(RailSweepStatus.TriangulationFailed, "Failed to append start-cap triangle."));
                }
                for (int ti = 0; ti < capTris.Length; ++ti) {
                    if ((ti & 63) == 0 && IsCancelled())
                        return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled during end-cap generation."));
                    Index3i tri = capTris[ti];
                    // End cap normal points along +Tangent[m-1], so keep CCW order.
                    int tid = mesh.AppendTriangle(endBase + tri.a, endBase + tri.b, endBase + tri.c, EndCapGroupId);
                    if (tid < 0)
                        return Finish(RailSweepResult.Failed(RailSweepStatus.TriangulationFailed, "Failed to append end-cap triangle."));
                }
            }

            if (SmoothNormals) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled before normal computation."));
                ComputeScaledSmoothNormals(mesh, railOrigin);
            }

            string reason = "";
            if (VerifyClean) {
                if (IsCancelled())
                    return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled before cleanliness verification."));
                reason = MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true);
                if (reason != "") {
                    return Finish(new RailSweepResult(
                        RailSweepStatus.NotClean,
                        "Swept mesh failed cleanliness check: " + reason,
                        mesh,
                        new ReadOnlyCollection<RailFrame>(frames!),
                        m,
                        worldTotalLen,
                        residualTwist,
                        reason));
                }
            }

            if (IsCancelled())
                return Finish(RailSweepResult.Failed(RailSweepStatus.Cancelled, "Cancelled before returning result."));

            return Finish(new RailSweepResult(
                RailSweepStatus.Success,
                "",
                mesh,
                new ReadOnlyCollection<RailFrame>(frames!),
                m,
                worldTotalLen,
                residualTwist,
                reason));
        }

        RailSweepResult Finish(RailSweepResult result)
        {
            Result = result;
            return result;
        }

        bool IsCancelled()
        {
            return Cancel != null && Cancel.Cancelled();
        }

        bool TryExtractProfile(out Vector2d[][]? rings, out int[]? ringStart, out int totalVerts, out string? error)
        {
            rings = null;
            ringStart = null;
            totalVerts = 0;
            error = null;

            if (Profile == null || Profile.Outer == null) {
                error = "Profile and Profile.Outer must be non-null.";
                return false;
            }

            int holeCount = Profile.Holes != null ? Profile.Holes.Count : 0;
            var outRings = new Vector2d[1 + holeCount][];
            var outStarts = new int[1 + holeCount];

            if (!TryCleanRing(Profile.Outer, wantCCW: true, out Vector2d[]? outerRing, out error))
                return false;
            outRings[0] = outerRing!;
            outStarts[0] = 0;
            long total = outerRing!.Length;

            for (int h = 0; h < holeCount; ++h) {
                Polygon2d hole = Profile.Holes![h];
                if (hole == null) {
                    error = $"Profile hole {h} is null.";
                    return false;
                }
                if (!TryCleanRing(hole, wantCCW: false, out Vector2d[]? holeRing, out error))
                    return false;
                if (total + holeRing!.Length > int.MaxValue / 2) {
                    error = "Profile vertex count exceeds supported limit.";
                    return false;
                }
                outRings[1 + h] = holeRing;
                outStarts[1 + h] = (int)total;
                total += holeRing.Length;
            }

            rings = outRings;
            ringStart = outStarts;
            totalVerts = (int)total;
            return true;
        }

        static bool TryCleanRing(Polygon2d poly, bool wantCCW, out Vector2d[]? cleaned, out string? error)
        {
            cleaned = null;
            error = null;
            int rawCount = poly.VertexCount;
            if (rawCount < 3) {
                error = "Profile ring must contain at least 3 vertices.";
                return false;
            }

            var list = new List<Vector2d>(rawCount);
            for (int i = 0; i < rawCount; ++i) {
                Vector2d v = poly[i];
                if (!v.IsFinite) {
                    error = "Profile ring contains a non-finite vertex.";
                    return false;
                }
                if (list.Count == 0 || v != list[list.Count - 1])
                    list.Add(v);
            }
            if (list.Count > 1 && list[list.Count - 1] == list[0])
                list.RemoveAt(list.Count - 1);

            if (list.Count < 3) {
                error = "Profile ring has fewer than 3 distinct consecutive vertices.";
                return false;
            }

            double signedArea2 = ScaledSignedArea2(list, out bool overflowed);
            if (overflowed) {
                error = "Profile ring extent overflows double precision.";
                return false;
            }
            if (!(Math.Abs(signedArea2) > 0.0) || !MathUtil.IsFinite(signedArea2)) {
                error = "Profile ring has zero area.";
                return false;
            }

            bool isCCW = signedArea2 > 0.0;
            if (isCCW != wantCCW)
                list.Reverse();

            cleaned = list.ToArray();
            return true;
        }

        static double ScaledSignedArea2(List<Vector2d> ring, out bool overflowed)
        {
            overflowed = false;
            Vector2d o = ring[0];
            bool allDiffFinite = true;
            double maxAbs = 0.0;
            for (int i = 1; i < ring.Count; ++i) {
                Vector2d d = ring[i] - o;
                if (!d.IsFinite) {
                    allDiffFinite = false;
                    break;
                }
                double m = Math.Max(Math.Abs(d.x), Math.Abs(d.y));
                if (m > maxAbs) maxAbs = m;
            }

            double area2 = 0.0;
            if (allDiffFinite) {
                if (!(maxAbs > 0.0)) return 0.0;
                int e = GetBinaryExponent(maxAbs);
                for (int i = 1; i < ring.Count - 1; ++i) {
                    Vector2d a = ScaleVec2(ring[i] - o, -e);
                    Vector2d b = ScaleVec2(ring[i + 1] - o, -e);
                    area2 += a.x * b.y - a.y * b.x;
                }
            } else {
                // Extreme coordinates near +/-double.MaxValue: scale vertices before subtracting origin.
                double maxCoord = 0.0;
                for (int i = 0; i < ring.Count; ++i) {
                    double m = Math.Max(Math.Abs(ring[i].x), Math.Abs(ring[i].y));
                    if (m > maxCoord) maxCoord = m;
                }
                if (!(maxCoord > 0.0) || !MathUtil.IsFinite(maxCoord)) {
                    overflowed = true;
                    return 0.0;
                }
                int ce = GetBinaryExponent(maxCoord);
                Vector2d oS = ScaleVec2(o, -ce);
                for (int i = 1; i < ring.Count - 1; ++i) {
                    Vector2d a = ScaleVec2(ring[i], -ce) - oS;
                    Vector2d b = ScaleVec2(ring[i + 1], -ce) - oS;
                    area2 += a.x * b.y - a.y * b.x;
                }
            }
            if (!MathUtil.IsFinite(area2)) {
                overflowed = true;
                return 0.0;
            }
            return area2;
        }

        bool TryExtractRail(out Vector3d[]? rail, out int[]? rawIndices, out string? error)
        {
            rail = null;
            rawIndices = null;
            error = null;
            if (RailPoints == null) {
                error = "RailPoints must be non-null.";
                return false;
            }

            int rawCount = RailPoints.Count;
            if (rawCount < (ClosedLoop ? 3 : 2)) {
                error = ClosedLoop
                    ? "Closed rail requires at least 3 vertices."
                    : "Open rail requires at least 2 vertices.";
                return false;
            }

            var list = new List<Vector3d>(rawCount);
            var idxList = new List<int>(rawCount);
            for (int i = 0; i < rawCount; ++i) {
                Vector3d p = RailPoints[i];
                if (!p.IsFinite) {
                    error = "Rail contains a non-finite vertex.";
                    return false;
                }
                if (list.Count == 0 || p != list[list.Count - 1]) {
                    list.Add(p);
                    idxList.Add(i);
                }
            }
            if (ClosedLoop && list.Count > 1 && list[list.Count - 1] == list[0]) {
                list.RemoveAt(list.Count - 1);
                idxList.RemoveAt(idxList.Count - 1);
            }

            int minRequired = ClosedLoop ? 3 : 2;
            if (list.Count < minRequired) {
                error = ClosedLoop
                    ? "Closed rail has fewer than 3 distinct consecutive vertices."
                    : "Open rail has fewer than 2 distinct consecutive vertices.";
                return false;
            }

            rail = list.ToArray();
            rawIndices = idxList.ToArray();
            return true;
        }

        bool TryAlignGuide(int[] rawIndices, int stationCount, out Vector3d[]? aligned, out string? error)
        {
            aligned = null;
            error = null;
            if (GuidePoints == null) {
                error = "GuidePoints must be non-null when FrameMode is GuideCurve.";
                return false;
            }
            int rawRailCount = RailPoints!.Count;
            if (GuidePoints.Count != stationCount && GuidePoints.Count != rawRailCount) {
                error = "GuidePoints count must match RailPoints count.";
                return false;
            }

            var outGuide = new Vector3d[stationCount];
            bool useRaw = GuidePoints.Count == rawRailCount;
            for (int i = 0; i < stationCount; ++i) {
                Vector3d g = useRaw ? GuidePoints[rawIndices[i]] : GuidePoints[i];
                if (!g.IsFinite) {
                    error = "GuidePoints contains a non-finite vertex.";
                    return false;
                }
                outGuide[i] = g;
            }
            aligned = outGuide;
            return true;
        }

        bool TryComputeFrames(
            Vector3d[] rail,
            Vector3d[] relRail,
            Vector3d[] tangents,
            double[] sParam,
            Vector3d[]? alignedGuide,
            out RailFrame[]? frames,
            out double residualTwist,
            out string? error)
        {
            frames = null;
            residualTwist = 0.0;
            error = null;
            int m = rail.Length;
            var outFrames = new RailFrame[m];

            Vector3d t0 = tangents[0];
            Vector3d upUnit = Vector3d.Zero;
            if (FrameMode == RailFrameMode.FixedUpVector) {
                if (!UpVector.IsFinite) {
                    error = "UpVector must be finite.";
                    return false;
                }
                upUnit = SafeNormalize(UpVector, out double upLen);
                if (!(upLen > 0.0)) {
                    error = "UpVector must have non-zero length.";
                    return false;
                }
            }

            Vector3d r0;
            if (InitialNormal.HasValue) {
                Vector3d initN = InitialNormal.Value;
                if (!initN.IsFinite) {
                    error = "InitialNormal must be finite.";
                    return false;
                }
                Vector3d initUnit = SafeNormalize(initN, out double nLen);
                if (!(nLen > 0.0)) {
                    error = "InitialNormal must have non-zero length.";
                    return false;
                }
                Vector3d proj = initUnit - initUnit.Dot(t0) * t0;
                r0 = SafeNormalize(proj, out double pLen);
                if (!(pLen > 1e-12)) {
                    error = "InitialNormal is parallel to the starting rail tangent.";
                    return false;
                }
            } else if (FrameMode == RailFrameMode.FixedUpVector) {
                Vector3d upProj = upUnit - upUnit.Dot(t0) * t0;
                Vector3d s0 = SafeNormalize(upProj, out double sLen);
                if (sLen > 1e-9) {
                    r0 = SafeNormalize(s0.Cross(t0), out _);
                } else {
                    r0 = DefaultPerpendicular(t0);
                }
            } else if (FrameMode == RailFrameMode.GuideCurve) {
                Vector3d gDir = SafeSubNormalize(alignedGuide![0], rail[0], out double gLen);
                Vector3d proj = gDir - gDir.Dot(t0) * t0;
                Vector3d pr = SafeNormalize(proj, out double prLen);
                if (gLen > 0.0 && prLen > 1e-9)
                    r0 = pr;
                else
                    r0 = DefaultPerpendicular(t0);
            } else {
                r0 = DefaultPerpendicular(t0);
            }

            Vector3d[] rArr = new Vector3d[m];
            Vector3d[] sArr = new Vector3d[m];
            rArr[0] = r0;
            sArr[0] = SafeNormalize(t0.Cross(r0), out _);

            if (FrameMode == RailFrameMode.RotationMinimizing) {
                for (int i = 1; i < m; ++i) {
                    if (IsCancelled()) { error = "Cancelled."; return false; }
                    rArr[i] = TransportRMF(relRail[i - 1], tangents[i - 1], rArr[i - 1], relRail[i], tangents[i]);
                    sArr[i] = SafeNormalize(tangents[i].Cross(rArr[i]), out _);
                }

                if (ClosedLoop && CloseLoopTwist) {
                    Vector3d rEnd = TransportRMF(relRail[m - 1], tangents[m - 1], rArr[m - 1], relRail[0], tangents[0]);
                    double cosA = rEnd.Dot(rArr[0]);
                    double sinA = tangents[0].Dot(rEnd.Cross(rArr[0]));
                    residualTwist = CoreMath.Atan2(sinA, cosA);
                    if (residualTwist != 0.0) {
                        for (int i = 1; i < m; ++i) {
                            double angle = residualTwist * sParam[i];
                            double c = CoreMath.Cos(angle);
                            double s = CoreMath.Sin(angle);
                            Vector3d rRot = rArr[i] * c + sArr[i] * s;
                            rRot = SafeNormalize(rRot - rRot.Dot(tangents[i]) * tangents[i], out _);
                            rArr[i] = rRot;
                            sArr[i] = SafeNormalize(tangents[i].Cross(rRot), out _);
                        }
                    }
                }
            } else if (FrameMode == RailFrameMode.FixedUpVector) {
                for (int i = 1; i < m; ++i) {
                    if (IsCancelled()) { error = "Cancelled."; return false; }
                    Vector3d ti = tangents[i];
                    Vector3d upProj = upUnit - upUnit.Dot(ti) * ti;
                    Vector3d sCand = SafeNormalize(upProj, out double sLen);
                    if (sLen > 1e-9) {
                        Vector3d rCand = SafeNormalize(sCand.Cross(ti), out _);
                        rArr[i] = rCand;
                        sArr[i] = SafeNormalize(ti.Cross(rCand), out _);
                    } else {
                        rArr[i] = TransportRMF(relRail[i - 1], tangents[i - 1], rArr[i - 1], relRail[i], ti);
                        sArr[i] = SafeNormalize(ti.Cross(rArr[i]), out _);
                    }
                }
            } else {
                for (int i = 1; i < m; ++i) {
                    if (IsCancelled()) { error = "Cancelled."; return false; }
                    Vector3d ti = tangents[i];
                    Vector3d gDir = SafeSubNormalize(alignedGuide![i], rail[i], out double gLen);
                    Vector3d proj = gDir - gDir.Dot(ti) * ti;
                    Vector3d pr = SafeNormalize(proj, out double prLen);
                    if (gLen > 0.0 && prLen > 1e-9) {
                        rArr[i] = pr;
                        sArr[i] = SafeNormalize(ti.Cross(pr), out _);
                    } else {
                        rArr[i] = TransportRMF(relRail[i - 1], tangents[i - 1], rArr[i - 1], relRail[i], ti);
                        sArr[i] = SafeNormalize(ti.Cross(rArr[i]), out _);
                    }
                }
            }

            for (int i = 0; i < m; ++i)
                outFrames[i] = new RailFrame(rail[i], rArr[i], sArr[i], tangents[i]);
            frames = outFrames;
            return true;
        }

        // Wang, Juttler, Zheng, and Liu (2008), double-reflection RMF step.
        static Vector3d TransportRMF(Vector3d x0, Vector3d t0, Vector3d r0, Vector3d x1, Vector3d t1)
        {
            Vector3d v1u = SafeNormalize(x1 - x0, out double l1);
            Vector3d rL = r0;
            Vector3d tL = t0;
            if (l1 > 0.0) {
                rL = r0 - (2.0 * v1u.Dot(r0)) * v1u;
                tL = t0 - (2.0 * v1u.Dot(t0)) * v1u;
            }
            Vector3d v2u = SafeNormalize(t1 - tL, out double l2);
            Vector3d rNext = rL;
            if (l2 > 0.0)
                rNext = rL - (2.0 * v2u.Dot(rL)) * v2u;
            Vector3d orth = rNext - rNext.Dot(t1) * t1;
            Vector3d unit = SafeNormalize(orth, out double oLen);
            return oLen > 0.0 ? unit : DefaultPerpendicular(t1);
        }

        static RailFrame RotateFrame(in RailFrame f, double radians)
        {
            if (radians == 0.0) return f;
            double c = CoreMath.Cos(radians);
            double s = CoreMath.Sin(radians);
            Vector3d r = f.Normal * c + f.Binormal * s;
            r = SafeNormalize(r - r.Dot(f.Tangent) * f.Tangent, out _);
            Vector3d b = SafeNormalize(f.Tangent.Cross(r), out _);
            return new RailFrame(f.Origin, r, b, f.Tangent);
        }

        static Vector3d ComputeTangent(Vector3d[] relRail, int i, bool closed)
        {
            int m = relRail.Length;
            if (!closed) {
                if (i == 0) return SafeNormalize(relRail[1] - relRail[0], out _);
                if (i == m - 1) return SafeNormalize(relRail[m - 1] - relRail[m - 2], out _);
            }
            Vector3d pPrev = relRail[(i - 1 + m) % m];
            Vector3d pCur = relRail[i];
            Vector3d pNext = relRail[(i + 1) % m];
            Vector3d tIn = SafeNormalize(pCur - pPrev, out _);
            Vector3d tOut = SafeNormalize(pNext - pCur, out _);
            Vector3d sum = tIn + tOut;
            Vector3d bis = SafeNormalize(sum, out double sLen);
            return sLen > 1e-12 ? bis : tOut;
        }

        static bool TryTriangulateCap(
            Vector2d[][] rings,
            int[] ringStart,
            int totalProfileVerts,
            out Index3i[]? capTris,
            out string? error)
        {
            capTris = null;
            error = null;

            // Shift by outer[0] and power-of-two scale into [-2, 2]^2 so DelaunayMesh2.CoordinateLimit (1e70)
            // and 2^k bit-exact invariance both hold across extreme profile scales.
            Vector2d pOrigin = rings[0][0];
            double maxAbs = 0.0;
            for (int r = 0; r < rings.Length; ++r) {
                Vector2d[] ring = rings[r];
                for (int j = 0; j < ring.Length; ++j) {
                    Vector2d d = ring[j] - pOrigin;
                    if (!d.IsFinite) {
                        error = "Profile extent overflows double precision.";
                        return false;
                    }
                    double m = Math.Max(Math.Abs(d.x), Math.Abs(d.y));
                    if (m > maxAbs) maxAbs = m;
                }
            }
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs)) {
                error = "Profile has zero extent.";
                return false;
            }
            int pExp = GetBinaryExponent(maxAbs);

            var input = new ConstrainedMesh2Input();
            input.Points = new List<Vector2d>(totalProfileVerts);
            input.Rings = new List<Mesh2Ring>(rings.Length);
            var expectedEdges = new HashSet<long>(EdgeKeyComparer.Instance);

            for (int r = 0; r < rings.Length; ++r) {
                Vector2d[] ring = rings[r];
                int start = ringStart[r];
                var ids = new int[ring.Length];
                for (int j = 0; j < ring.Length; ++j) {
                    input.Points.Add(ScaleVec2(ring[j] - pOrigin, -pExp));
                    ids[j] = start + j;
                    int next = start + ((j + 1) % ring.Length);
                    expectedEdges.Add(DirectedEdgeKey(ids[j], next));
                }
                input.Rings.Add(new Mesh2Ring(ids, hole: r > 0, marker: r + 1, locked: true));
            }

            var cdm = new ConstrainedDelaunayMesh2 {
                ResolveCrossings = false
            };
            ConstrainedTriangulation2Result res;
            try {
                res = cdm.Compute(input, CancellationToken.None);
            } catch (Exception ex) {
                error = "ConstrainedDelaunayMesh2 threw: " + ex.Message;
                return false;
            }

            if (res.Status != Triangulation2Status.Success || res.Mesh == null || res.Mesh.Triangles.Count == 0) {
                error = $"Cap triangulation failed with status {res.Status} ({res.FailureKind}): {res.FailureDetail}";
                return false;
            }
            ConstrainedMesh2 cm = res.Mesh;
            if (cm.SteinerLimitReached) {
                error = "Cap triangulation reached Steiner limit.";
                return false;
            }

            // Require strict 1-to-1 correspondence between input profile vertices and cap vertices (no merged or dropped vertices).
            for (int i = 0; i < totalProfileVerts; ++i) {
                if (cm.InputToVertex[i] != i) {
                    error = "Profile contains duplicate or near-coincident vertices within triangulation tolerance.";
                    return false;
                }
            }

            // Verify zero Steiner vertices, positive CCW orientation, and exact 1-to-1 boundary match with expected ring edges.
            int triCount = cm.Triangles.Count;
            var outTris = new Index3i[triCount];
            var directedCounts = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ti = 0; ti < triCount; ++ti) {
                Index3i t = cm.Triangles[ti];
                if (t.a < 0 || t.b < 0 || t.c < 0 ||
                    t.a >= totalProfileVerts || t.b >= totalProfileVerts || t.c >= totalProfileVerts) {
                    error = "Cap triangulation introduced unexpected boundary or Steiner vertices.";
                    return false;
                }
                Vector2d pa = cm.Vertices[t.a];
                Vector2d pb = cm.Vertices[t.b];
                Vector2d pc = cm.Vertices[t.c];
                double cross2 = (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
                if (!(cross2 > 0.0)) {
                    error = "Cap triangulation produced a degenerate or inverted triangle.";
                    return false;
                }
                if (!directedCounts.Add(DirectedEdgeKey(t.a, t.b)) ||
                    !directedCounts.Add(DirectedEdgeKey(t.b, t.c)) ||
                    !directedCounts.Add(DirectedEdgeKey(t.c, t.a))) {
                    error = "Cap triangulation contains non-manifold duplicate directed edge.";
                    return false;
                }
                outTris[ti] = t;
            }

            int boundaryMatches = 0;
            foreach (long key in directedCounts) {
                int a = (int)((ulong)key >> 32);
                int b = (int)((ulong)key & 0xFFFFFFFFUL);
                if (directedCounts.Contains(DirectedEdgeKey(b, a)))
                    continue;
                if (!expectedEdges.Contains(key)) {
                    error = "Cap boundary does not match profile outer/hole rings (check hole containment and orientation).";
                    return false;
                }
                boundaryMatches++;
            }
            if (boundaryMatches != expectedEdges.Count) {
                error = "Cap boundary is missing one or more profile ring edges.";
                return false;
            }

            capTris = outTris;
            return true;
        }

        static long DirectedEdgeKey(int a, int b)
        {
            return ((long)(uint)a << 32) | (uint)b;
        }

        static void ComputeScaledSmoothNormals(DMesh3 mesh, Vector3d refOrigin)
        {
            int maxVid = mesh.MaxVertexID;
            double maxAbs = 0.0;
            bool allDiffFinite = true;
            for (int v = 0; v < maxVid; ++v) {
                if (!mesh.IsVertex(v)) continue;
                Vector3d d = mesh.GetVertex(v) - refOrigin;
                if (!d.IsFinite) { allDiffFinite = false; break; }
                double m = MaxAbsComponent(d);
                if (m > maxAbs) maxAbs = m;
            }

            Vector3d[] relVerts = new Vector3d[maxVid];
            if (allDiffFinite) {
                int e = maxAbs > 0.0 ? GetBinaryExponent(maxAbs) : 0;
                for (int v = 0; v < maxVid; ++v)
                    if (mesh.IsVertex(v)) relVerts[v] = ScaleVec(mesh.GetVertex(v) - refOrigin, -e);
            } else {
                double maxC = 0.0;
                for (int v = 0; v < maxVid; ++v)
                    if (mesh.IsVertex(v)) {
                        double m = MaxAbsComponent(mesh.GetVertex(v));
                        if (m > maxC) maxC = m;
                    }
                int ce = maxC > 0.0 ? GetBinaryExponent(maxC) : 0;
                Vector3d oS = ScaleVec(refOrigin, -ce);
                for (int v = 0; v < maxVid; ++v)
                    if (mesh.IsVertex(v)) relVerts[v] = ScaleVec(mesh.GetVertex(v), -ce) - oS;
            }

            var accum = new Vector3d[maxVid];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d e1 = relVerts[t.b] - relVerts[t.a];
                Vector3d e2 = relVerts[t.c] - relVerts[t.a];
                Vector3d fn = e1.Cross(e2);
                accum[t.a] += fn;
                accum[t.b] += fn;
                accum[t.c] += fn;
            }

            mesh.EnableVertexNormals(Vector3f.AxisZ);
            for (int v = 0; v < maxVid; ++v) {
                if (!mesh.IsVertex(v)) continue;
                Vector3d n = SafeNormalize(accum[v], out double len);
                mesh.SetVertexNormal(v, len > 0.0 ? new Vector3f((float)n.x, (float)n.y, (float)n.z) : Vector3f.AxisZ);
            }
        }

        static Vector3d[] BuildRelativeScaledPoints(Vector3d[] pts, Vector3d origin, out int exp)
        {
            int n = pts.Length;
            bool allDiffFinite = true;
            double maxShift = 0.0;
            for (int i = 0; i < n; ++i) {
                Vector3d d = pts[i] - origin;
                if (!d.IsFinite) { allDiffFinite = false; break; }
                double m = MaxAbsComponent(d);
                if (m > maxShift) maxShift = m;
            }

            var rel = new Vector3d[n];
            if (allDiffFinite) {
                exp = maxShift > 0.0 ? GetBinaryExponent(maxShift) : 0;
                for (int i = 0; i < n; ++i)
                    rel[i] = ScaleVec(pts[i] - origin, -exp);
            } else {
                double maxC = 0.0;
                for (int i = 0; i < n; ++i) {
                    double m = MaxAbsComponent(pts[i]);
                    if (m > maxC) maxC = m;
                }
                int ce = maxC > 0.0 ? GetBinaryExponent(maxC) : 0;
                Vector3d oS = ScaleVec(origin, -ce);
                double maxRel = 0.0;
                for (int i = 0; i < n; ++i) {
                    Vector3d d = ScaleVec(pts[i], -ce) - oS;
                    rel[i] = d;
                    double m = MaxAbsComponent(d);
                    if (m > maxRel) maxRel = m;
                }
                int de = maxRel > 0.0 ? GetBinaryExponent(maxRel) : 0;
                exp = ce + de;
                if (de != 0)
                    for (int i = 0; i < n; ++i) rel[i] = ScaleVec(rel[i], -de);
            }
            return rel;
        }

        static Vector3d SafeSubNormalize(Vector3d b, Vector3d a, out double length)
        {
            double maxComp = Math.Max(
                Math.Max(Math.Abs(b.x), Math.Abs(a.x)),
                Math.Max(Math.Max(Math.Abs(b.y), Math.Abs(a.y)), Math.Max(Math.Abs(b.z), Math.Abs(a.z))));
            if (!(maxComp > 0.0) || !MathUtil.IsFinite(maxComp)) {
                length = 0.0;
                return Vector3d.Zero;
            }
            int e = GetBinaryExponent(maxComp);
            Vector3d d = ScaleVec(b, -e) - ScaleVec(a, -e);
            Vector3d unit = SafeNormalize(d, out double scaledLen);
            length = CoreMath.Ldexp(scaledLen, e);
            return unit;
        }

        static Vector3d DefaultPerpendicular(Vector3d tangent)
        {
            double ax = Math.Abs(tangent.x), ay = Math.Abs(tangent.y), az = Math.Abs(tangent.z);
            Vector3d refAxis;
            if (ax <= ay && ax <= az) refAxis = Vector3d.AxisX;
            else if (ay <= az) refAxis = Vector3d.AxisY;
            else refAxis = Vector3d.AxisZ;
            return SafeNormalize(refAxis.Cross(tangent), out _);
        }

        static double MaxAbsComponent(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static Vector2d ScaleVec2(Vector2d v, int exp)
        {
            if (exp == 0) return v;
            return new Vector2d(CoreMath.Ldexp(v.x, exp), CoreMath.Ldexp(v.y, exp));
        }

        static Vector3d ScaleVec(Vector3d v, int exp)
        {
            if (exp == 0) return v;
            return new Vector3d(CoreMath.Ldexp(v.x, exp), CoreMath.Ldexp(v.y, exp), CoreMath.Ldexp(v.z, exp));
        }

        static double SafeLength2(Vector2d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs)) return 0.0;
            int e = GetBinaryExponent(maxAbs);
            Vector2d s = ScaleVec2(v, -e);
            return CoreMath.Ldexp(Math.Sqrt(s.x * s.x + s.y * s.y), e);
        }

        static double SafeLength(Vector3d v)
        {
            double maxAbs = MaxAbsComponent(v);
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs)) return 0.0;
            int e = GetBinaryExponent(maxAbs);
            Vector3d s = ScaleVec(v, -e);
            return CoreMath.Ldexp(Math.Sqrt(s.x * s.x + s.y * s.y + s.z * s.z), e);
        }

        static Vector3d SafeNormalize(Vector3d v, out double length)
        {
            double maxAbs = MaxAbsComponent(v);
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs)) {
                length = 0.0;
                return Vector3d.Zero;
            }
            int e = GetBinaryExponent(maxAbs);
            Vector3d s = ScaleVec(v, -e);
            double sLen = Math.Sqrt(s.x * s.x + s.y * s.y + s.z * s.z);
            length = CoreMath.Ldexp(sLen, e);
            if (!(sLen > 0.0) || !MathUtil.IsFinite(sLen))
                return Vector3d.Zero;
            return new Vector3d(s.x / sLen, s.y / sLen, s.z / sLen);
        }

        static int GetBinaryExponent(double x)
        {
            ulong bits = (ulong)BitConverter.DoubleToInt64Bits(x);
            int rawExp = (int)((bits >> 52) & 0x7FFUL);
            if (rawExp != 0)
                return rawExp - 1023;
            ulong mant = bits & ((1UL << 52) - 1);
            if (mant == 0) return 0;
            int exp = -1022;
            while ((mant & (1UL << 52)) == 0) {
                mant <<= 1;
                exp--;
            }
            return exp;
        }
    }
}

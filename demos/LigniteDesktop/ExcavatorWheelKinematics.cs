using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary>
    /// Immutable kinematic pose of a bucket-wheel excavator in world coordinates.
    /// Shared by the 60 Hz kinematics engine, the 3D DirectX renderer, and the exact Boolean wheel cutter.
    /// </summary>
    public readonly struct ExcavatorPoseState
    {
        public readonly Vector2 Pos;
        public readonly double Z;
        public readonly float Yaw;
        public readonly float GroundPitch;
        public readonly float GroundRoll;
        public readonly float BoomSlew;
        public readonly float BoomPitch;
        public readonly float WheelSpin;

        public ExcavatorPoseState(
            Vector2 pos,
            double z,
            float yaw,
            float groundPitch,
            float groundRoll,
            float boomSlew,
            float boomPitch,
            float wheelSpin = 0f)
        {
            Pos = pos;
            Z = z;
            Yaw = yaw;
            GroundPitch = groundPitch;
            GroundRoll = groundRoll;
            BoomSlew = boomSlew;
            BoomPitch = boomPitch;
            WheelSpin = wheelSpin;
        }
    }

    /// <summary>
    /// Immutable swept bucket-wheel segment emitted by the fixed-timestep kinematics engine with
    /// canonical simulation timestamps. Never dropped on boom lift or wheel-off; coalesced by the
    /// simulation worker into one exact union cutter per worker tick.
    /// </summary>
    public sealed class WheelSweepSegment
    {
        public long Seq { get; init; }
        public string UnitId { get; init; } = "";
        public double SimTimeStart { get; init; }
        public double SimTimeEnd { get; init; }
        public ExcavatorPoseState StartPose { get; init; }
        public ExcavatorPoseState EndPose { get; init; }
        public int SlewSign { get; init; }
        public bool IgnoreBreakdowns { get; init; }
        public bool ReallyFunMode { get; init; }
    }

    /// <summary>
    /// World-space articulated transforms and exact bucket-wheel circle geometry produced by
    /// <see cref="ExcavatorWheelKinematics.ComputeTransforms"/> (the single source of truth shared by
    /// the 3D renderer and the exact Boolean cutter).
    /// </summary>
    public readonly struct ExcavatorWheelTransforms
    {
        public readonly Matrix4x4 UndercarriageWorld;
        public readonly Matrix4x4 SuperstructureWorld;
        public readonly Matrix4x4 BoomWorld;
        public readonly Matrix4x4 WheelHubWorld;
        public readonly Matrix4x4 WheelWorld;
        public readonly Vector3 BoomRelHubLocal;
        public readonly Vector3d WheelHubCenter;
        public readonly Vector3d WheelRadialDir;
        public readonly Vector3d WheelAxis;
        public readonly Vector3d WheelUpDir;
        public readonly double WheelRadius;
        public readonly double WheelHalfWidth;
        public readonly double BottomBucketZ;
        public readonly double TopBucketZ;

        public ExcavatorWheelTransforms(
            Matrix4x4 undercarriageWorld,
            Matrix4x4 superstructureWorld,
            Matrix4x4 boomWorld,
            Matrix4x4 wheelHubWorld,
            Matrix4x4 wheelWorld,
            Vector3 boomRelHubLocal,
            Vector3d wheelHubCenter,
            Vector3d wheelRadialDir,
            Vector3d wheelAxis,
            Vector3d wheelUpDir,
            double wheelRadius,
            double wheelHalfWidth,
            double bottomBucketZ,
            double topBucketZ)
        {
            UndercarriageWorld = undercarriageWorld;
            SuperstructureWorld = superstructureWorld;
            BoomWorld = boomWorld;
            WheelHubWorld = wheelHubWorld;
            WheelWorld = wheelWorld;
            BoomRelHubLocal = boomRelHubLocal;
            WheelHubCenter = wheelHubCenter;
            WheelRadialDir = wheelRadialDir;
            WheelAxis = wheelAxis;
            WheelUpDir = wheelUpDir;
            WheelRadius = wheelRadius;
            WheelHalfWidth = wheelHalfWidth;
            BottomBucketZ = bottomBucketZ;
            TopBucketZ = topBucketZ;
        }

        /// <summary>
        /// Transforms a point in wheel-hub local coordinates (X = radial forward, Y = wheel spin axis, Z = vertical in wheel plane)
        /// into world coordinates in double precision.
        /// </summary>
        public Vector3d TransformWheelHubPoint(double lx, double ly, double lz)
        {
            return WheelHubCenter
                + WheelRadialDir * lx
                + WheelAxis * ly
                + WheelUpDir * lz;
        }
    }

    /// <summary>
    /// Single source of truth for bucket-wheel excavator articulated transforms, boom belt geometry,
    /// and exact swept bucket-wheel circle cutters. Both <see cref="Dx11Viewport"/> and the exact
    /// Boolean cutting pipeline call <see cref="ComputeTransforms"/> directly so the rendered wheel
    /// teeth and the cut solid agree identically (no hand-copied formulas, no toe offset constant,
    /// and no batter face added beyond the teeth).
    /// </summary>
    public static class ExcavatorWheelKinematics
    {
        public static readonly Vector3 BoomPivotLocal = new Vector3(4f, 0f, 30f);
        public const float WheelCantZRad = 0.08f;
        public const float WheelCantXRad = 0.09f;
        /// <summary> Half cutting width of the bucket wheel teeth (3.4 m full bucket lip width in Dx11Viewport). </summary>
        public const double WheelHalfWidthM = 1.7;
        /// <summary> Lower-semicircle facet count per wheel disk pose. </summary>
        public const int DefaultSemicircleSegments = 8;

        /// <summary>
        /// Returns the local offset from the boom pivot to the wheel hub in boom-local coordinates.
        /// </summary>
        public static Vector3 WheelHubRelBoom(ExcavatorSpec spec)
        {
            var s = spec ?? ExcavatorSpec.Bagger288;
            float hubZ = (float)s.Wheel * 0.5f + 1f;
            return new Vector3((float)s.Reach - BoomPivotLocal.X, 0f, hubZ - BoomPivotLocal.Z);
        }

        /// <summary>
        /// Physical boom conveyor belt length (metres) from the bucket wheel discharge chute to the boom pivot trunnion.
        /// For Bagger 288 (Reach = 85 m, Wheel = 21.6 m): sqrt(81^2 + (-18.2)^2) = 83.02 m.
        /// </summary>
        public static double BoomBeltLengthM(ExcavatorSpec spec)
        {
            Vector3 rel = WheelHubRelBoom(spec);
            return Math.Sqrt((double)rel.X * rel.X + (double)rel.Y * rel.Y + (double)rel.Z * rel.Z);
        }

        /// <summary> Default belt speed (m/s) matching <see cref="ConveyorSegment.BeltSpeedMs"/>. </summary>
        public const double DefaultBeltSpeedMs = 7.5;

        /// <summary>
        /// Expected physical run-out time (simulated seconds) for material already on the boom belt plus
        /// loader bridge (<paramref name="loaderBridgeLengthM"/>) running at <paramref name="beltSpeedMs"/> (default 7.5 m/s).
        /// </summary>
        public static double ExpectedBoomAndBridgeRunOutSec(ExcavatorSpec spec, double loaderBridgeLengthM = 60.0, double beltSpeedMs = DefaultBeltSpeedMs)
        {
            double len = BoomBeltLengthM(spec) + Math.Max(0.0, loaderBridgeLengthM);
            return len / Math.Max(0.1, beltSpeedMs);
        }

        /// <summary>
        /// Computes all articulated world matrices and exact double-precision bucket-wheel circle geometry
        /// from a single pose. Called by both the 3D renderer and the exact Boolean cutter.
        /// </summary>
        public static ExcavatorWheelTransforms ComputeTransforms(ExcavatorSpec spec, in ExcavatorPoseState pose)
        {
            var s = spec ?? ExcavatorSpec.Bagger288;
            Matrix4x4 undercarriage = Matrix4x4.CreateRotationY(-pose.GroundPitch)
                * Matrix4x4.CreateRotationX(pose.GroundRoll)
                * Matrix4x4.CreateRotationZ(pose.Yaw)
                * Matrix4x4.CreateTranslation((float)pose.Pos.X, (float)pose.Pos.Y, (float)pose.Z);
            Matrix4x4 superstructure = Matrix4x4.CreateRotationZ(pose.BoomSlew) * undercarriage;
            Matrix4x4 boomWorld = Matrix4x4.CreateRotationY(pose.BoomPitch)
                * Matrix4x4.CreateTranslation(BoomPivotLocal)
                * superstructure;
            Vector3 relHub = WheelHubRelBoom(s);
            Matrix4x4 wheelHubWorld = Matrix4x4.CreateRotationZ(WheelCantZRad)
                * Matrix4x4.CreateRotationX(WheelCantXRad)
                * Matrix4x4.CreateTranslation(relHub)
                * boomWorld;
            Matrix4x4 wheelWorld = Matrix4x4.CreateRotationY(pose.WheelSpin) * wheelHubWorld;

            // Compute double-precision hub origin & orthonormal basis directly from the exact same rotation hierarchy
            // so world coordinates at 5,000..10,000 m retain full double precision for exact Boolean arithmetic.
            ComputeDoubleWheelBasis(s, pose, out Vector3d hubCenter, out Vector3d radDir, out Vector3d axisDir, out Vector3d upDir);

            double radius = s.Wheel * 0.5;
            double halfW = WheelHalfWidthM;
            // Exact vertical extent of the tilted bucket-wheel circle + cutting lip thickness:
            // z(theta, side) = hub.z + R*(cos(theta)*rad.z + sin(theta)*up.z) + side*halfW*axis.z
            double circleVertAmp = radius * Math.Sqrt(radDir.z * radDir.z + upDir.z * upDir.z);
            double lipVertAmp = halfW * Math.Abs(axisDir.z);
            double bottomZ = hubCenter.z - circleVertAmp - lipVertAmp;
            double topZ = hubCenter.z + circleVertAmp + lipVertAmp;

            return new ExcavatorWheelTransforms(
                undercarriage, superstructure, boomWorld, wheelHubWorld, wheelWorld,
                relHub, hubCenter, radDir, axisDir, upDir,
                radius, halfW, bottomZ, topZ);
        }

        public static ExcavatorWheelTransforms ComputeTransforms(
            ExcavatorSpec spec,
            double x, double y, double z,
            float yaw, float groundPitch, float groundRoll,
            float boomSlew, float boomPitch, float wheelSpin = 0f)
        {
            return ComputeTransforms(spec, new ExcavatorPoseState(
                new Vector2((float)x, (float)y), z, yaw, groundPitch, groundRoll, boomSlew, boomPitch, wheelSpin));
        }

        /// <summary>
        /// Exact minimum Z of the lowest bucket tooth from the shared boom/wheel transform.
        /// </summary>
        public static double ComputeBottomBucketZ(
            ExcavatorSpec spec, double standZ, float boomPitchRad,
            float groundPitch = 0f, float groundRoll = 0f)
        {
            var tf = ComputeTransforms(spec, 0.0, 0.0, standZ, 0f, groundPitch, groundRoll, 0f, boomPitchRad, 0f);
            return tf.BottomBucketZ;
        }

        /// <summary>
        /// Samples the maximum terrain elevation directly beneath the rendered bucket-wheel footprint
        /// using <see cref="ComputeTransforms"/> (no hand-copied reach formula).
        /// </summary>
        public static double SampleWheelTerrainPeak(
            DgmTileStore.TerrainHeightSnapshot snap,
            ExcavatorSpec spec,
            in ExcavatorPoseState pose)
        {
            if (snap == null) return pose.Z;
            var tf = ComputeTransforms(spec, pose);
            double r = tf.WheelRadius;
            double w = tf.WheelHalfWidth;
            double peak = double.NegativeInfinity;
            ReadOnlySpan<double> radialFracs = stackalloc double[] { -0.85, -0.35, 0.0, 0.45, 0.90 };
            ReadOnlySpan<double> widthFracs = stackalloc double[] { -1.0, 0.0, 1.0 };
            for (int ir = 0; ir < radialFracs.Length; ++ir) {
                double lx = radialFracs[ir] * r;
                for (int iw = 0; iw < widthFracs.Length; ++iw) {
                    double ly = widthFracs[iw] * w;
                    Vector3d wp = tf.TransformWheelHubPoint(lx, ly, 0.0);
                    double hz = snap.SampleHeight(wp.x, wp.y);
                    if (hz > peak) peak = hz;
                }
            }
            return double.IsFinite(peak) ? peak : snap.SampleHeight(pose.Pos.X, pose.Pos.Y);
        }

        /// <summary>
        /// Builds a closed, watertight, outward-oriented <see cref="DMesh3"/> representing the bucket-wheel
        /// cutting solid at a single pose: exact lower semicircle of the rendered wheel teeth extruded
        /// vertically strictly within the wheel footprint up to <see cref="ExcavatorWheelTransforms.TopBucketZ"/>
        /// (or <paramref name="topZOverride"/> in free-play mode). Zero batter face is added beyond the teeth.
        /// </summary>
        public static DMesh3 BuildSinglePoseWheelCutter(
            ExcavatorSpec spec,
            in ExcavatorPoseState pose,
            double? topZOverride = null,
            int semicircleSegments = DefaultSemicircleSegments)
        {
            var tf = ComputeTransforms(spec, pose);
            int kCount = Math.Max(4, semicircleSegments);
            double zTop = topZOverride.HasValue ? Math.Max(topZOverride.Value, tf.TopBucketZ) : tf.TopBucketZ;

            var mesh = new DMesh3();
            int n = kCount + 1;
            int[] botL = new int[n], botR = new int[n], topL = new int[n], topR = new int[n];
            double r = tf.WheelRadius;
            double w = tf.WheelHalfWidth;

            // Ensure top cap lies strictly above every lower-semicircle vertex even on steep ground tilt
            double maxBotZ = double.NegativeInfinity;
            var pL = new Vector3d[n];
            var pR = new Vector3d[n];
            for (int k = 0; k <= kCount; ++k) {
                double theta = Math.PI + Math.PI * k / kCount; // PI (back) -> 3*PI/2 (bottom) -> 2*PI (front)
                double lx = r * Math.Cos(theta);
                double lz = r * Math.Sin(theta);
                pL[k] = tf.TransformWheelHubPoint(lx, -w, lz);
                pR[k] = tf.TransformWheelHubPoint(lx, +w, lz);
                if (pL[k].z > maxBotZ) maxBotZ = pL[k].z;
                if (pR[k].z > maxBotZ) maxBotZ = pR[k].z;
            }
            if (zTop < maxBotZ + 0.5) zTop = maxBotZ + 0.5;

            for (int k = 0; k <= kCount; ++k) {
                botL[k] = mesh.AppendVertex(pL[k]);
                botR[k] = mesh.AppendVertex(pR[k]);
                topL[k] = mesh.AppendVertex(new Vector3d(pL[k].x, pL[k].y, zTop));
                topR[k] = mesh.AppendVertex(new Vector3d(pR[k].x, pR[k].y, zTop));
            }

            // Bottom lower-semicircle strip (outward normal points downward: -Z)
            for (int k = 0; k < kCount; ++k) {
                mesh.AppendTriangle(botL[k], botR[k], botR[k + 1]);
                mesh.AppendTriangle(botL[k], botR[k + 1], botL[k + 1]);
            }
            // Top horizontal cap at zTop (outward normal points upward: +Z)
            for (int k = 0; k < kCount; ++k) {
                mesh.AppendTriangle(topL[k], topL[k + 1], topR[k + 1]);
                mesh.AppendTriangle(topL[k], topR[k + 1], topR[k]);
            }
            // Left vertical wall (s = -w)
            for (int k = 0; k < kCount; ++k) {
                mesh.AppendTriangle(botL[k], botL[k + 1], topL[k + 1]);
                mesh.AppendTriangle(botL[k], topL[k + 1], topL[k]);
            }
            // Right vertical wall (s = +w)
            for (int k = 0; k < kCount; ++k) {
                mesh.AppendTriangle(botR[k], topR[k], topR[k + 1]);
                mesh.AppendTriangle(botR[k], topR[k + 1], botR[k + 1]);
            }
            // Back vertical end cap (k = 0)
            mesh.AppendTriangle(botL[0], topL[0], topR[0]);
            mesh.AppendTriangle(botL[0], topR[0], botR[0]);
            // Front vertical end cap (k = kCount)
            mesh.AppendTriangle(botL[kCount], botR[kCount], topR[kCount]);
            mesh.AppendTriangle(botL[kCount], topR[kCount], topL[kCount]);

            EnsureOutwardOrientation(mesh);
            return mesh;
        }

        /// <summary>
        /// Builds a closed, watertight, manifold, outward-oriented <see cref="DMesh3"/> representing the
        /// bucket-wheel circle swept from <see cref="WheelSweepSegment.StartPose"/> to <see cref="WheelSweepSegment.EndPose"/>.
        /// Computed as the exact 3D convex hull (via <see cref="ExactPredicates.Orient3d"/>) of the
        /// transformed wheel-circle lower-semicircle points and their vertical projections to the wheel top cap.
        /// Because every bottom point has its vertical projection at zTop included, the only upward-facing face
        /// is the flat top at zTop (zero artificial overhangs inside the wheel, exact I3 refusal above it, and
        /// zero batter face beyond the wheel teeth).
        /// </summary>
        public static DMesh3 BuildSweepSegmentCutter(
            ExcavatorSpec spec,
            WheelSweepSegment segment,
            double? topZOverride = null,
            int semicircleSegments = DefaultSemicircleSegments)
        {
            if (segment == null) return null;
            var tf0 = ComputeTransforms(spec, segment.StartPose);
            var tf1 = ComputeTransforms(spec, segment.EndPose);

            double hubDist2 = (tf1.WheelHubCenter - tf0.WheelHubCenter).LengthSquared;
            double dirDiff = (tf1.WheelRadialDir - tf0.WheelRadialDir).LengthSquared
                + (tf1.WheelAxis - tf0.WheelAxis).LengthSquared;
            if (hubDist2 < 1e-8 && dirDiff < 1e-8)
                return BuildSinglePoseWheelCutter(spec, segment.EndPose, topZOverride, semicircleSegments);

            int kCount = Math.Max(4, semicircleSegments);
            double zTop = Math.Max(tf0.TopBucketZ, tf1.TopBucketZ);
            if (topZOverride.HasValue && topZOverride.Value > zTop)
                zTop = topZOverride.Value;

            var bottomPts = new List<Vector3d>((kCount + 1) * 4);
            double maxBotZ = double.NegativeInfinity;

            void CollectBottom(in ExcavatorWheelTransforms tf)
            {
                double r = tf.WheelRadius;
                double w = tf.WheelHalfWidth;
                for (int k = 0; k <= kCount; ++k) {
                    double theta = Math.PI + Math.PI * k / kCount;
                    double lx = r * Math.Cos(theta);
                    double lz = r * Math.Sin(theta);
                    Vector3d pL = tf.TransformWheelHubPoint(lx, -w, lz);
                    Vector3d pR = tf.TransformWheelHubPoint(lx, +w, lz);
                    bottomPts.Add(pL);
                    bottomPts.Add(pR);
                    if (pL.z > maxBotZ) maxBotZ = pL.z;
                    if (pR.z > maxBotZ) maxBotZ = pR.z;
                }
            }

            CollectBottom(tf0);
            CollectBottom(tf1);
            if (zTop < maxBotZ + 0.5) zTop = maxBotZ + 0.5;

            var allPts = new List<Vector3d>(bottomPts.Count * 2);
            for (int i = 0; i < bottomPts.Count; ++i) {
                var p = bottomPts[i];
                allPts.Add(p);
                allPts.Add(new Vector3d(p.x, p.y, zTop));
            }

            DMesh3 hull = BuildExactConvexHull3D(allPts);
            if (hull == null || hull.TriangleCount < 4)
                return BuildSinglePoseWheelCutter(spec, segment.EndPose, topZOverride, semicircleSegments);

            EnsureOutwardOrientation(hull);
            return hull;
        }

        /// <summary>
        /// Coalesces one or more <see cref="WheelSweepSegment"/>s in sim-time order into ONE closed,
        /// watertight <see cref="DMesh3"/> cutter (the exact union of the per-segment sweeps) using a
        /// balanced binary merge tree of <see cref="ExactMeshBoolean.Operations.Union"/> (with lossless
        /// stationary deduplication, high-speed chord compression above 16 segments, and an O(V) disjoint-AABB fast path).
        /// </summary>
        public static DMesh3 CoalesceSweepCutters(
            ExcavatorSpec spec,
            IReadOnlyList<WheelSweepSegment> segments,
            double? topZOverride = null,
            int semicircleSegments = DefaultSemicircleSegments)
        {
            if (segments == null || segments.Count == 0) return null;

            // 1. Lossless deduplication of identical consecutive stationary poses (C(P) U C(P) == C(P))
            var dedup = new List<WheelSweepSegment>(segments.Count);
            for (int i = 0; i < segments.Count; ++i) {
                var s = segments[i];
                if (s == null) continue;
                if (dedup.Count > 0 && IsStationaryDuplicate(dedup[dedup.Count - 1], s))
                    continue;
                dedup.Add(s);
            }
            if (dedup.Count == 0) return null;

            // 2. For normal batches (<= 16 segments), union every individual canonical segment exact-for-exact.
            //    For extreme high-fun-speed bursts (> 16 segments in a single tick, e.g. 60x..360x), collapse
            //    contiguous co-directional sub-degree steps into bounded chord spans (<= 0.05 rad slew / <= 0.04 rad pitch / <= 3 m move)
            //    so union complexity stays O(1) per sweep degree and never explodes memory or CPU.
            IReadOnlyList<WheelSweepSegment> effective = dedup.Count <= 16 ? dedup : CompressHighSpeedChords(dedup);

            var pieces = new List<DMesh3>(effective.Count);
            for (int i = 0; i < effective.Count; ++i) {
                DMesh3 c = BuildSweepSegmentCutter(spec, effective[i], topZOverride, semicircleSegments);
                if (c != null && c.TriangleCount >= 4)
                    pieces.Add(c);
            }
            if (pieces.Count == 0) return null;
            if (pieces.Count == 1) return pieces[0];
            return UnionBalanced(pieces, 0, pieces.Count - 1);
        }

        static bool SamePose(in ExcavatorPoseState a, in ExcavatorPoseState b)
        {
            return Vector2.DistanceSquared(a.Pos, b.Pos) <= 1e-6f
                && Math.Abs(a.Z - b.Z) <= 1e-4
                && MathF.Abs(a.Yaw - b.Yaw) <= 1e-5f
                && MathF.Abs(a.BoomSlew - b.BoomSlew) <= 1e-5f
                && MathF.Abs(a.BoomPitch - b.BoomPitch) <= 1e-5f
                && MathF.Abs(a.GroundPitch - b.GroundPitch) <= 1e-5f
                && MathF.Abs(a.GroundRoll - b.GroundRoll) <= 1e-5f;
        }

        static bool IsStationaryDuplicate(WheelSweepSegment prev, WheelSweepSegment cur)
            => SamePose(cur.StartPose, cur.EndPose) && SamePose(prev.EndPose, cur.EndPose);

        static List<WheelSweepSegment> CompressHighSpeedChords(List<WheelSweepSegment> segs)
        {
            const float maxChordSlewRad = 0.055f;   // ~3.15 deg (sagitta < 0.03 m at 85 m reach)
            const float maxChordPitchRad = 0.045f;
            const float maxChordMoveM = 3.0f;

            var merged = new List<WheelSweepSegment>(Math.Max(4, segs.Count / 4));
            int i = 0;
            while (i < segs.Count) {
                var first = segs[i];
                var last = first;
                float accumSlew = MathF.Abs(WrapAngleDiff(first.EndPose.BoomSlew - first.StartPose.BoomSlew));
                float accumPitch = MathF.Abs(first.EndPose.BoomPitch - first.StartPose.BoomPitch);
                float accumMove = Vector2.Distance(first.StartPose.Pos, first.EndPose.Pos);
                int j = i + 1;
                while (j < segs.Count) {
                    var next = segs[j];
                    if (next.ReallyFunMode != first.ReallyFunMode || next.SlewSign != first.SlewSign) break;
                    if (!SamePose(last.EndPose, next.StartPose)) break;
                    float ds = MathF.Abs(WrapAngleDiff(next.EndPose.BoomSlew - next.StartPose.BoomSlew));
                    float dp = MathF.Abs(next.EndPose.BoomPitch - next.StartPose.BoomPitch);
                    float dm = Vector2.Distance(next.StartPose.Pos, next.EndPose.Pos);
                    if (accumSlew + ds > maxChordSlewRad || accumPitch + dp > maxChordPitchRad || accumMove + dm > maxChordMoveM)
                        break;
                    accumSlew += ds;
                    accumPitch += dp;
                    accumMove += dm;
                    last = next;
                    j++;
                }
                if (ReferenceEquals(first, last)) {
                    merged.Add(first);
                } else {
                    merged.Add(new WheelSweepSegment {
                        Seq = last.Seq,
                        UnitId = first.UnitId,
                        SimTimeStart = first.SimTimeStart,
                        SimTimeEnd = last.SimTimeEnd,
                        StartPose = first.StartPose,
                        EndPose = last.EndPose,
                        SlewSign = first.SlewSign,
                        IgnoreBreakdowns = first.IgnoreBreakdowns,
                        ReallyFunMode = first.ReallyFunMode
                    });
                }
                i = j;
            }
            return merged;
        }

        static float WrapAngleDiff(float a)
        {
            float r = MathF.IEEERemainder(a, 2f * MathF.PI);
            if (r > MathF.PI) r -= 2f * MathF.PI;
            else if (r < -MathF.PI) r += 2f * MathF.PI;
            return r;
        }

        /// <summary>
        /// Builds lightweight world-space triangle geometry for uncommitted pending wheel sweeps so the
        /// DirectX renderer can display immediate visual feedback ahead of asynchronous Boolean commits.
        /// </summary>
        public static void BuildPendingSweepOverlay(
            ExcavatorSpec spec,
            IReadOnlyList<WheelSweepSegment> segments,
            List<Vector3> outPositions,
            List<Vector3> outNormals,
            List<uint> outIndices)
        {
            outPositions.Clear();
            outNormals.Clear();
            outIndices.Clear();
            if (segments == null || segments.Count == 0) return;

            const int kSegs = 6;
            for (int si = 0; si < segments.Count; ++si) {
                var seg = segments[si];
                if (seg == null) continue;
                var tf = ComputeTransforms(spec, seg.EndPose);
                double r = tf.WheelRadius;
                double w = tf.WheelHalfWidth;
                double zTop = tf.TopBucketZ;

                uint baseV = (uint)outPositions.Count;
                for (int k = 0; k <= kSegs; ++k) {
                    double theta = Math.PI + Math.PI * k / kSegs;
                    double lx = r * Math.Cos(theta);
                    double lz = r * Math.Sin(theta);
                    Vector3d pL = tf.TransformWheelHubPoint(lx, -w, lz);
                    Vector3d pR = tf.TransformWheelHubPoint(lx, +w, lz);
                    Vector3 vL = new Vector3((float)pL.x, (float)pL.y, (float)pL.z);
                    Vector3 vR = new Vector3((float)pR.x, (float)pR.y, (float)pR.z);
                    Vector3 tL = new Vector3((float)pL.x, (float)pL.y, (float)zTop);
                    Vector3 tR = new Vector3((float)pR.x, (float)pR.y, (float)zTop);
                    Vector3 nRad = Vector3.Normalize(new Vector3((float)(tf.WheelRadialDir.x * Math.Cos(theta) + tf.WheelUpDir.x * Math.Sin(theta)),
                        (float)(tf.WheelRadialDir.y * Math.Cos(theta) + tf.WheelUpDir.y * Math.Sin(theta)),
                        (float)(tf.WheelRadialDir.z * Math.Cos(theta) + tf.WheelUpDir.z * Math.Sin(theta))));
                    outPositions.Add(vL); outNormals.Add(nRad);
                    outPositions.Add(vR); outNormals.Add(nRad);
                    outPositions.Add(tL); outNormals.Add(Vector3.UnitZ);
                    outPositions.Add(tR); outNormals.Add(Vector3.UnitZ);
                }

                for (int k = 0; k < kSegs; ++k) {
                    uint a0 = baseV + (uint)(k * 4);
                    uint a1 = baseV + (uint)((k + 1) * 4);
                    // Bottom semicircle ribbon
                    outIndices.Add(a0); outIndices.Add(a0 + 1); outIndices.Add(a1 + 1);
                    outIndices.Add(a0); outIndices.Add(a1 + 1); outIndices.Add(a1);
                    // Side ribbons
                    outIndices.Add(a0); outIndices.Add(a1); outIndices.Add(a1 + 2);
                    outIndices.Add(a0); outIndices.Add(a1 + 2); outIndices.Add(a0 + 2);
                    outIndices.Add(a0 + 1); outIndices.Add(a0 + 3); outIndices.Add(a1 + 3);
                    outIndices.Add(a0 + 1); outIndices.Add(a1 + 3); outIndices.Add(a1 + 1);
                }
            }
        }

        static DMesh3 UnionBalanced(List<DMesh3> pieces, int lo, int hi)
        {
            if (lo == hi) return pieces[lo];
            int mid = lo + (hi - lo) / 2;
            DMesh3 left = UnionBalanced(pieces, lo, mid);
            DMesh3 right = UnionBalanced(pieces, mid + 1, hi);
            return UnionTwoSolids(left, right);
        }

        static DMesh3 UnionTwoSolids(DMesh3 a, DMesh3 b)
        {
            if (a == null) return b;
            if (b == null) return a;
            if (!a.CachedBounds.Intersects(b.CachedBounds)) {
                var merged = new DMesh3(a);
                MeshEditor.Append(merged, b);
                return merged;
            }
            // SafeRounding = false avoids running MeshRoundingRepair at every intermediate union node;
            // ExactDigWorld runs full RepairAndCheck once on the final terrain chunk difference.
            var opRaw = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
            if (opRaw.Compute() && opRaw.Result != null && opRaw.Result.TriangleCount >= 4 && opRaw.Result.IsClosed()) {
                EnsureOutwardOrientation(opRaw.Result);
                return opRaw.Result;
            }
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            if (op.Compute() && op.Result != null && op.Result.TriangleCount >= 4 && op.Result.IsClosed()) {
                EnsureOutwardOrientation(op.Result);
                return op.Result;
            }
            // Disjoint append fallback should not happen for valid convex inputs, but keeps cutter closed
            var fallback = new DMesh3(a);
            MeshEditor.Append(fallback, b);
            return fallback;
        }

        /// <summary>
        /// Exact Beneath-Beyond 3D Convex Hull using <see cref="ExactPredicates.Orient3d"/>.
        /// Produces a guaranteed closed, manifold, outward-oriented, zero-degenerate-triangle <see cref="DMesh3"/>.
        /// </summary>
        internal static DMesh3 BuildExactConvexHull3D(IReadOnlyList<Vector3d> inputPts)
        {
            if (inputPts == null || inputPts.Count < 4) return null;

            // 1. Deduplicate near-identical points (1e-6 m tolerance)
            var pts = new List<Vector3d>(inputPts.Count);
            for (int i = 0; i < inputPts.Count; ++i) {
                var p = inputPts[i];
                if (!double.IsFinite(p.x) || !double.IsFinite(p.y) || !double.IsFinite(p.z)) continue;
                bool dup = false;
                for (int j = 0; j < pts.Count; ++j) {
                    if ((p - pts[j]).LengthSquared <= 1e-12) { dup = true; break; }
                }
                if (!dup) pts.Add(p);
            }
            if (pts.Count < 4) return null;

            // 2. Find an initial non-degenerate tetrahedron (i0, i1, i2, i3)
            int i0 = 0;
            for (int i = 1; i < pts.Count; ++i) {
                if (pts[i].x < pts[i0].x || (pts[i].x == pts[i0].x && (pts[i].y < pts[i0].y || (pts[i].y == pts[i0].y && pts[i].z < pts[i0].z))))
                    i0 = i;
            }
            int i1 = -1;
            double bestD2 = -1.0;
            for (int i = 0; i < pts.Count; ++i) {
                if (i == i0) continue;
                double d2 = (pts[i] - pts[i0]).LengthSquared;
                if (d2 > bestD2) { bestD2 = d2; i1 = i; }
            }
            if (i1 < 0 || bestD2 < 1e-12) return null;

            Vector3d e01 = pts[i1] - pts[i0];
            int i2 = -1;
            double bestArea2 = -1.0;
            for (int i = 0; i < pts.Count; ++i) {
                if (i == i0 || i == i1) continue;
                double a2 = e01.Cross(pts[i] - pts[i0]).LengthSquared;
                if (a2 > bestArea2) { bestArea2 = a2; i2 = i; }
            }
            if (i2 < 0 || bestArea2 < 1e-12) return null;

            Vector3d n012 = e01.Cross(pts[i2] - pts[i0]);
            int i3 = -1;
            double bestVol = 0.0;
            for (int i = 0; i < pts.Count; ++i) {
                if (i == i0 || i == i1 || i == i2) continue;
                int sgn = ExactPredicates.Orient3d(pts[i0], pts[i1], pts[i2], pts[i]);
                if (sgn == 0) continue;
                double v = Math.Abs(n012.Dot(pts[i] - pts[i0]));
                if (v > bestVol) { bestVol = v; i3 = i; }
            }
            if (i3 < 0) return null;

            // Ensure ExactPredicates.Orient3d(i0, i1, i2, i3) < 0 so i3 lies strictly inside CCW face (i0, i1, i2)
            if (ExactPredicates.Orient3d(pts[i0], pts[i1], pts[i2], pts[i3]) > 0) {
                (i1, i2) = (i2, i1);
            }

            var faces = new List<(int a, int b, int c)> {
                (i0, i1, i2),
                (i0, i3, i1),
                (i1, i3, i2),
                (i2, i3, i0)
            };

            // 3. Beneath-beyond incremental insertion using exact Orient3d (> 0 means p is strictly outside face)
            var visible = new List<int>(64);
            var visEdges = new HashSet<(int u, int v)>();
            for (int pi = 0; pi < pts.Count; ++pi) {
                if (pi == i0 || pi == i1 || pi == i2 || pi == i3) continue;
                var p = pts[pi];
                visible.Clear();
                for (int fi = 0; fi < faces.Count; ++fi) {
                    var (a, b, c) = faces[fi];
                    if (ExactPredicates.Orient3d(pts[a], pts[b], pts[c], p) > 0) {
                        visible.Add(fi);
                    }
                }
                if (visible.Count == 0) continue;

                visEdges.Clear();
                for (int k = 0; k < visible.Count; ++k) {
                    var (a, b, c) = faces[visible[k]];
                    visEdges.Add((a, b));
                    visEdges.Add((b, c));
                    visEdges.Add((c, a));
                }

                // Remove visible faces in descending index order
                for (int k = visible.Count - 1; k >= 0; --k)
                    faces.RemoveAt(visible[k]);

                // Horizon edges are directed edges (u, v) of visible faces whose reverse (v, u) is not in visEdges
                foreach (var (u, v) in visEdges) {
                    if (!visEdges.Contains((v, u)))
                        faces.Add((u, v, pi));
                }
            }

            // 4. Compact vertices into DMesh3
            var mesh = new DMesh3();
            var map = new Dictionary<int, int>(pts.Count);
            int MapVert(int idx)
            {
                if (!map.TryGetValue(idx, out int vid)) {
                    vid = mesh.AppendVertex(pts[idx]);
                    map[idx] = vid;
                }
                return vid;
            }
            for (int fi = 0; fi < faces.Count; ++fi) {
                var (a, b, c) = faces[fi];
                mesh.AppendTriangle(MapVert(a), MapVert(b), MapVert(c));
            }
            return mesh;
        }

        static void ComputeDoubleWheelBasis(
            ExcavatorSpec spec,
            ExcavatorPoseState pose,
            out Vector3d hubCenter,
            out Vector3d radDir,
            out Vector3d axisDir,
            out Vector3d upDir)
        {
            // Exact double-precision evaluation of the row-vector matrix product in ComputeTransforms:
            // v_world = v_local * Rz(0.08) * Rx(0.09) * T(relHub) * Ry(BoomPitch) * T(4,0,30) * Rz(BoomSlew) * Ry(-GroundPitch) * Rx(GroundRoll) * Rz(Yaw) * T(Pos, Z)
            static Vector3d RotX(Vector3d v, double a)
            {
                double c = Math.Cos(a), s = Math.Sin(a);
                // Matches System.Numerics.Matrix4x4.CreateRotationX(a) row-vector convention:
                // y' = y*c - z*s, z' = y*s + z*c
                return new Vector3d(v.x, v.y * c - v.z * s, v.y * s + v.z * c);
            }
            static Vector3d RotY(Vector3d v, double a)
            {
                double c = Math.Cos(a), s = Math.Sin(a);
                // Matches System.Numerics.Matrix4x4.CreateRotationY(a) row-vector convention:
                // x' = x*c + z*s, z' = -x*s + z*c
                return new Vector3d(v.x * c + v.z * s, v.y, -v.x * s + v.z * c);
            }
            static Vector3d RotZ(Vector3d v, double a)
            {
                double c = Math.Cos(a), s = Math.Sin(a);
                // Matches System.Numerics.Matrix4x4.CreateRotationZ(a) row-vector convention:
                // x' = x*c - y*s, y' = x*s + y*c
                return new Vector3d(v.x * c - v.y * s, v.x * s + v.y * c, v.z);
            }

            Vector3d ApplyDir(Vector3d v)
            {
                v = RotZ(v, WheelCantZRad);
                v = RotX(v, WheelCantXRad);
                v = RotY(v, pose.BoomPitch);
                v = RotZ(v, pose.BoomSlew);
                v = RotY(v, -pose.GroundPitch);
                v = RotX(v, pose.GroundRoll);
                v = RotZ(v, pose.Yaw);
                return v.Normalized;
            }

            Vector3 relHubF = WheelHubRelBoom(spec);
            Vector3d p = new Vector3d(relHubF.X, relHubF.Y, relHubF.Z);
            p = RotY(p, pose.BoomPitch);
            p += new Vector3d(BoomPivotLocal.X, BoomPivotLocal.Y, BoomPivotLocal.Z);
            p = RotZ(p, pose.BoomSlew);
            p = RotY(p, -pose.GroundPitch);
            p = RotX(p, pose.GroundRoll);
            p = RotZ(p, pose.Yaw);
            hubCenter = p + new Vector3d(pose.Pos.X, pose.Pos.Y, pose.Z);

            radDir = ApplyDir(new Vector3d(1.0, 0.0, 0.0));
            axisDir = ApplyDir(new Vector3d(0.0, 1.0, 0.0));
            upDir = ApplyDir(new Vector3d(0.0, 0.0, 1.0));
        }

        internal static double SignedVolume(DMesh3 m)
        {
            double v = 0.0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                v += a.Dot(b.Cross(c));
            }
            return v / 6.0;
        }

        static void EnsureOutwardOrientation(DMesh3 m)
        {
            if (m != null && SignedVolume(m) < 0.0)
                m.ReverseOrientation();
        }
    }

    /// <summary> What the machine must not drive or swing into, besides the ground: belts as ground segments, other machines as upright cylinders. </summary>
    public sealed class EgoObstacles
    {
        public static readonly EgoObstacles None = new EgoObstacles(Array.Empty<g3.Segment2d>(), Array.Empty<(Vector2, float)>());
        public readonly IReadOnlyList<g3.Segment2d> Belts;
        public readonly IReadOnlyList<(Vector2 Pos, float Radius)> Machines;
        public EgoObstacles(IReadOnlyList<g3.Segment2d> belts, IReadOnlyList<(Vector2, float)> machines)
        {
            Belts = belts;
            Machines = machines;
        }
    }

    /// <summary>
    /// How far the solid parts of the excavator are inside the ground, a belt or another machine at one pose. The parts follow the
    /// rendered machine (boom truss from the pivot to the wheel, counterweight boom, machinery deck, crawler footprint). The ground is
    /// read from the height grid, which needs no rebuild after a cut.
    /// </summary>
    public static class EgoContact
    {
        public enum Part { Wheel, Boom, Counterweight, Deck, Crawlers }
        public const float BeltClearHeightM = 5f;
        public const float BeltHalfWidthM = 3f;
        public const float MachineHeightM = 40f;

        public struct Depth
        {
            public double Ground;      // metres the boom, counterweight or deck is below the ground surface
            public double Wheel;       // metres the wheel is below it (measured only for a standing wheel)
            public Vector3 WheelAt;
            public double Belt;        // metres a part is inside the belt's strip
            public double Machine;     // metres a part is inside another machine
            public Vector3 GroundAt, BeltAt, MachineAt;
        }

        /// <summary> Depths of the boom, counterweight and deck (and the crawlers for belts and machines); the wheel is included only when <paramref name="wheelToo"/>. </summary>
        public static Depth Measure(DgmTileStore.TerrainHeightSnapshot snap, ExcavatorSpec spec, in ExcavatorPoseState pose, EgoObstacles obstacles, bool wheelToo)
        {
            var tf = ExcavatorWheelKinematics.ComputeTransforms(spec, pose);
            var d = new Depth();
            // boom truss: from the pivot to where the wheel begins
            Vector3 hubRel = ExcavatorWheelKinematics.WheelHubRelBoom(spec);
            float boomEnd = Math.Max(0f, 1f - 1.2f * (float)tf.WheelRadius / hubRel.Length());
            for (float t = 0.15f; t <= boomEnd + 1e-3f; t += 0.1f)
                Add(ref d, snap, obstacles, Vector3.Transform(hubRel * t, tf.BoomWorld), 1.6f, ground: true);
            foreach (float y in stackalloc float[] { -7f, 0f, 7f }) {
                foreach (float x in stackalloc float[] { -70f, -58f, -46f })
                    Add(ref d, snap, obstacles, Vector3.Transform(new Vector3(x, y, 26f), tf.SuperstructureWorld), 0f, ground: true);
                foreach (float x in stackalloc float[] { -29f, -6f, 17f })
                    Add(ref d, snap, obstacles, Vector3.Transform(new Vector3(x, 2f * y, 11f), tf.SuperstructureWorld), 0f, ground: true);
            }
            // crawlers stand on the ground (the slope limits guard that): only belts and machines
            foreach (float x in stackalloc float[] { -22f, 0f, 22f })
                foreach (float y in stackalloc float[] { -18f, 18f })
                    Add(ref d, snap, obstacles, Vector3.Transform(new Vector3(x, y, 2f), tf.UndercarriageWorld), 0f, ground: false);
            if (wheelToo) {
                double r = tf.WheelRadius;
                for (int i = -3; i <= 3; ++i) {
                    double lx = 0.3 * i * r;
                    double lz = -Math.Sqrt(r * r - lx * lx);
                    foreach (float side in stackalloc float[] { -1f, 1f }) {
                        var p = tf.TransformWheelHubPoint(lx, side * tf.WheelHalfWidth, lz);
                        var at = new Vector3((float)p.x, (float)p.y, (float)p.z);
                        float floor = snap.SampleHeight(at.X, at.Y);
                        if (floor - at.Z > d.Wheel) { d.Wheel = floor - at.Z; d.WheelAt = new Vector3(at.X, at.Y, floor); }
                        Add(ref d, snap, obstacles, at, 0f, ground: false);
                    }
                }
            }
            return d;
        }

        static void Add(ref Depth d, DgmTileStore.TerrainHeightSnapshot snap, EgoObstacles obstacles, Vector3 p, float radius, bool ground)
        {
            double floor = snap.SampleHeight(p.X, p.Y);
            double bottom = p.Z - radius;
            if (ground && floor - bottom > d.Ground) { d.Ground = floor - bottom; d.GroundAt = new Vector3(p.X, p.Y, (float)floor); }
            var q = new g3.Vector2d(p.X, p.Y);
            if (bottom < floor + BeltClearHeightM) {
                foreach (var belt in obstacles.Belts) {
                    double inside = BeltHalfWidthM + radius - Math.Sqrt(belt.DistanceSquared(q));
                    if (inside > d.Belt) { d.Belt = inside; d.BeltAt = p; }
                }
            }
            if (bottom < floor + MachineHeightM) {
                foreach (var (pos, machineRadius) in obstacles.Machines) {
                    double inside = machineRadius + radius - Vector2.Distance(pos, new Vector2(p.X, p.Y));
                    if (inside > d.Machine) { d.Machine = inside; d.MachineAt = p; }
                }
            }
        }
    }
}

using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using g3;
using gs;
using Xunit;
using Family = geometry3Sharp.Tests.SafeRoundingDegenerateInputTests.Family;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The inputs of the cluster-move spike (#1047 H3, MeshRoundingRepairClusterMoveTests) and the fingerprint of a repair (its mesh bit for
    /// bit and every counter, the effort included). Uses no API of the spike: the fingerprints of the flag-off identity test were taken with
    /// this file on master (bad184966)
    /// </summary>
    internal static class ClusterMoveFixtures
    {
        // an open square sheet at z over [-1, 1]^2 (two triangles, every vertex on the boundary)
        internal static void Sheet(DMesh3 m, double z = 0)
        {
            int a = m.AppendVertex(new Vector3d(-1, -1, z)), b = m.AppendVertex(new Vector3d(1, -1, z)), c = m.AppendVertex(new Vector3d(1, 1, z)), d = m.AppendVertex(new Vector3d(-1, 1, z));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
        }

        // a closed slab over [x0, x1] x [y0, y1] on an n by n grid, its bottom at zb, its top at zt
        internal static void Slab(DMesh3 m, double x0, double x1, double y0, double y1, int n, double zb, double zt)
        {
            int N = n + 1;
            var top = new int[N, N];
            var bot = new int[N, N];
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j) {
                    double x = x0 + (x1 - x0) * i / n, y = y0 + (y1 - y0) * j / n;
                    top[i, j] = m.AppendVertex(new Vector3d(x, y, zt));
                    bot[i, j] = m.AppendVertex(new Vector3d(x, y, zb));
                }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            Action<int, int, int, int> wall = (a0, a1, b0, b1) => { m.AppendTriangle(a0, b0, b1); m.AppendTriangle(a0, b1, a1); };
            for (int i = 0; i < n; ++i) {
                wall(top[i, 0], top[i + 1, 0], bot[i, 0], bot[i + 1, 0]);
                wall(top[i + 1, n], top[i, n], bot[i + 1, n], bot[i, n]);
                wall(top[0, i + 1], top[0, i], bot[0, i + 1], bot[0, i]);
                wall(top[n, i], top[n, i + 1], bot[n, i], bot[n, i + 1]);
            }
        }

        // a closed pyramid: a fan of k triangles around its center (its bottom, at z = tilt (x - center.x), facing down) and k sides up to the
        // apex at height h; returns the center and the apex
        internal static int[] Pyramid(DMesh3 m, Vector3d center, double radius, int k, double h, double tilt)
        {
            Func<double, double> z = (x) => tilt * (x - center.x);
            int c = m.AppendVertex(new Vector3d(center.x, center.y, z(center.x)));
            int apex = m.AppendVertex(new Vector3d(center.x, center.y, h));
            var rim = new int[k];
            for (int i = 0; i < k; ++i) {
                // (correctly rounded sin and cos: the platform's may differ by an ulp, and the cases depend on the bits)
                double x = center.x + radius * g3.CoreMathPort.CoreMath.Cos(2 * Math.PI * i / k), y = center.y + radius * g3.CoreMathPort.CoreMath.Sin(2 * Math.PI * i / k);
                rim[i] = m.AppendVertex(new Vector3d(x, y, z(x)));
            }
            for (int i = 0; i < k; ++i) {
                m.AppendTriangle(c, rim[(i + 1) % k], rim[i]);
                m.AppendTriangle(apex, rim[i], rim[(i + 1) % k]);
            }
            return new[] { c, apex };
        }

        internal const double Ulp1 = 1.0 / (1L << 53);

        // the known-gain case: a pyramid of 7 sides whose bottom lies on the top of a slab, tilted by 8 ulps per unit (it crosses the top
        // within ulps), the slab's vertices hard-fixed. No single corner of the pyramid separates its bottom from the slab without adding
        // a defect; the pyramid moved as one does
        internal static DMesh3 PyramidOnSlab(out int slabVertices, out int[] centerApex)
        {
            var m = new DMesh3();
            Slab(m, -1, 1, -1, 1, 1, -1, 0);
            slabVertices = m.MaxVertexID;
            centerApex = Pyramid(m, new Vector3d(0.25, -0.3, 0), 0.4, 7, 0.3, 8 * Ulp1);
            return m;
        }

        // the pyramid with its bottom exactly on an open sheet (coplanar contact): every triangle of the pyramid's bottom and sides touches
        // the sheet, which cannot move off its plane (boundary vertices only slide along the boundary)
        internal static DMesh3 PyramidOnSheet(out int sheetVertices, out int[] centerApex)
        {
            var m = new DMesh3();
            Sheet(m);
            sheetVertices = m.MaxVertexID;
            centerApex = Pyramid(m, new Vector3d(0.25, -0.3, 0), 0.4, 7, 0.3, 0);
            return m;
        }

        // the hub case: a pyramid of 66 sides (its bottom center and its apex have 66 edges, at least MeshRepairMetrics.DefaultHubDegree)
        // whose bottom lies on the top of a hard-fixed slab, tilted by -8 ulps per unit. The cluster move takes the center (a hub) with the
        // rim; the hub index, the hub batch, the star filter and the added star would see it as one point (they know only movedV, movedV2)
        internal static DMesh3 HubPyramidOnSlab(out int slabVertices, out int[] centerApex)
        {
            var m = new DMesh3();
            Slab(m, -1, 1, -1, 1, 1, -1, 0);
            slabVertices = m.MaxVertexID;
            centerApex = Pyramid(m, new Vector3d(0.25, -0.3, 0), 0.4, 66, 0.3, -8 * Ulp1);
            return m;
        }

        // the pyramid on the open sheet (PyramidOnSheet) and a tetrahedron inside it whose first vertex (a larger id) is at the position of
        // the pyramid's first rim vertex (SharedPositionsTouch: they touch there uncounted). Lifted off the sheet, the bottom crosses the
        // tetrahedron near that position: real intersections, which the canonical ids must not take for the shared vertex (the rim vertex
        // moved, it is no longer at the tetrahedron's vertex). The tetrahedron is to be hard-fixed (its vertices from tetFirst on)
        internal static DMesh3 PyramidOnSheetTetInside(out int tetFirst, out int[] centerApex)
        {
            var m = new DMesh3();
            Sheet(m);
            var center = new Vector3d(0.25, -0.3, 0);
            centerApex = Pyramid(m, center, 0.4, 7, 0.3, 0);
            Vector3d p = m.GetVertex(centerApex[1] + 1), inward = (center - p).Normalized;
            Vector3d side = inward.Cross(Vector3d.AxisZ).Normalized;
            int t0 = m.AppendVertex(p);
            int t1 = m.AppendVertex(p + 0.1 * inward + 0.03 * side + new Vector3d(0, 0, 0.01));
            int t2 = m.AppendVertex(p + 0.1 * inward - 0.03 * side + new Vector3d(0, 0, 0.01));
            int t3 = m.AppendVertex(p + 0.12 * inward + new Vector3d(0, 0, 0.04));
            m.AppendTriangle(t0, t2, t1); m.AppendTriangle(t0, t1, t3); m.AppendTriangle(t0, t3, t2); m.AppendTriangle(t1, t2, t3);
            tetFirst = t0;
            return m;
        }

        // a tetrahedron with its apex at apex (pointing down) and its top b, c, d; its vertex ids into ids
        internal static void Tet(DMesh3 m, Vector3d apex, Vector3d b, Vector3d c, Vector3d d, List<int> ids)
        {
            int a0 = m.AppendVertex(apex), b0 = m.AppendVertex(b), c0 = m.AppendVertex(c), d0 = m.AppendVertex(d);
            m.AppendTriangle(a0, c0, b0); m.AppendTriangle(a0, d0, c0); m.AppendTriangle(a0, b0, d0); m.AppendTriangle(b0, c0, d0);
            ids.AddRange(new[] { a0, b0, c0, d0 });
        }

        // a slab [0, 4] x [0, 1] x [0, 1] (16 by 16 cells) and two tetrahedra P (at x = 1) and Q (at x = 3) that poke 0.3 into its top
        internal static DMesh3 TwoTetsInSlab(out int slabVertices, out List<int> P, out List<int> Q)
        {
            var m = new DMesh3();
            Slab(m, 0, 4, 0, 1, 16, 0, 1);
            slabVertices = m.MaxVertexID;
            P = new List<int>();
            Q = new List<int>();
            Tet(m, new Vector3d(1, 0.5, 0.7), new Vector3d(0.7, 0.3, 1.2), new Vector3d(1.3, 0.35, 1.2), new Vector3d(0.95, 0.8, 1.2), P);
            Tet(m, new Vector3d(3.13, 0.53, 0.7), new Vector3d(2.7, 0.3, 1.2), new Vector3d(3.3, 0.35, 1.2), new Vector3d(2.95, 0.8, 1.2), Q);
            return m;
        }

        // a tetrahedron that pokes depth into a box (MeshRoundingRepairDiagnosticsTests)
        internal static DMesh3 PokedBox(double depth)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(1 - depth, 0.3, 0.6));
            int a = m.AppendVertex(new Vector3d(2, 0.1, 0.4)), b = m.AppendVertex(new Vector3d(2, 0.5, 0.4)), c = m.AppendVertex(new Vector3d(2, 0.3, 0.9));
            m.AppendTriangle(apex, a, b); m.AppendTriangle(apex, b, c); m.AppendTriangle(apex, c, a); m.AppendTriangle(a, c, b);
            MeshEditor.Append(m, DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One));
            return m;
        }

        // the raw result of a boolean of a sphere with degenerate pokes (SafeRoundingDegenerateInputTests), not rounded
        static DMesh3 Raw(DMesh3 m)
        {
            var raw = new ExactMeshBoolean(m, new DMesh3(), Ops.Union) { SafeRounding = false };
            Assert.True(raw.Compute(), raw.Error);
            return raw.Result;
        }

        // the direct inputs of the repair: name, mesh, settings
        internal static readonly Dictionary<string, Func<(DMesh3 mesh, Action<MeshRoundingRepair> setup)>> Inputs = new Dictionary<string, Func<(DMesh3, Action<MeshRoundingRepair>)>> {
            ["pyramid on slab"] = () => {
                DMesh3 m = PyramidOnSlab(out int n, out _);
                return (m, r => { r.FixedHard = true; r.FixedVertexF = v => v < n; });
            },
            ["pyramid on sheet"] = () => (PyramidOnSheet(out _, out _), null),
            ["hub pyramid on slab"] = () => {
                DMesh3 m = HubPyramidOnSlab(out int n, out _);
                return (m, r => { r.FixedHard = true; r.FixedVertexF = v => v < n; });
            },
            ["tet inside pyramid on sheet"] = () => {
                DMesh3 m = PyramidOnSheetTetInside(out int t0, out _);
                return (m, r => { r.SharedPositionsTouch = true; r.FixedHard = true; r.FixedVertexF = v => v >= t0; });
            },
            ["pyramid on sheet, shared positions"] = () => (PyramidOnSheet(out _, out _), r => r.SharedPositionsTouch = true),
            ["cluster one round"] = () => (Raw(SafeRoundingDegenerateInputTests.Make(Family.Cluster, 20, 3, 8)), r => { r.SharedPositionsTouch = true; r.MaxSearchRounds = 1; }),
            ["collinear"] = () => (SafeRoundingDegenerateInputTests.Make(Family.Collinear, 0, 1, 9), r => r.SharedPositionsTouch = true),
            ["poked deep"] = () => (PokedBox(1e-3), r => r.SharedPositionsTouch = true),
            ["poked shallow"] = () => (PokedBox(1e-9), r => r.SharedPositionsTouch = true),
            ["unwelded"] = () => (DegenerateFamilies.Make(DegenerateFamilies.Family.Unwelded, 30, 1, 9), null),
        };

        internal static IEnumerable<object[]> InputNames() { return Inputs.Keys.Select(k => new object[] { k }); }

        internal static MeshRoundingRepair Repair(string name, out DMesh3 mesh, Action<MeshRoundingRepair> extra = null)
        {
            var (input, setup) = Inputs[name]();
            mesh = new DMesh3(input);
            var r = new MeshRoundingRepair(mesh);
            setup?.Invoke(r);
            extra?.Invoke(r);
            r.Apply();
            return r;
        }

        // the boolean inputs: "plates <op> <e>", the plates of the joint move (MeshRoundingRepairTestsJointMove) turned by e; "pyramid <op>
        // <tilt in ulps> <k>", a slab and a pyramid of k sides on it (its bottom tilted)
        internal static ExactMeshBoolean Boolean(string name)
        {
            string[] parts = name.Split(' ');
            Ops op = parts[1] == "union" ? Ops.Union : parts[1] == "intersection" ? Ops.Intersection : Ops.Difference;
            double e = double.Parse(parts[2], System.Globalization.CultureInfo.InvariantCulture);
            DMesh3 a, b;
            if (parts[0] == "plates") {
                a = Plate(1, 0.2, null);
                b = Plate(3, 0.2, p => Rotated(p, e, -1.1 * e));
            } else {
                a = new DMesh3();
                Slab(a, -1, 1, -1, 1, 3, -1, 0);
                b = new DMesh3();
                Pyramid(b, new Vector3d(0.25, -0.3, 0), 0.4, int.Parse(parts[3]), 0.3, e * Ulp1);
            }
            var bo = new ExactMeshBoolean(a, b, op);
            bo.Compute();
            return bo;
        }

        internal static readonly string[] BooleanNames = { "plates difference 2e-9", "plates intersection 2e-9", "plates union 2e-9", "plates difference 1e-15",
            "pyramid difference 8 12", "pyramid intersection 64 7", "pyramid union 1024 12", "pyramid difference 1e6 7" };

        internal static IEnumerable<object[]> BooleanCases() { return BooleanNames.Select(k => new object[] { k }); }

        static double Sn(double x) { return g3.CoreMathPort.CoreMath.Sin(x); }
        static double Cs(double x) { return g3.CoreMathPort.CoreMath.Cos(x); }
        static readonly Vector3d Center = new Vector3d(0.5, 0.5, 0);

        static DMesh3 Plate(int n, double t, Func<Vector3d, Vector3d> map)
        {
            var m = new DMesh3();
            int N = n + 1;
            var top = new int[N, N];
            var bot = new int[N, N];
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j) {
                    double x = (double)i / n, y = (double)j / n, z = 0.05 * Sn(3 * x + 1) * Cs(2 * y);
                    Vector3d a = new Vector3d(x, y, z + t / 2), b = new Vector3d(x, y, z - t / 2);
                    top[i, j] = m.AppendVertex(map != null ? map(a) : a);
                    bot[i, j] = m.AppendVertex(map != null ? map(b) : b);
                }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            Action<int, int, int, int> wall = (a0, a1, b0, b1) => { m.AppendTriangle(a0, b0, b1); m.AppendTriangle(a0, b1, a1); };
            for (int i = 0; i < n; ++i) {
                wall(top[i, 0], top[i + 1, 0], bot[i, 0], bot[i + 1, 0]);
                wall(top[i + 1, n], top[i, n], bot[i + 1, n], bot[i, n]);
                wall(top[0, i + 1], top[0, i], bot[0, i + 1], bot[0, i]);
                wall(top[n, i], top[n, i + 1], bot[n, i], bot[n, i + 1]);
            }
            return m;
        }

        static Vector3d Rotated(Vector3d p, double ax, double ay)
        {
            Vector3d q = p - Center;
            double co = Cs(ax), si = Sn(ax);
            q = new Vector3d(q.x, co * q.y - si * q.z, si * q.y + co * q.z);
            co = Cs(ay);
            si = Sn(ay);
            q = new Vector3d(co * q.x + si * q.z, q.y, -si * q.x + co * q.z);
            return Center + q;
        }

        internal static string Print(DMesh3 m)
        {
            if (m == null)
                return "null";
            var sb = new StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                sb.Append(v).Append(':').Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',')
                    .Append(BitConverter.DoubleToInt64Bits(p.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';');
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                sb.Append(t).Append(':').Append(tv.a).Append(',').Append(tv.b).Append(',').Append(tv.c).Append(';');
            }
            return sb.ToString();
        }

        // what the repair reports, its effort included (MeshRoundingRepairDiagnosticsTests.Counters)
        internal static string Counters(MeshRoundingRepair r)
        {
            return string.Join(" ", new object[] {
                r.InitialDegenerate, r.InitialIntersections, r.RemainingDegenerate, r.RemainingIntersections, r.InitialFalseContacts, r.RemainingFalseContacts,
                r.Collapses, r.Flips, r.Moves, r.Zips, r.StripZips, r.PositionSearchMoves, r.JointMoves, r.VertexRemovals,
                r.PositionSearchProposals, r.JointSearchProposals, r.JointProbes, r.Evaluations, r.PairTests, r.ExactPairTests, r.ScanUnits,
                r.CountRejections, r.TieExits, r.EvaluationLimitReached, r.StoppedByPairTests, r.RemovedComponents, r.RemovedTriangles,
                BitConverter.DoubleToInt64Bits(r.MaxDrift), BitConverter.DoubleToInt64Bits(r.SmallestRejectedDrift),
                BitConverter.DoubleToInt64Bits(r.VolumeAfter), r.IsClean,
                r.CachedAccepts, r.ProposalsPastTheLimit, r.PairTestsChecked, r.FilterDecisions, r.JointMovesWithFixedCorner, r.NeutralContractions,
                r.GhostsMade, r.GhostsLost, r.CountRejectionTests });
        }

        // the mesh and the counters as one short hash
        internal static string Fingerprint(MeshRoundingRepair r, DMesh3 m)
        {
            using (var sha = SHA256.Create()) {
                byte[] h = sha.ComputeHash(Encoding.UTF8.GetBytes(Print(m) + "|" + Counters(r)));
                return BitConverter.ToString(h, 0, 12).Replace("-", "");
            }
        }
    }
}

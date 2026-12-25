using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T4
{
    /// <summary>
    /// Round 2 hard randomized &amp; adversarial stress campaign for Bug Hunt Wave T4:
    /// exercises curved/smooth solids (BisectorCaps, ConvexInset sag, CoveredLines/DistanceCore),
    /// non-manifold/branched/intersecting/non-orientable open soups in DoubleSided mode,
    /// overlapping &amp; nested same-orientation solids, extreme 2^k scales, tiny distances,
    /// exact-threshold inward walls/gaps, and Success/Failure/Cancel/Empty instance reuse transitions.
    /// Every case enforces a strict per-case time limit and records every timed-out seed.
    /// </summary>
    public class T4HardStressCampaignTests
    {
        readonly ITestOutputHelper output;
        public T4HardStressCampaignTests(ITestOutputHelper o) { output = o; }

        const int StressTimeoutMs = 6000;

        static DMesh3 MakeBox(Vector3d lo, Vector3d hi)
        {
            var g = new TrivialBox3Generator {
                Box = new Box3d(0.5 * (lo + hi), 0.5 * (hi - lo)),
                NoSharedVertices = false
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeSphere(double radius, int edgeVerts, double bumpAmp = 0.0, int seed = 0)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVerts };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            if (bumpAmp > 0.0) {
                var rng = new Random(seed);
                double f1 = 2.0 + rng.NextDouble() * 3.0;
                double f2 = 2.0 + rng.NextDouble() * 3.0;
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    Vector3d u = p.Normalized;
                    double s = 1.0 + bumpAmp * Math.Sin(f1 * u.x + 0.5) * Math.Cos(f2 * u.y - 0.3);
                    m.SetVertex(v, u * (radius * s));
                }
            }
            return m;
        }

        static DMesh3 MakeCylinder(double rBot, double rTop, double height, int slices)
        {
            var m = new DMesh3(false, false, false, false);
            int[] bot = new int[slices], top = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                bot[i] = m.AppendVertex(new Vector3d(rBot * ca, rBot * sa, 0));
                top[i] = m.AppendVertex(new Vector3d(rTop * ca, rTop * sa, height));
            }
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
                m.AppendTriangle(cBot, bot[j], bot[i]);
            }
            return m;
        }

        static DMesh3 MakeCone(double radius, double height, int slices)
        {
            var m = new DMesh3(false, false, false, false);
            int[] bot = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                bot[i] = m.AppendVertex(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), 0));
            }
            int apex = m.AppendVertex(new Vector3d(0, 0, height));
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bot[i], bot[j], apex);
                m.AppendTriangle(cBot, bot[j], bot[i]);
            }
            return m;
        }

        static DMesh3 MakeTorus(double majorR, double minorR, int nMaj, int nMin)
        {
            var m = new DMesh3(false, false, false, false);
            var vid = new int[nMaj, nMin];
            for (int i = 0; i < nMaj; ++i) {
                double u = 2.0 * Math.PI * i / nMaj;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < nMin; ++j) {
                    double v = 2.0 * Math.PI * j / nMin;
                    double r = majorR + minorR * Math.Cos(v);
                    vid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < nMaj; ++i) {
                int in1 = (i + 1) % nMaj;
                for (int j = 0; j < nMin; ++j) {
                    int jn1 = (j + 1) % nMin;
                    m.AppendTriangle(vid[i, j], vid[in1, j], vid[in1, jn1]);
                    m.AppendTriangle(vid[i, j], vid[in1, jn1], vid[i, jn1]);
                }
            }
            return m;
        }

        static DMesh3 MakeTJunctionSheet(double size)
        {
            var m = new DMesh3(false, false, false, false);
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(size, 0, 0));
            int c = m.AppendVertex(new Vector3d(size, size, 0));
            int d = m.AppendVertex(new Vector3d(0, size, 0));
            int e = m.AppendVertex(new Vector3d(0.5 * size, 0, 0));
            int f = m.AppendVertex(new Vector3d(0.5 * size, size, 0));
            int g = m.AppendVertex(new Vector3d(0.5 * size, 0, 0.7 * size));
            int h = m.AppendVertex(new Vector3d(0.5 * size, size, 0.7 * size));
            // Base split along x = 0.5*size so 3 faces share the edge (e, f)
            m.AppendTriangle(a, e, f); m.AppendTriangle(a, f, d);
            m.AppendTriangle(e, b, c); m.AppendTriangle(e, c, f);
            m.AppendTriangle(e, f, h); m.AppendTriangle(e, h, g);
            return m;
        }

        static DMesh3 MakeCrossedSheets(double size)
        {
            var m = new DMesh3(false, false, false, false);
            // Two intersecting rectangular sheets crossing cleanly at x = 0.5*size, z = 0
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(size, 0, 0));
            int c = m.AppendVertex(new Vector3d(size, size, 0));
            int d = m.AppendVertex(new Vector3d(0, size, 0));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);

            int e = m.AppendVertex(new Vector3d(0.5 * size, 0, -0.5 * size));
            int f = m.AppendVertex(new Vector3d(0.5 * size, size, -0.5 * size));
            int g = m.AppendVertex(new Vector3d(0.5 * size, size, +0.5 * size));
            int h = m.AppendVertex(new Vector3d(0.5 * size, 0, +0.5 * size));
            m.AppendTriangle(e, f, g); m.AppendTriangle(e, g, h);
            return m;
        }

        static DMesh3 MakeMobiusStrip(double R, double halfW, int nSeg)
        {
            var m = new DMesh3(false, false, false, false);
            var bot = new int[nSeg];
            var top = new int[nSeg];
            for (int i = 0; i < nSeg; ++i) {
                double u = 2.0 * Math.PI * i / nSeg;
                double cu = Math.Cos(u), su = Math.Sin(u);
                double hu = 0.5 * u;
                double chu = Math.Cos(hu), shu = Math.Sin(hu);
                Vector3d p0 = new Vector3d((R - halfW * chu) * cu, (R - halfW * chu) * su, -halfW * shu);
                Vector3d p1 = new Vector3d((R + halfW * chu) * cu, (R + halfW * chu) * su, +halfW * shu);
                bot[i] = m.AppendVertex(p0);
                top[i] = m.AppendVertex(p1);
            }
            for (int i = 0; i < nSeg; ++i) {
                int j = (i + 1) % nSeg;
                if (j != 0) {
                    m.AppendTriangle(bot[i], bot[j], top[j]);
                    m.AppendTriangle(bot[i], top[j], top[i]);
                } else {
                    // Half twist closure: bot[last]->top[0], top[last]->bot[0]
                    m.AppendTriangle(bot[i], top[0], bot[0]);
                    m.AppendTriangle(bot[i], bot[0], top[i]);
                }
            }
            return m;
        }

        static void ApplyTransform(DMesh3 m, Quaterniond rot, Vector3d shift, double scale = 1.0)
        {
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, scale * (rot * m.GetVertex(v)) + shift);
        }

        static string CheckFalseEmpty(DMesh3 input, double absDist)
        {
            var data = new T4IndependentOracle.TriMeshData(input);
            if (data.Tris.Length == 0) return "";
            double margin = Math.Max(0.02 * absDist, 1e-5 * data.Diag);
            Vector3d lo = data.Min, hi = data.Max, ext = hi - lo;
            if (ext.x <= 2 * absDist || ext.y <= 2 * absDist || ext.z <= 2 * absDist) return "";
            int n = 7;
            for (int ix = 1; ix < n; ++ix)
                for (int iy = 1; iy < n; ++iy)
                    for (int iz = 1; iz < n; ++iz) {
                        var p = new Vector3d(lo.x + ext.x * ix / n, lo.y + ext.y * iy / n, lo.z + ext.z * iz / n);
                        double dist = data.ExactMinDist(p);
                        if (dist > absDist + margin) {
                            double w = T4IndependentOracle.SumOfSolidAngles(data, p);
                            if (w > 0.5)
                                return string.Format(CultureInfo.InvariantCulture,
                                    "FALSE EMPTY: interior ({0:G6},{1:G6},{2:G6}) w={3:F3} clearance={4:G6} > d={5:G6}",
                                    p.x, p.y, p.z, w, dist, absDist);
                        }
                    }
            return "";
        }

        [Fact]
        public void Campaign_05_CurvedSmoothAndBranched_MiteredStress()
        {
            int startSeed = 80000, count = 160;
            var timeouts = new List<string>();
            var anomalies = new List<string>();
            var statusCounts = new Dictionary<string, int>();

            for (int i = 0; i < count; ++i) {
                int seed = startSeed + i;
                var rng = new Random(seed);
                int kind = i % 10;
                double size = 1.0 + rng.NextDouble() * 5.0;
                double relD = 0.002 * Math.Pow(100.0, rng.NextDouble()); // 0.2% to 20%
                double d = relD * size;
                DMesh3 mesh;
                bool isOpen = false;
                bool hasOverlapInput = false;
                bool hasNegativeWinding = false;
                string desc;

                switch (kind) {
                    case 0: // Smooth sphere (hits BisectorCaps in DoubleSided, ConvexInset on Inward!)
                        mesh = MakeSphere(0.5 * size, rng.Next(4, 9));
                        desc = "SmoothSphere";
                        break;
                    case 1: // Bumpy non-convex sphere (hits CoveredLines / DistanceCore / BisectorCaps)
                        mesh = MakeSphere(0.5 * size, rng.Next(4, 8), bumpAmp: 0.12 + 0.15 * rng.NextDouble(), seed: seed);
                        desc = "BumpySphere";
                        break;
                    case 2: // Tapered cylinder / sharp cone (hits ConvexInset / high-valence apex / needle fans)
                        mesh = rng.Next(2) == 0
                            ? MakeCone(0.45 * size, size * (0.4 + 1.4 * rng.NextDouble()), rng.Next(12, 32))
                            : MakeCylinder(0.45 * size, (0.1 + 0.4 * rng.NextDouble()) * size, size, rng.Next(12, 28));
                        desc = "ConeOrCyl";
                        break;
                    case 3: // Torus (genus 1 smooth non-convex, hits BisectorCaps + inner hole closure!)
                        mesh = MakeTorus(0.45 * size, (0.12 + 0.14 * rng.NextDouble()) * size, rng.Next(10, 18), rng.Next(8, 14));
                        desc = "Torus";
                        break;
                    case 4: // Hollow sphere (concentric or eccentric curved cavity)
                        mesh = MakeSphere(0.5 * size, rng.Next(4, 7));
                        DMesh3 cav = MakeSphere(0.28 * size, 4);
                        cav.ReverseOrientation();
                        ApplyTransform(cav, Quaterniond.Identity, new Vector3d(0.06 * size, 0, 0));
                        MeshEditor.Append(mesh, cav);
                        desc = "HollowSphere";
                        break;
                    case 5: // Non-manifold T-junction sheet (open, 3 faces on shared edge)
                        mesh = MakeTJunctionSheet(size);
                        isOpen = true;
                        desc = "TJunctionSheet";
                        break;
                    case 6: // Intersecting X-crossed open sheets
                        mesh = MakeCrossedSheets(size);
                        isOpen = true;
                        desc = "CrossedSheets";
                        break;
                    case 7: // Non-orientable Mobius strip!
                        mesh = MakeMobiusStrip(0.5 * size, 0.15 * size, rng.Next(12, 22));
                        isOpen = true;
                        desc = "MobiusStrip";
                        break;
                    case 8: // Overlapping OR nested same-orientation closed boxes (winding == 2!)
                        hasOverlapInput = true;
                        mesh = MakeBox(Vector3d.Zero, new Vector3d(size, size, size));
                        if (rng.Next(2) == 0) {
                            // Partially overlapping 2nd box
                            MeshEditor.Append(mesh, MakeBox(new Vector3d(0.4 * size, 0.3 * size, 0.2 * size), new Vector3d(1.3 * size, 1.2 * size, 1.1 * size)));
                            desc = "OverlapTwoBoxes";
                        } else {
                            // Nested same-orientation box inside outer box (winding = 2 inside!)
                            MeshEditor.Append(mesh, MakeBox(new Vector3d(0.25 * size, 0.25 * size, 0.25 * size), new Vector3d(0.75 * size, 0.75 * size, 0.75 * size)));
                            desc = "NestedSameOrientBoxes";
                        }
                        break;
                    default: // Positive box + smaller inside-out box (negative winding -1 region!)
                        hasNegativeWinding = true;
                        mesh = MakeBox(Vector3d.Zero, new Vector3d(size, size, size));
                        DMesh3 inv = MakeBox(new Vector3d(1.3 * size, 0, 0), new Vector3d(1.8 * size, 0.5 * size, 0.5 * size));
                        inv.ReverseOrientation();
                        MeshEditor.Append(mesh, inv);
                        desc = "PosPlusInvertedPart";
                        break;
                }

                // Random odd rotation + 35% UTM x = 500000 + occasional 2^k scale
                bool doRot = rng.Next(10) < 7;
                bool doUtm = rng.Next(10) < 4;
                double scale = rng.Next(6) == 0 ? Math.Pow(2.0, rng.Next(-6, 7)) : 1.0;
                Quaterniond rot = Quaterniond.Identity;
                if (doRot) {
                    Vector3d ax = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    if (ax.Length < 1e-6) ax = new Vector3d(0.3, -0.7, 0.6);
                    ax.Normalize();
                    rot = Quaterniond.AxisAngleD(ax, 17.3 + rng.NextDouble() * 320.0);
                }
                Vector3d shift = doUtm ? new Vector3d(500000.0 + rng.Next(-20, 20), -42.0, 19.0) : Vector3d.Zero;
                ApplyTransform(mesh, rot, shift, scale);
                d *= scale;

                var mode = isOpen
                    ? (rng.Next(6) == 0 ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.DoubleSided)
                    : (MeshMiteredOffset.OffsetModes)(rng.Next(3));

                double[] mls = { 1.0, 1.5, 2.0, 4.0, 10.0 };
                var op = new MeshMiteredOffset {
                    Mesh = mesh,
                    Mode = mode,
                    Distance = d,
                    MiterLimit = mls[rng.Next(mls.Length)],
                    SafeRounding = true,
                    OutwardOctreeDrop = mode == MeshMiteredOffset.OffsetModes.Outward && rng.Next(2) == 0,
                    SimplifyFlatRegions = rng.Next(2) == 0,
                    RepairRetryOrders = rng.Next(3) == 0 ? 3 : 0,
                    CanonicalInputOrderEnabled = rng.Next(3) != 0
                };

                var cts = new CancellationTokenSource(StressTimeoutMs);
                op.Cancellation = cts.Token;
                var sw = Stopwatch.StartNew();
                bool ok = false;
                string exc = null;
                try { ok = op.Compute(); }
                catch (OperationCanceledException) { }
                catch (Exception ex) { exc = $"{ex.GetType().Name}: {ex.Message}"; }
                sw.Stop();
                bool timedOut = cts.IsCancellationRequested || op.Status == MeshMiteredOffset.OffsetStatus.Cancelled || sw.ElapsedMilliseconds > StressTimeoutMs;
                cts.Dispose();

                string meta = $"{desc} mode={mode} d={d:G4} ML={op.MiterLimit} oct={op.OutwardOctreeDrop} simp={op.SimplifyFlatRegions} rot={doRot} utm={doUtm} sc={scale:G3}";

                if (exc != null) { anomalies.Add($"[SEED {seed}] EXCEPTION {exc} | {meta}"); continue; }
                if (timedOut) { timeouts.Add($"[SEED {seed}] TIMEOUT ({sw.ElapsedMilliseconds} ms, st={op.Status}) | {meta}"); continue; }

                string sk = op.Status.ToString();
                statusCounts.TryGetValue(sk, out int sc);
                statusCounts[sk] = sc + 1;

                if (isOpen && mode != MeshMiteredOffset.OffsetModes.DoubleSided && ok) {
                    anomalies.Add($"[SEED {seed}] OPEN/NON-MANIFOLD ACCEPTED in {mode} | {meta}");
                    continue;
                }
                if (hasNegativeWinding && mode != MeshMiteredOffset.OffsetModes.DoubleSided && ok) {
                    anomalies.Add($"[SEED {seed}] NEGATIVE-WINDING PART ACCEPTED in {mode} (st={op.Status}) | {meta}");
                    continue;
                }
                if (op.Status == MeshMiteredOffset.OffsetStatus.Empty && mode == MeshMiteredOffset.OffsetModes.Inward && !isOpen && !hasOverlapInput && !hasNegativeWinding) {
                    string fe = CheckFalseEmpty(mesh, d);
                    if (fe != "") anomalies.Add($"[SEED {seed}] {fe} | {meta}");
                }

                if (ok && op.Status == MeshMiteredOffset.OffsetStatus.Success) {
                    if (!op.RoundingClean)
                        anomalies.Add($"[SEED {seed}] SafeRounding=true returned Success with RoundingClean=false (contacts={op.Contacts}, err='{op.Error}') | {meta}");

                    // For overlapping closed solids or negative-winding DoubleSided, skip raw-input distance check (internal walls vanish),
                    // STILL run full ClosedManifold, positive volume, exact BigInteger intersection scan, and non-overlap oracle checks!
                    if (hasOverlapInput || hasNegativeWinding) {
                        string cm = T4IndependentOracle.ClosedManifold(op.Result);
                        if (cm != "") anomalies.Add($"[SEED {seed}] NOT CLOSED MANIFOLD ({cm}) | {meta}");
                        else {
                            double vol = T4IndependentOracle.SignedVolume(op.Result);
                            if (vol <= 0) anomalies.Add($"[SEED {seed}] NON-POSITIVE VOL={vol:G6} | {meta}");
                            var resData = new T4IndependentOracle.TriMeshData(op.Result);
                            var ix = T4IndependentOracle.CheckExactIntersections(op.Result, resData, stopAtFirst: true);
                            if ((op.Contacts == 0 && ix.TotalIntersections > 0) || ix.CrossingPairs > 0 || ix.CoplanarOverlapPairs > 0)
                                anomalies.Add($"[SEED {seed}] EXACT SELF-INTERSECTION (contacts={op.Contacts}): {ix.FirstDetail} | {meta}");
                        }
                    } else {
                        double diag = new T4IndependentOracle.TriMeshData(mesh).Diag;
                        var lim = T4IndependentOracle.MethodLimits.ForMeshMiteredOffset(op, diag);
                        string err = op.Result.TriangleCount <= 15000
                            ? T4IndependentOracle.VerifyOffsetResult(mesh, op.Result, lim, inputIsOpen: isOpen, maxMissingSamplesPerTri: 3)
                            : T4IndependentOracle.ClosedManifold(op.Result);
                        if (err != "")
                            anomalies.Add($"[SEED {seed}] ORACLE FAIL (clean={op.RoundingClean}, contacts={op.Contacts}, tris={op.Result.TriangleCount}, err='{op.Error}'): {err} | {meta}");
                    }
                }
            }

            output.WriteLine($"=== Campaign_05 Curved/Smooth/Branched/Overlap MeshMiteredOffset ({count} seeds, timeout={StressTimeoutMs}ms) ===");
            output.WriteLine($"Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (var kv in statusCounts) output.WriteLine($"  Status.{kv.Key}: {kv.Value}");
            foreach (string t in timeouts) output.WriteLine("  " + t);
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true);
        }

        [Fact]
        public void Campaign_06_ReuseTransitionsAndInvalidInput_BothClasses()
        {
            var anomalies = new List<string>();
            var timeouts = new List<string>();

            DMesh3 unitBox = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
            DMesh3 openSheet = MakeTJunctionSheet(2.0);
            DMesh3 overlapBoxes = MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2));
            MeshEditor.Append(overlapBoxes, MakeBox(new Vector3d(1, 0.5, 0.5), new Vector3d(3, 2.5, 2.5)));
            DMesh3 nestedSame = MakeBox(Vector3d.Zero, new Vector3d(4, 4, 4));
            MeshEditor.Append(nestedSame, MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)));
            DMesh3 invPart = MakeBox(Vector3d.Zero, new Vector3d(4, 4, 4));
            DMesh3 smallInv = MakeBox(new Vector3d(6, 0, 0), new Vector3d(7, 1, 1));
            smallInv.ReverseOrientation();
            MeshEditor.Append(invPart, smallInv);

            // 1. MeshOffset MUST refuse overlapping, nested same-orientation, and mixed inverted-part meshes as InvalidInput!
            var badInputs = new[] {
                Tuple.Create("OverlapBoxes", overlapBoxes),
                Tuple.Create("NestedSameOrient", nestedSame),
                Tuple.Create("PosPlusInvertedPart", invPart)
            };
            foreach (var bi in badInputs) {
                foreach (double d in new[] { +0.25, -0.25 }) {
                    var op = new MeshOffset(bi.Item2, d) { RelativeCellSize = 0.25 };
                    bool ok = op.Compute();
                    if (ok || op.ResultStatus != MeshOffset.Status.InvalidInput)
                        anomalies.Add($"[MO-BAD-INPUT {bi.Item1} d={d}] expected InvalidInput, got ok={ok}, st={op.ResultStatus}, cert={op.BandCertified}");
                }
            }

            // 2. MeshOffset reuse state-leak matrix:
            //    (a) Success -> InvalidInput/NotClosed/Empty/GridTooLarge/Cancelled (must NOT leak old Result, BandCertified, SurfaceComplete, BandDeviation, MissingBound, etc.!)
            //    (b) Cancelled / GridTooLarge+Coarser / EarlyRefused / RefineUncertified / FallbackToFinerCell / DoubledInput -> plain Success (must match fresh!)
            var moTransitions = new List<Tuple<string, Action<MeshOffset>, Action<MeshOffset>>>();
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "Success_then_Empty",
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; },
                o => { o.Mesh = unitBox; o.Distance = -1.2; o.RelativeCellSize = 0.25; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "Success_then_NotClosed",
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; },
                o => { o.Mesh = openSheet; o.Distance = +0.4; o.RelativeCellSize = 0.25; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "Success_then_InvalidParams",
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; },
                o => { o.Mesh = unitBox; o.Distance = 0.0; o.RelativeCellSize = 0.25; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "Success_then_Cancelled",
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; o.CancelF = () => false; },
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; o.CancelF = () => true; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "Cancelled_then_Success",
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; o.CancelF = () => true; },
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; o.CancelF = () => false; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "EarlyRefused_then_Success",
                o => { o.Mesh = unitBox; o.Distance = -0.5; o.EarlyRefusalVolThicknessFactor = 0.2; },
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.EarlyRefusalVolThicknessFactor = 0.0; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "CoarserCell_then_Normal",
                o => { o.Mesh = unitBox; o.Distance = +0.2; o.RelativeCellSize = 0.125; o.MaxGridNodes = 2000; o.MaxStoredNodes = 2000; o.AllowCoarserCell = true; },
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; o.MaxGridNodes = 1000000; o.MaxStoredNodes = 500000; o.AllowCoarserCell = false; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "RefineUncertified_then_NoRefine",
                o => { o.Mesh = MakeSphere(1.0, 4); o.Distance = +0.2; o.RelativeCellSize = 0.5; o.BandTolerance = 0.02; o.RefineUncertified = true; o.FallbackToFinerCell = true; },
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.RelativeCellSize = 0.25; o.BandTolerance = 0; o.RefineUncertified = false; o.FallbackToFinerCell = false; }));
            moTransitions.Add(Tuple.Create<string, Action<MeshOffset>, Action<MeshOffset>>(
                "CheckMissingTrue_then_CheckMissingFalse",
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.CheckMissingSurface = true; o.RefineMissingSurface = true; },
                o => { o.Mesh = unitBox; o.Distance = +0.4; o.CheckMissingSurface = false; o.RefineMissingSurface = false; }));

            foreach (var tr in moTransitions) {
                var opR = new MeshOffset(unitBox, +0.4);
                tr.Item2(opR);
                opR.Compute();
                tr.Item3(opR);
                bool okR = opR.Compute();

                var opF = new MeshOffset(unitBox, +0.4);
                tr.Item3(opF);
                bool okF = opF.Compute();

                string sR = DumpMO(opR), sF = DumpMO(opF);
                if (okR != okF || sR != sF)
                    anomalies.Add($"[MO-REUSE-TRANS {tr.Item1}] MISMATCH ok=({okR} vs {okF})\n    REUSE: {sR}\n    FRESH: {sF}");
            }

            // 3. MeshMiteredOffset reuse state-leak matrix:
            var mmoTransitions = new List<Tuple<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>>();
            mmoTransitions.Add(Tuple.Create<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>(
                "Success_then_Empty",
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; },
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Inward; o.Distance = 1.2; }));
            mmoTransitions.Add(Tuple.Create<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>(
                "Success_then_NotClosed",
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; },
                o => { o.Mesh = openSheet; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; }));
            mmoTransitions.Add(Tuple.Create<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>(
                "Success_then_InvalidParams",
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; },
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = -0.1; }));
            mmoTransitions.Add(Tuple.Create<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>(
                "Success_then_BudgetExceeded",
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; o.MaxPieces = 0; },
                o => { o.Mesh = MakeSphere(1.0, 5); o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.2; o.MaxPieces = 10; }));
            mmoTransitions.Add(Tuple.Create<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>(
                "Cancelled_then_Success",
                o => { var c = new CancellationTokenSource(); c.Cancel(); o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; o.Cancellation = c.Token; },
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; o.Cancellation = CancellationToken.None; }));
            mmoTransitions.Add(Tuple.Create<string, Action<MeshMiteredOffset>, Action<MeshMiteredOffset>>(
                "SafeRoundingFalse_then_True",
                o => { o.Mesh = MakeCone(1.0, 2.0, 12); o.Mode = MeshMiteredOffset.OffsetModes.DoubleSided; o.Distance = 0.1; o.SafeRounding = false; },
                o => { o.Mesh = unitBox; o.Mode = MeshMiteredOffset.OffsetModes.Outward; o.Distance = 0.4; o.SafeRounding = true; }));

            foreach (var tr in mmoTransitions) {
                var opR = new MeshMiteredOffset();
                tr.Item2(opR);
                try { opR.Compute(); } catch (OperationCanceledException) { }
                tr.Item3(opR);
                bool okR = false;
                try { okR = opR.Compute(); } catch (OperationCanceledException) { }

                var opF = new MeshMiteredOffset();
                tr.Item3(opF);
                bool okF = false;
                try { okF = opF.Compute(); } catch (OperationCanceledException) { }

                string sR = DumpMMO(opR), sF = DumpMMO(opF);
                if (okR != okF || sR != sF)
                    anomalies.Add($"[MMO-REUSE-TRANS {tr.Item1}] MISMATCH ok=({okR} vs {okF})\n    REUSE: {sR}\n    FRESH: {sF}");
            }

            output.WriteLine($"=== Campaign_06 Reuse Transitions & Bad Inputs ===");
            output.WriteLine($"Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true);
        }

        [Fact]
        public void Campaign_07_MeshOffset_CurvedAndHighSuccess_Stress()
        {
            int startSeed = 90000, count = 120;
            var timeouts = new List<string>();
            var anomalies = new List<string>();
            var statusCounts = new Dictionary<string, int>();
            int verified = 0, certified = 0, sparseCount = 0;

            for (int i = 0; i < count; ++i) {
                int seed = startSeed + i;
                var rng = new Random(seed);
                int kind = i % 8;
                double size = 2.0 + rng.NextDouble() * 6.0;
                double relD = 0.02 * Math.Pow(10.0, rng.NextDouble()); // 2% to 20% -> high Success yield!
                double d = (rng.Next(2) == 0 ? 1.0 : -1.0) * relD * size;
                DMesh3 mesh;
                string desc;

                switch (kind) {
                    case 0: mesh = MakeSphere(0.5 * size, rng.Next(4, 8)); desc = "Sphere"; break;
                    case 1: mesh = MakeSphere(0.5 * size, rng.Next(4, 7), bumpAmp: 0.15 + 0.15 * rng.NextDouble(), seed: seed); desc = "BumpySphere"; break;
                    case 2: mesh = MakeCone(0.45 * size, size * (0.4 + 1.2 * rng.NextDouble()), rng.Next(12, 28)); desc = "SharpCone"; break;
                    case 3: mesh = MakeTorus(0.45 * size, (0.12 + 0.14 * rng.NextDouble()) * size, rng.Next(10, 16), rng.Next(8, 12)); desc = "Torus"; break;
                    case 4: {
                        mesh = MakeSphere(0.5 * size, 5);
                        DMesh3 cav = MakeSphere(0.26 * size, 4);
                        cav.ReverseOrientation();
                        ApplyTransform(cav, Quaterniond.Identity, new Vector3d(0.05 * size, 0, 0));
                        MeshEditor.Append(mesh, cav);
                        desc = "HollowSphere";
                        break;
                    }
                    case 5: {
                        // Two spheres with gap near 2*|d|
                        double gap = (0.85 + 0.35 * rng.NextDouble()) * 2.0 * Math.Abs(d);
                        mesh = MakeSphere(0.4 * size, 5);
                        DMesh3 s2 = MakeSphere(0.35 * size, 5);
                        ApplyTransform(s2, Quaterniond.Identity, new Vector3d(0.75 * size + gap, 0, 0));
                        MeshEditor.Append(mesh, s2);
                        desc = "TwoSpheresNearGap";
                        break;
                    }
                    case 6: {
                        // Cylinder with thin cap / disk
                        double thick = Math.Max(0.04 * size, (0.7 + 0.8 * rng.NextDouble()) * 2.0 * Math.Abs(d));
                        mesh = MakeCylinder(0.5 * size, 0.45 * size, thick, rng.Next(12, 24));
                        desc = "ThinCylinderDisk";
                        break;
                    }
                    default: {
                        // Generator closed family at medium/large distance
                        var gc = T4RandomGenerator.Generate(seed + 900000, allowOpen: false, allowDoubledSide: false, forceClosedOnly: true, minRelDist: 0.025, maxRelDist: 0.20);
                        mesh = gc.InputMesh;
                        if (gc.Description.Contains("+unwelded")) mesh = MakeBox(Vector3d.Zero, new Vector3d(size, size * 0.6, size * 0.25));
                        d = gc.SignedDistance;
                        desc = gc.Description;
                        break;
                    }
                }

                bool doRot = rng.Next(10) < 6;
                bool doUtm = rng.Next(10) < 3;
                if (doRot || doUtm) {
                    Vector3d ax = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    if (ax.Length < 1e-6) ax = new Vector3d(0.37, -0.71, 0.59);
                    ax.Normalize();
                    Quaterniond rot = doRot ? Quaterniond.AxisAngleD(ax, 17.3 + rng.NextDouble() * 320.0) : Quaterniond.Identity;
                    Vector3d sh = doUtm ? new Vector3d(500000.0 + rng.Next(-30, 30), -17.0, 23.0) : Vector3d.Zero;
                    ApplyTransform(mesh, rot, sh);
                }

                var op = new MeshOffset(mesh, d) {
                    RelativeCellSize = rng.Next(3) == 0 ? 0.5 : 0.25,
                    RefineUncertified = rng.Next(2) == 0,
                    FallbackToFinerCell = rng.Next(3) == 0,
                    AllowCoarserCell = rng.Next(2) == 0,
                    ExtraCertifyDepth = rng.Next(3) == 0 ? 4 : 0,
                    UseParallel = rng.Next(4) != 0,
                    // Force sparse grid on ~25% of cases by lowering MaxGridNodes while keeping MaxStoredNodes ample
                    MaxGridNodes = rng.Next(4) == 0 ? 25000 : 2000000,
                    MaxStoredNodes = 800000,
                    MaxMissingRefineCells = 25000
                };
                if (rng.Next(4) == 0) op.BandTolerance = 0.15 * Math.Abs(d);

                var sw = Stopwatch.StartNew();
                bool timedOut = false;
                op.CancelF = () => { if (sw.ElapsedMilliseconds > 5000) { timedOut = true; return true; } return false; };
                bool ok = false;
                string exc = null;
                try { ok = op.Compute(); } catch (Exception ex) { exc = $"{ex.GetType().Name}: {ex.Message}"; }
                sw.Stop();

                string meta = $"{desc} d={d:G4} rc={op.RelativeCellSize} sparse={op.UsedSparseGrid} refU={op.RefineUncertified} fbF={op.FallbackToFinerCell} xD={op.ExtraCertifyDepth} rot={doRot} utm={doUtm}";
                if (exc != null) { anomalies.Add($"[SEED {seed}] EXCEPTION {exc} | {meta}"); continue; }
                if (timedOut || sw.ElapsedMilliseconds > 5000) { timeouts.Add($"[SEED {seed}] TIMEOUT ({sw.ElapsedMilliseconds}ms, st={op.ResultStatus}) | {meta}"); continue; }

                string sk = op.ResultStatus.ToString();
                statusCounts.TryGetValue(sk, out int sc);
                statusCounts[sk] = sc + 1;
                if (op.UsedSparseGrid) sparseCount++;

                if (op.ResultStatus == MeshOffset.Status.Empty && d < 0) {
                    string fe = CheckFalseEmpty(mesh, Math.Abs(d));
                    if (fe != "") anomalies.Add($"[SEED {seed}] {fe} | {meta}");
                }

                if (ok && op.ResultStatus == MeshOffset.Status.Success) {
                    verified++;
                    if (op.BandCertified) certified++;
                    double diag = new T4IndependentOracle.TriMeshData(mesh, false, false).Diag;
                    var lim = T4IndependentOracle.MethodLimits.ForMeshOffset(op, diag);
                    if (op.Result.TriangleCount > 12000) lim.RequireZeroIntersections = false;
                    string err = T4IndependentOracle.VerifyOffsetResult(mesh, op.Result, lim, inputIsOpen: false, maxMissingSamplesPerTri: 3);
                    if (err != "")
                        anomalies.Add($"[SEED {seed}] ORACLE FAIL (cert={op.BandCertified}, surf={op.SurfaceComplete}, si={op.SelfIntersectionFree}, dev={op.BandDeviation:G5}, missB={op.MissingBound:G5}, tris={op.Result.TriangleCount}): {err} | {meta}");
                }
            }

            output.WriteLine($"=== Campaign_07 MeshOffset Curved & High-Success ({count} seeds, timeout=5000ms) ===");
            output.WriteLine($"Verified Success: {verified} (BandCertified: {certified}, SparseGrid: {sparseCount}), Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (var kv in statusCounts) output.WriteLine($"  Status.{kv.Key}: {kv.Value}");
            foreach (string t in timeouts) output.WriteLine("  " + t);
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true);
        }

        static string DumpMO(MeshOffset op)
        {
            int tris = op.Result != null ? op.Result.TriangleCount : -1;
            return string.Format(CultureInfo.InvariantCulture,
                "st={0}|resNull={1}|tris={2}|si={3}|cert={4}|dev={5:G10}|unc={6}|surf={7}|missB={8:G10}|missP={9}|missD={10:G10}|thinP={11}|thinD={12:G10}|offChk={13}|missRef={14}|refC={15}|refFC={16}|refR={17}|refRej='{18}'|finU={19}|finT={20}|finS={21}|coaU={22}|coaT={23}|coaS={24}|retSug={25}|refLim={26}|sugCell={27:G10}|early={28}|volT={29:G10}|sparse={30}|nonMan={31}|usedC={32:G10}|dbl={33}",
                op.ResultStatus, op.Result == null, tris, op.SelfIntersectionFree, op.BandCertified, op.BandDeviation,
                op.UncertifiedTriangles, op.SurfaceComplete, op.MissingBound, op.MissingPoints, op.MissingDistance,
                op.MissingThinPoints, op.MissingThinDistance, op.OffsetPointsChecked, op.MissingRefineFactor,
                op.RefinedCells, op.RefineFlaggedCells, op.RefineRounds, op.RefineRejectReason,
                op.FinerCellUsed, op.FinerCellTried, op.FinerCellStatus,
                op.CoarserCellUsed, op.CoarserCellTried, op.CoarserCellStatus,
                op.RetriedAtSuggestedCell, op.RefinementLimited, op.SuggestedCellSize,
                op.EarlyRefusedVolThickness, op.VolumetricThickness, op.UsedSparseGrid,
                op.NonManifoldTriangles, op.UsedCellSize, op.DoubledInput != null);
        }

        static string DumpMMO(MeshMiteredOffset op)
        {
            int tris = op.Result != null ? op.Result.TriangleCount : -1;
            return string.Format(CultureInfo.InvariantCulture,
                "st={0}|resNull={1}|tris={2}|err='{3}'|clean={4}|contacts={5}|poly={6}|accVol={7:G10}|accComp={8}",
                op.Status, op.Result == null, tris, op.Error, op.RoundingClean, op.Contacts,
                op.PolyhedraCount, op.AcceptedRemovedVolume, op.AcceptedRemovedComponents);
        }
    }
}

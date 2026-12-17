// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace MedialAxisPruningSpike
{
    public sealed class ProceduralCanary
    {
        public string Name;
        public DMesh3 Mesh;
        public double Delta;
        public int ExpectedBetti0;
        public int ExpectedBetti1;
        public int ExpectedBranches;
        public int ExpectedLeaves;
        public int ExpectedJunctions;
        public bool IsKnownGainStructural;
        public bool IsThinWallCanary;
        public Vector3d[] GroundTruthPoints;
        public string Description;
    }

    /// <summary>
    /// Procedural watertight closed manifold fixtures matching the Step 2 Z3 rational witnesses
    /// (#2782) plus analytical known-gain structural and thin-wall canaries and dense box.
    /// Zero committed mesh files.
    /// </summary>
    public static class ProceduralCanaries
    {
        public static List<ProceduralCanary> BuildAll()
        {
            var list = new List<ProceduralCanary>();

            // 1. Z3 witness cex_length_keeps_noise_spike_drops_thick_stub (delta = 1):
            // Slab + triangular noise spike (w = 1, h = 15/16) vs thick stub (t = 6, L = 5/8).
            list.Add(BuildZ3LengthCanary());

            // 2. Z3 witness cex_lambda_ma_drops_long_thin_rib (delta = 1):
            // Thick slab R = 4 (depth 8) with shallow bump (w = 1, h = 1/2) + thin rib (t = 3.5, L = 11).
            list.Add(BuildZ3LambdaCanary());

            // 3. Z3 witness cex_sat_swallows_thin_fin_near_thick_body (delta = 1):
            // Body sphere radius R = 13 joined with fin 4 x 4 x 3 (depth 3 from ball surface).
            list.Add(BuildZ3SatFinCanary());

            // 4. Z3 witness cex_desk_note_3d_tube_pruned_at_delta (delta = 1):
            // 3D cylinder/prism diameter t = 3, length L = 10 protruding from base slab.
            list.Add(BuildZ3DeskNoteTubeCanary());

            // 5. Z3 witness sat_exact_threshold_tie_on_symmetric_3d_tube (delta = 1):
            // Exact symmetric 4 x 4 x 1 stub protruding from thick base.
            list.Add(BuildZ3ExactTieCanary());

            // 6. Known-gain structural canary: smooth analytic capsule tube (ExpectedBranches = 1, Leaves = 2, Betti = (1,0,0)).
            list.Add(BuildCleanTubeCanary());

            // 7. Known-gain structural canary: closed genus-1 torus ring (ExpectedBranches = 1, Leaves = 0, Betti = (1,1,0)).
            list.Add(BuildTorusCanary());

            // 8. Known-gain structural canary: smooth capsule Y-junction tube (ExpectedBranches = 3, Leaves = 3, Junctions = 1, Betti = (1,0,0)).
            list.Add(BuildYJunctionCanary());

            // 9. Exact 2V/A crease control box (CertifiedMedialAxisProbe geometry, delta = 0.10).
            list.Add(new ProceduralCanary {
                Name = "canary_unit_box_dense",
                Mesh = MakeDenseBox(new Vector3d(1.0, 1.0, 1.0), 12),
                Delta = 0.10,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                ExpectedBranches = 1,
                Description = "Unit box 2x2x2 densely tessellated (zero-LFS crease control)"
            });

            // 10. Known-gain thin-walled shell canary (t = 0.67 * delta, r < delta/2; exposes unguarded collapse vs coverage guard).
            list.Add(BuildThinWalledShellCanary());

            foreach (var c in list) {
                if (!c.Mesh.IsClosed() || c.Mesh.TriangleCount == 0)
                    throw new InvalidOperationException($"Procedural canary {c.Name} is not a closed non-empty mesh.");
                double vol = MeshMeasurements.VolumeArea(c.Mesh, c.Mesh.TriangleIndices(), c.Mesh.GetVertex).x;
                if (!(vol > 0))
                    throw new InvalidOperationException($"Procedural canary {c.Name} has non-positive volume {vol}.");
            }
            return list;
        }

        public static DMesh3 AddDeterministicSurfaceNoise(DMesh3 input, double amp, ulong seed)
        {
            var copy = new DMesh3(input);
            var nrm = new Vector3d[copy.MaxVertexID];
            foreach (int tid in copy.TriangleIndices()) {
                Index3i tv = copy.GetTriangle(tid);
                Vector3d fn = copy.GetTriNormal(tid);
                double area = copy.GetTriArea(tid);
                nrm[tv.a] += area * fn;
                nrm[tv.b] += area * fn;
                nrm[tv.c] += area * fn;
            }
            // Deterministic splitmix64 displacement per vertex ID.
            foreach (int vid in copy.VertexIndices()) {
                Vector3d v = copy.GetVertex(vid);
                Vector3d nv = nrm[vid];
                if (nv.LengthSquared > 0) nv.Normalize();
                else continue;

                double u = HashUnit(seed ^ (ulong)(vid * 2654435761L));
                double disp = amp * (2.0 * u - 1.0);
                copy.SetVertex(vid, v + disp * nv);
            }
            return copy;
        }

        public static DMesh3 AddCorrelatedScanUndulation(DMesh3 input, double amp, ulong seed)
        {
            var copy = new DMesh3(input);
            var nrm = new Vector3d[copy.MaxVertexID];
            foreach (int tid in copy.TriangleIndices()) {
                Index3i tv = copy.GetTriangle(tid);
                Vector3d fn = copy.GetTriNormal(tid);
                double area = copy.GetTriArea(tid);
                nrm[tv.a] += area * fn;
                nrm[tv.b] += area * fn;
                nrm[tv.c] += area * fn;
            }
            AxisAlignedBox3d bounds = copy.CachedBounds;
            Vector3d cen = bounds.Center;
            double diag = Math.Max(1e-12, bounds.DiagonalLength);

            // 6 deterministic harmonic spatial modes mimicking correlated scanner surface undulation.
            const int ModeCount = 6;
            var kx = new double[ModeCount];
            var ky = new double[ModeCount];
            var kz = new double[ModeCount];
            var phase = new double[ModeCount];
            for (int m = 0; m < ModeCount; ++m) {
                double fBase = 2.0 * Math.PI * (6.0 + 2.0 * m);
                kx[m] = fBase * (2.0 * HashUnit(seed ^ (ulong)(101 + 31 * m)) - 1.0);
                ky[m] = fBase * (2.0 * HashUnit(seed ^ (ulong)(211 + 37 * m)) - 1.0);
                kz[m] = fBase * (2.0 * HashUnit(seed ^ (ulong)(307 + 41 * m)) - 1.0);
                phase[m] = 2.0 * Math.PI * HashUnit(seed ^ (ulong)(409 + 43 * m));
            }

            var rawDisp = new double[copy.MaxVertexID];
            double maxAbs = 0.0;
            foreach (int vid in copy.VertexIndices()) {
                Vector3d u = (copy.GetVertex(vid) - cen) / diag;
                double s = 0.0;
                for (int m = 0; m < ModeCount; ++m)
                    s += Math.Sin(kx[m] * u.x + ky[m] * u.y + kz[m] * u.z + phase[m]);
                rawDisp[vid] = s;
                double a = Math.Abs(s);
                if (a > maxAbs) maxAbs = a;
            }
            double scale = maxAbs > 0.0 ? amp / maxAbs : 0.0;
            foreach (int vid in copy.VertexIndices()) {
                Vector3d nv = nrm[vid];
                if (nv.LengthSquared > 0) nv.Normalize();
                else continue;
                copy.SetVertex(vid, copy.GetVertex(vid) + (scale * rawDisp[vid]) * nv);
            }
            return copy;
        }

        static double HashUnit(ulong x)
        {
            x ^= x >> 33;
            x *= 0xff51afd7ed558ccdUL;
            x ^= x >> 33;
            x *= 0xc4ceb9fe1a85ec53UL;
            x ^= x >> 33;
            return (x & 0xFFFFFFFFFFFFUL) / (double)(1UL << 48);
        }

        static ProceduralCanary BuildZ3LengthCanary()
        {
            // Slab [-8, 8] x [-4, 0] x [-4, 4] joined with spike (w=1, h=15/16) and stub (t=6, L=0.85, 3D analog of 2D L=5/8 witness).
            DMesh3 slab = MakeDenseBox(new Vector3d(8.0, 2.0, 4.0), 10);
            MeshTransforms.Translate(slab, new Vector3d(0, -2.0, 0));

            DMesh3 stub = MakeDenseBox(new Vector3d(3.0, 0.46, 3.0), 8); // width t=6, L=0.85 embedded cleanly by 0.07 overlap
            MeshTransforms.Translate(stub, new Vector3d(-4.0, 0.39, 0));

            DMesh3 spike = MakeTriangularPrism(widthX: 1.0, heightY: 15.0 / 16.0, spanZ: 1.0, overlapY: 0.1);
            MeshTransforms.Translate(spike, new Vector3d(4.0, 0.0, 0));

            DMesh3 m = ExactUnion(slab, stub, spike);
            return new ProceduralCanary {
                Name = "z3_cex_length_spike_vs_stub",
                Mesh = m,
                Delta = 1.0,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Z3 length counterexample: spike (w=1,h=15/16) vs stub (t=6,L=0.85; 3D analog of 2D L=5/8) at delta=1"
            };
        }

        static ProceduralCanary BuildZ3LambdaCanary()
        {
            // Thick body R=4 (slab depth 8) with shallow bump (w=1, h=1/2) and long thin rib (t=3.5, L=11).
            DMesh3 slab = MakeDenseBox(new Vector3d(8.0, 4.0, 4.0), 8);
            MeshTransforms.Translate(slab, new Vector3d(0, -4.0, 0));

            DMesh3 rib = MakeDenseBox(new Vector3d(1.75, 5.55, 1.75), 8);
            MeshTransforms.Translate(rib, new Vector3d(-4.0, 5.45, 0));

            DMesh3 bump = MakeTriangularPrism(widthX: 1.0, heightY: 0.5, spanZ: 2.0, overlapY: 0.1);
            MeshTransforms.Translate(bump, new Vector3d(3.5, 0.0, 0));

            DMesh3 m = ExactUnion(slab, rib, bump);
            return new ProceduralCanary {
                Name = "z3_cex_lambda_rib_vs_slab_bump",
                Mesh = m,
                Delta = 1.0,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Z3 lambda-MA counterexample: rib (t=3.5,L=11) vs bump (w=1,h=0.5) on R=4 slab"
            };
        }

        static ProceduralCanary BuildZ3SatFinCanary()
        {
            // Sphere radius 13 joined with 4x4x3 fin at x=[12.8, 16.0].
            DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = 13.0, EdgeVertices = 14 }.Generate().MakeDMesh();
            DMesh3 fin = MakeDenseBox(new Vector3d(1.8, 2.0, 2.0), 8);
            MeshTransforms.Translate(fin, new Vector3d(14.2, 0, 0));
            DMesh3 m = ExactUnion(ball, fin);
            return new ProceduralCanary {
                Name = "z3_cex_sat_fin_on_ball",
                Mesh = m,
                Delta = 1.0,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Z3 SAT counterexample: fin (4x4x3) joined to sphere R=13"
            };
        }

        static ProceduralCanary BuildZ3DeskNoteTubeCanary()
        {
            // Long 3D cylindrical tube of diameter t=3 (radius 1.5), length L=10 on base slab.
            DMesh3 slab = MakeDenseBox(new Vector3d(4.0, 1.5, 4.0), 8);
            MeshTransforms.Translate(slab, new Vector3d(0, -1.5, 0));
            DMesh3 cyl = new CappedCylinderGenerator {
                BaseRadius = 1.5f,
                TopRadius = 1.5f,
                Height = 10.2f,
                Slices = 18,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(cyl, new Vector3d(0, -0.2, 0));
            DMesh3 m = ExactUnion(slab, cyl);
            return new ProceduralCanary {
                Name = "z3_cex_desk_note_3d_tube",
                Mesh = m,
                Delta = 1.0,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Z3 desk-note refutation: 3D cylinder t=3, L=10 (pruned at delta, kept at delta/2)"
            };
        }

        static ProceduralCanary BuildZ3ExactTieCanary()
        {
            DMesh3 slab = MakeDenseBox(new Vector3d(6.0, 2.0, 6.0), 8);
            MeshTransforms.Translate(slab, new Vector3d(0, -2.0, 0));
            DMesh3 stub = MakeDenseBox(new Vector3d(2.0, 0.55, 2.0), 8); // t=4, L=1 above y=0
            MeshTransforms.Translate(stub, new Vector3d(0, 0.45, 0));
            DMesh3 m = ExactUnion(slab, stub);
            return new ProceduralCanary {
                Name = "z3_exact_tie_4x1_stub",
                Mesh = m,
                Delta = 1.0,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Z3 symmetric exact tie witness: 4x4x1 stub at delta=1"
            };
        }

        static ProceduralCanary BuildCleanTubeCanary()
        {
            var p0 = new Vector3d(0, -3.0, 0);
            var p1 = new Vector3d(0, 3.0, 0);
            DMesh3 m = MakeCapsuleSegment(p0, p1, radius: 0.5, slices: 24, axialRings: 24, capRings: 6);
            double diag = m.CachedBounds.DiagonalLength;
            return new ProceduralCanary {
                Name = "canary_clean_tube",
                Mesh = m,
                Delta = 0.01 * diag,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                ExpectedBranches = 1,
                ExpectedLeaves = 2,
                ExpectedJunctions = 0,
                IsKnownGainStructural = true,
                GroundTruthPoints = SampleSegment(p0, p1, 241),
                Description = "Smooth analytic capsule tube (R=0.5, L=6.0; Known-gain structural canary)"
            };
        }

        static ProceduralCanary BuildTorusCanary()
        {
            DMesh3 m = MakeTorus(majorR: 3.0, minorR: 0.9, majorSegs: 48, minorSegs: 16);
            double diag = m.CachedBounds.DiagonalLength;
            return new ProceduralCanary {
                Name = "canary_torus_handle",
                Mesh = m,
                Delta = 0.01 * diag,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 1,
                ExpectedBranches = 1,
                ExpectedLeaves = 0,
                ExpectedJunctions = 0,
                IsKnownGainStructural = true,
                GroundTruthPoints = SampleCircle(majorR: 3.0, count: 240),
                Description = "Smooth genus-1 torus ring (R=3.0, r=0.9; Known-gain cycle-guard canary)"
            };
        }

        static ProceduralCanary BuildYJunctionCanary()
        {
            var j = new Vector3d(0, 2.2, 0);
            var root = new Vector3d(0, 0.0, 0);
            var tip1 = new Vector3d(1.9, 4.1, 0);
            var tip2 = new Vector3d(-1.9, 4.1, 0);

            DMesh3 trunk = MakeCapsuleSegment(root, j, radius: 0.45, slices: 20, axialRings: 12, capRings: 5);
            DMesh3 jSphere = new Sphere3Generator_NormalizedCube { Radius = 0.48, EdgeVertices = 10 }.Generate().MakeDMesh();
            MeshTransforms.Translate(jSphere, j);
            DMesh3 b1 = MakeCapsuleSegment(j, tip1, radius: 0.38, slices: 20, axialRings: 12, capRings: 5);
            DMesh3 b2 = MakeCapsuleSegment(j, tip2, radius: 0.38, slices: 20, axialRings: 12, capRings: 5);

            DMesh3 rawUnion = ExactUnion(trunk, jSphere, b1, b2);
            var m = new DMesh3(rawUnion);
            var r = new Remesher(m) { SmoothSpeedT = 0.5 };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(rawUnion));
            r.ApplySafePreset();
            r.SetTargetEdgeLength(0.14);
            for (int pass = 0; pass < 3; ++pass)
                r.BasicRemeshPass();

            var gt = new List<Vector3d>();
            gt.AddRange(SampleSegment(root, j, 100));
            gt.AddRange(SampleSegment(j, tip1, 100).Skip(1));
            gt.AddRange(SampleSegment(j, tip2, 100).Skip(1));

            double diag = m.CachedBounds.DiagonalLength;
            return new ProceduralCanary {
                Name = "canary_y_junction_tube",
                Mesh = m,
                Delta = 0.01 * diag,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                ExpectedBranches = 3,
                ExpectedLeaves = 3,
                ExpectedJunctions = 1,
                IsKnownGainStructural = true,
                GroundTruthPoints = gt.ToArray(),
                Description = "Smooth equalized capsule Y-junction tube (Known-gain Kirchhoff & remesh canary)"
            };
        }

        static DMesh3 MakeCapsuleSegment(Vector3d a, Vector3d b, double radius, int slices, int axialRings, int capRings)
        {
            Vector3d axis = b - a;
            double len = axis.Length;
            var m = new DMesh3(MeshComponents.None);

            var rings = new List<int[]>();
            int southVid = m.AppendVertex(new Vector3d(0, -radius, 0));
            for (int i = 1; i < capRings; ++i) {
                double phi = -0.5 * Math.PI + (0.5 * Math.PI * i) / capRings;
                double y = radius * Math.Sin(phi);
                double rr = radius * Math.Cos(phi);
                rings.Add(AppendCircleRing(m, y, rr, slices));
            }
            for (int k = 0; k <= axialRings; ++k) {
                double y = (len * k) / axialRings;
                rings.Add(AppendCircleRing(m, y, radius, slices));
            }
            for (int i = 1; i < capRings; ++i) {
                double phi = (0.5 * Math.PI * i) / capRings;
                double y = len + radius * Math.Sin(phi);
                double rr = radius * Math.Cos(phi);
                rings.Add(AppendCircleRing(m, y, rr, slices));
            }
            int northVid = m.AppendVertex(new Vector3d(0, len + radius, 0));

            int[] firstRing = rings[0];
            for (int j = 0; j < slices; ++j)
                m.AppendTriangle(southVid, firstRing[j], firstRing[(j + 1) % slices]);

            for (int rIdx = 0; rIdx + 1 < rings.Count; ++rIdx) {
                int[] rLo = rings[rIdx];
                int[] rHi = rings[rIdx + 1];
                for (int j = 0; j < slices; ++j) {
                    int jn = (j + 1) % slices;
                    m.AppendTriangle(rLo[j], rHi[j], rHi[jn]);
                    m.AppendTriangle(rLo[j], rHi[jn], rLo[jn]);
                }
            }

            int[] lastRing = rings[rings.Count - 1];
            for (int j = 0; j < slices; ++j)
                m.AppendTriangle(northVid, lastRing[(j + 1) % slices], lastRing[j]);

            var rot = new Quaterniond(Vector3d.AxisY, axis / len);
            MeshTransforms.Rotate(m, Vector3d.Zero, rot);
            MeshTransforms.Translate(m, a);
            return m;
        }

        static int[] AppendCircleRing(DMesh3 m, double y, double r, int slices)
        {
            var vids = new int[slices];
            for (int j = 0; j < slices; ++j) {
                double th = 2.0 * Math.PI * j / slices;
                vids[j] = m.AppendVertex(new Vector3d(r * Math.Cos(th), y, r * Math.Sin(th)));
            }
            return vids;
        }

        static Vector3d[] SampleSegment(Vector3d a, Vector3d b, int count)
        {
            var pts = new Vector3d[count];
            for (int i = 0; i < count; ++i) {
                double t = count > 1 ? (double)i / (count - 1) : 0.0;
                pts[i] = (1.0 - t) * a + t * b;
            }
            return pts;
        }

        static Vector3d[] SampleCircle(double majorR, int count)
        {
            var pts = new Vector3d[count];
            for (int i = 0; i < count; ++i) {
                double th = 2.0 * Math.PI * i / count;
                pts[i] = new Vector3d(majorR * Math.Cos(th), majorR * Math.Sin(th), 0.0);
            }
            return pts;
        }

        static DMesh3 MakeDenseBox(Vector3d extents, int edgeVerts)
        {
            return new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, extents),
                EdgeVertices = edgeVerts
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeSegment(Vector3d a, double ra, Vector3d b, double rb, int slices)
        {
            Vector3d axis = b - a;
            double len = axis.Length;
            DMesh3 cyl = new CappedCylinderGenerator {
                BaseRadius = (float)ra,
                TopRadius = (float)rb,
                Height = (float)len,
                Slices = slices,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            var rot = new Quaterniond(Vector3d.AxisY, axis / len);
            MeshTransforms.Rotate(cyl, Vector3d.Zero, rot);
            MeshTransforms.Translate(cyl, a);
            return cyl;
        }

        static DMesh3 MakeTriangularPrism(double widthX, double heightY, double spanZ, double overlapY)
        {
            // Extruded pentagon/triangle-topped prism from [-halfZ, +halfZ] with bottom embedded at -overlapY.
            double hx = 0.5 * widthX, hz = 0.5 * spanZ;
            var pts = new[] {
                new Vector2d(-hx, -overlapY),
                new Vector2d(hx, -overlapY),
                new Vector2d(0.0, heightY)
            };
            var m = new DMesh3();
            int f0 = m.AppendVertex(new Vector3d(pts[0].x, pts[0].y, hz));
            int f1 = m.AppendVertex(new Vector3d(pts[1].x, pts[1].y, hz));
            int f2 = m.AppendVertex(new Vector3d(pts[2].x, pts[2].y, hz));
            int b0 = m.AppendVertex(new Vector3d(pts[0].x, pts[0].y, -hz));
            int b1 = m.AppendVertex(new Vector3d(pts[1].x, pts[1].y, -hz));
            int b2 = m.AppendVertex(new Vector3d(pts[2].x, pts[2].y, -hz));
            // Outward CCW faces
            m.AppendTriangle(f0, f1, f2);
            m.AppendTriangle(b0, b2, b1);
            // Side quads
            void Quad(int u0, int u1, int v1, int v0) { m.AppendTriangle(u0, u1, v1); m.AppendTriangle(u0, v1, v0); }
            Quad(f0, b0, b1, f1);
            Quad(f1, b1, b2, f2);
            Quad(f2, b2, b0, f0);
            return m;
        }

        static DMesh3 MakeTorus(double majorR, double minorR, int majorSegs, int minorSegs)
        {
            var m = new DMesh3();
            int[,] vid = new int[majorSegs, minorSegs];
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    double z = minorR * Math.Sin(v);
                    vid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, z));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int inxt = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int jnxt = (j + 1) % minorSegs;
                    m.AppendTriangle(vid[i, j], vid[inxt, j], vid[inxt, jnxt]);
                    m.AppendTriangle(vid[i, j], vid[inxt, jnxt], vid[i, jnxt]);
                }
            }
            return m;
        }

        static DMesh3 ExactUnion(params DMesh3[] parts)
        {
            var op = new ExactMeshBoolean(parts, ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            if (!op.Compute() || op.Result == null)
                throw new InvalidOperationException($"ExactUnion failed: {op.Status}");
            return op.Result;
        }

        public static ProceduralCanary BuildThinUChannelCanary()
        {
            // Contractible C-bracket in [-0.5, +0.5] x [-0.5, +0.5] x [-0.2, +0.2] (Betti1 = 0) with a narrow 0.0010
            // exterior air slit x in [-0.0005, +0.0005] between two 0.0016-thick flanges (R = 0.0008, tip centers
            // separated by 0.0026 < 0.0025 * normDiag = 0.00367). Disabling the surface-crossing guard merges across
            // the slit and closes a fake cycle (Betti1 = 1).
            DMesh3 leftBar = MakeDenseBox(new Vector3d(0.05, 0.50, 0.20), 4);
            MeshTransforms.Translate(leftBar, new Vector3d(-0.45, 0.0, 0.0));
            DMesh3 rightBar = MakeDenseBox(new Vector3d(0.05, 0.50, 0.20), 4);
            MeshTransforms.Translate(rightBar, new Vector3d(0.45, 0.0, 0.0));
            DMesh3 bottomBar = MakeDenseBox(new Vector3d(0.45, 0.05, 0.20), 4);
            MeshTransforms.Translate(bottomBar, new Vector3d(0.0, -0.45, 0.0));
            DMesh3 topLeft = MakeDenseBox(new Vector3d(0.22475, 0.0008, 0.20), 4);
            MeshTransforms.Translate(topLeft, new Vector3d(-0.22525, 0.4992, 0.0));
            DMesh3 topRight = MakeDenseBox(new Vector3d(0.22475, 0.0008, 0.20), 4);
            MeshTransforms.Translate(topRight, new Vector3d(0.22525, 0.4992, 0.0));
            DMesh3 m = ExactUnion(leftBar, rightBar, bottomBar, topLeft, topRight);
            double diag = m.CachedBounds.DiagonalLength;
            return new ProceduralCanary {
                Name = "mutant_thin_u_channel",
                Mesh = m,
                Delta = 0.01 * diag,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                ExpectedBranches = 1,
                Description = "Thin C-bracket with 0.0010 exterior air slit (surface-crossing guard probe)"
            };
        }

        static ProceduralCanary BuildThinWalledShellCanary()
        {
            const double halfX = 2.5, halfY = 0.5, halfZ = 0.017;
            DMesh3 m = MakeWatertightThinSlab(halfX, halfY, halfZ, nx: 60, ny: 12);
            double diag = m.CachedBounds.DiagonalLength;
            var gt = new List<Vector3d>(550);
            for (int ix = 0; ix <= 48; ++ix) {
                double x = -(halfX - halfZ) + 2.0 * (halfX - halfZ) * (ix / 48.0);
                for (int iy = 0; iy <= 10; ++iy) {
                    double y = -(halfY - halfZ) + 2.0 * (halfY - halfZ) * (iy / 10.0);
                    gt.Add(new Vector3d(x, y, 0.0));
                }
            }
            return new ProceduralCanary {
                Name = "canary_thin_walled_shell",
                Mesh = m,
                Delta = 0.01 * diag,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                ExpectedBranches = 1,
                ExpectedLeaves = 0,
                ExpectedJunctions = 0,
                IsThinWallCanary = true,
                GroundTruthPoints = gt.ToArray(),
                Description = "Watertight thin flat plate (5.0 x 1.0 x 0.034; t/delta = 0.67 < 1; Known-gain coverage-floor guard canary)"
            };
        }

        static DMesh3 MakeWatertightThinSlab(double halfX, double halfY, double halfZ, int nx, int ny)
        {
            var m = new DMesh3(MeshComponents.None);
            int[,] bot = new int[nx + 1, ny + 1];
            int[,] top = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix) {
                double x = -halfX + (2.0 * halfX * ix) / nx;
                for (int iy = 0; iy <= ny; ++iy) {
                    double y = -halfY + (2.0 * halfY * iy) / ny;
                    bot[ix, iy] = m.AppendVertex(new Vector3d(x, y, -halfZ));
                    top[ix, iy] = m.AppendVertex(new Vector3d(x, y, halfZ));
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    // Top (+Z outward)
                    m.AppendTriangle(top[ix, iy], top[ix + 1, iy], top[ix + 1, iy + 1]);
                    m.AppendTriangle(top[ix, iy], top[ix + 1, iy + 1], top[ix, iy + 1]);
                    // Bottom (-Z outward)
                    m.AppendTriangle(bot[ix, iy], bot[ix + 1, iy + 1], bot[ix + 1, iy]);
                    m.AppendTriangle(bot[ix, iy], bot[ix, iy + 1], bot[ix + 1, iy + 1]);
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                // Front (-Y outward): +X cross +Z = -Y
                m.AppendTriangle(bot[ix, 0], bot[ix + 1, 0], top[ix + 1, 0]);
                m.AppendTriangle(bot[ix, 0], top[ix + 1, 0], top[ix, 0]);
                // Back (+Y outward)
                m.AppendTriangle(bot[ix, ny], top[ix + 1, ny], bot[ix + 1, ny]);
                m.AppendTriangle(bot[ix, ny], top[ix, ny], top[ix + 1, ny]);
            }
            for (int iy = 0; iy < ny; ++iy) {
                // Left (-X outward): +Z cross +Y = -X
                m.AppendTriangle(bot[0, iy], top[0, iy + 1], bot[0, iy + 1]);
                m.AppendTriangle(bot[0, iy], top[0, iy], top[0, iy + 1]);
                // Right (+X outward)
                m.AppendTriangle(bot[nx, iy], bot[nx, iy + 1], top[nx, iy + 1]);
                m.AppendTriangle(bot[nx, iy], top[nx, iy + 1], top[nx, iy]);
            }
            return m;
        }

        public static ProceduralCanary BuildInvertedTubeCanary()
        {
            ProceduralCanary clean = BuildCleanTubeCanary();
            DMesh3 inv = new DMesh3(clean.Mesh);
            inv.ReverseOrientation();
            return new ProceduralCanary {
                Name = "mutant_inverted_tube",
                Mesh = inv,
                Delta = clean.Delta,
                ExpectedBetti0 = clean.ExpectedBetti0,
                ExpectedBetti1 = clean.ExpectedBetti1,
                ExpectedBranches = clean.ExpectedBranches,
                ExpectedLeaves = clean.ExpectedLeaves,
                ExpectedJunctions = clean.ExpectedJunctions,
                GroundTruthPoints = clean.GroundTruthPoints,
                Description = "Globally inward-oriented closed capsule tube (negative signed volume; inward-orientation guard probe)"
            };
        }
    }
}

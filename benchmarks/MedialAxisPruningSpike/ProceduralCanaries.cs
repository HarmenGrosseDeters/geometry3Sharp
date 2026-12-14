// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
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
        public string Description;
    }

    /// <summary>
    /// Procedural watertight closed manifold fixtures matching the Step 2 Z3 rational witnesses
    /// (#2782) plus known-skeleton canonical solids (cube, cylinder, torus handle, NeuronSkeletonProbe).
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

            // 6. Smooth cylinder (beta0 = 1, beta1 = 0) and noisy cylinder (delta = 0.04 on diameter 2).
            list.Add(new ProceduralCanary {
                Name = "canary_cylinder_clean",
                Mesh = MakeDenseBox(new Vector3d(1.0, 3.0, 1.0), 14),
                Delta = 0.15,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Clean dense bar 2x6x2 (medial sheet, genus 0)"
            });

            // 7. Closed genus-1 square torus ring (expected topological handle beta1 >= 1).
            list.Add(new ProceduralCanary {
                Name = "canary_torus_handle",
                Mesh = MakeTorus(majorR: 3.0, minorR: 0.9, majorSegs: 24, minorSegs: 12),
                Delta = 0.12,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 1,
                Description = "Genus-1 torus ring (cycle-guard canary)"
            });

            // 8. Y-junction branching tube (exact union of cylinder + 2 child branches).
            list.Add(BuildYJunctionCanary());

            // 9. Exact 2V/A crease control box (CertifiedMedialAxisProbe geometry, delta = 0.05).
            list.Add(new ProceduralCanary {
                Name = "canary_unit_box_dense",
                Mesh = MakeDenseBox(new Vector3d(1.0, 1.0, 1.0), 12),
                Delta = 0.10,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Unit box 2x2x2 densely tessellated (zero-LFS crease control)"
            });

            foreach (var c in list) {
                if (!c.Mesh.IsClosed() || c.Mesh.TriangleCount == 0)
                    throw new InvalidOperationException($"Procedural canary {c.Name} is not a closed non-empty mesh.");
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

        static ProceduralCanary BuildYJunctionCanary()
        {
            DMesh3 trunk = MakeSegment(new Vector3d(0, 0, 0), 0.40, new Vector3d(0, 2.0, 0), 0.34, 14);
            DMesh3 jSphere = new Sphere3Generator_NormalizedCube { Radius = 0.48, EdgeVertices = 10 }.Generate().MakeDMesh();
            MeshTransforms.Translate(jSphere, new Vector3d(0, 2.0, 0));
            DMesh3 b1 = MakeSegment(new Vector3d(0, 2.0, 0), 0.28, new Vector3d(1.6, 3.8, 0), 0.18, 14);
            DMesh3 b2 = MakeSegment(new Vector3d(0, 2.0, 0), 0.28, new Vector3d(-1.6, 3.8, 0), 0.18, 14);
            DMesh3 m = ExactUnion(trunk, jSphere, b1, b2);
            return new ProceduralCanary {
                Name = "canary_y_junction_tube",
                Mesh = m,
                Delta = 0.04,
                ExpectedBetti0 = 1,
                ExpectedBetti1 = 0,
                Description = "Branching Y-junction tapered tube (Kirchhoff accumulation canary)"
            };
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
    }
}

using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class VolumetricMeshUntanglerTests
    {
        static TetMesh3 MakeTetGrid(int n, out List<int> interiorVids)
        {
            var mesh = new TetMesh3();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;

            interiorVids = new List<int>();
            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        mesh.Vertices.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interiorVids.Add(Idx(ix, iy, iz));
                    }

            // 6-tet Kuhn decomposition around diagonal (0,0,0)->(1,1,1): conformal across all grid faces.
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        int v0 = Idx(ix, iy, iz);
                        int v1 = Idx(ix + 1, iy, iz);
                        int v2 = Idx(ix + 1, iy + 1, iz);
                        int v3 = Idx(ix, iy + 1, iz);
                        int v4 = Idx(ix, iy, iz + 1);
                        int v5 = Idx(ix + 1, iy, iz + 1);
                        int v6 = Idx(ix + 1, iy + 1, iz + 1);
                        int v7 = Idx(ix, iy + 1, iz + 1);
                        mesh.Tets.Add(new Index4i(v0, v1, v2, v6));
                        mesh.Tets.Add(new Index4i(v0, v2, v3, v6));
                        mesh.Tets.Add(new Index4i(v0, v3, v7, v6));
                        mesh.Tets.Add(new Index4i(v0, v7, v4, v6));
                        mesh.Tets.Add(new Index4i(v0, v4, v5, v6));
                        mesh.Tets.Add(new Index4i(v0, v5, v1, v6));
                    }

            // Outward boundary triangles matching the Kuhn face diagonals.
            for (int iy = 0; iy < n; iy++)
                for (int ix = 0; ix < n; ix++) {
                    // z = 0 (outward -Z): diagonal v0-v2
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix + 1, iy + 1, 0), Idx(ix + 1, iy, 0)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix, iy + 1, 0), Idx(ix + 1, iy + 1, 0)));
                    // z = n (outward +Z): diagonal v4-v6
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy, n), Idx(ix + 1, iy + 1, n)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy + 1, n), Idx(ix, iy + 1, n)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int ix = 0; ix < n; ix++) {
                    // y = 0 (outward -Y): diagonal v0-v5
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz), Idx(ix + 1, 0, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz + 1), Idx(ix, 0, iz + 1)));
                    // y = n (outward +Y): diagonal v3-v6
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix + 1, n, iz + 1), Idx(ix + 1, n, iz)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix, n, iz + 1), Idx(ix + 1, n, iz + 1)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++) {
                    // x = 0 (outward -X): diagonal v0-v7
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy, iz + 1), Idx(0, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy + 1, iz + 1), Idx(0, iy + 1, iz)));
                    // x = n (outward +X): diagonal v1-v6
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz), Idx(n, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz + 1), Idx(n, iy, iz + 1)));
                }

            return mesh;
        }

        static void MakeHexGrid(int n, out List<Vector3d> verts, out List<int[]> hexes, out List<int> interiorVids)
        {
            verts = new List<Vector3d>();
            hexes = new List<int[]>();
            interiorVids = new List<int>();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;

            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        verts.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interiorVids.Add(Idx(ix, iy, iz));
                    }

            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        hexes.Add(new[] {
                            Idx(ix, iy, iz),
                            Idx(ix + 1, iy, iz),
                            Idx(ix + 1, iy + 1, iz),
                            Idx(ix, iy + 1, iz),
                            Idx(ix, iy, iz + 1),
                            Idx(ix + 1, iy, iz + 1),
                            Idx(ix + 1, iy + 1, iz + 1),
                            Idx(ix, iy + 1, iz + 1)
                        });
                    }
        }

        static void MakeUnitCubeHex(out List<Vector3d> verts, out List<int[]> hexes)
        {
            verts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1)
            };
            hexes = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };
        }

        static TetMesh3 TransformTetMesh(TetMesh3 src, Similarity sim)
        {
            var dst = new TetMesh3();
            foreach (Vector3d v in src.Vertices) dst.Vertices.Add(sim.Apply(v));
            dst.Tets.AddRange(src.Tets);
            dst.BoundaryTriangles.AddRange(src.BoundaryTriangles);
            return dst;
        }

        static double BitDiff(Vector3d a, Vector3d b)
        {
            return Math.Max(Math.Abs(a.x - b.x), Math.Max(Math.Abs(a.y - b.y), Math.Abs(a.z - b.z)));
        }

        [Fact]
        public void TetGrid_SingleInvertedInteriorVertex_UntanglesToValidAndPreservesBoundary()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(2, out interior);
            Assert.Null(TetMeshQuality.NotValidReason(mesh));
            Assert.Single(interior);

            int center = interior[0];
            var origVerts = new List<Vector3d>(mesh.Vertices);
            mesh.Vertices[center] = new Vector3d(1.4, -0.3, 1.3);

            var untangler = new VolumetricMeshUntangler(mesh);
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.NotNull(res.TetMesh);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));

            // Input must not be mutated.
            Assert.Equal(new Vector3d(1.4, -0.3, 1.3), mesh.Vertices[center]);

            // Boundary vertices stay bit-identical.
            for (int i = 0; i < origVerts.Count; i++) {
                if (i != center)
                    Assert.Equal(origVerts[i], res.TetMesh.Vertices[i]);
            }
        }

        [Fact]
        public void TetGrid_ScrambledInterior4x4x4_UntanglesToValid()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(4, out interior);
            Assert.Equal(27, interior.Count);

            var rng = new Random(42);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            var untangler = new VolumetricMeshUntangler(mesh);
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 10);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void RealTetMesh_DeliberatelyTangledInterior_UntanglesToValid()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            var mesher = new MeshTetrahedralization(box) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = 8,
                RelativeOffset = 200,
                TargetEdgeLength = 0.28
            };
            Assert.True(mesher.Compute());
            TetMesh3 src = mesher.Result;
            Assert.Null(TetMeshQuality.NotValidReason(src));

            var bnd = new HashSet<int>();
            foreach (Index3i f in src.BoundaryTriangles) { bnd.Add(f.a); bnd.Add(f.b); bnd.Add(f.c); }
            var interior = new List<int>();
            for (int i = 0; i < src.Vertices.Count; i++)
                if (!bnd.Contains(i)) interior.Add(i);
            Assert.True(interior.Count >= 1);

            var tangled = new TetMesh3();
            tangled.Vertices.AddRange(src.Vertices);
            tangled.Tets.AddRange(src.Tets);
            tangled.BoundaryTriangles.AddRange(src.BoundaryTriangles);
            // Push the first interior vertex across the opposite boundary face.
            tangled.Vertices[interior[0]] = new Vector3d(1.6, 1.4, 0.5);

            var res = new VolumetricMeshUntangler(tangled).Compute();
            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void TetGrid_WithRestVertices_DeformationUntanglingAndSoftTargets()
        {
            List<int> interior;
            TetMesh3 rest = MakeTetGrid(3, out interior);
            var deformed = new TetMesh3();
            foreach (Vector3d p in rest.Vertices) {
                // Stretch along X and shear along Y.
                deformed.Vertices.Add(new Vector3d(p.x * 1.6 + 0.3 * p.y, p.y, p.z));
            }
            deformed.Tets.AddRange(rest.Tets);
            deformed.BoundaryTriangles.AddRange(rest.BoundaryTriangles);

            var rng = new Random(7);
            foreach (int vid in interior) {
                deformed.Vertices[vid] = new Vector3d(
                    0.2 + 1.2 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            var targets = new List<Vector3d>(rest.Vertices);
            var untangler = new VolumetricMeshUntangler(deformed) {
                RestVertices = rest.Vertices,
                TargetPositions = targets,
                TargetWeight = 0.05
            };
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void HexGrid_InvertedInteriorVertex_UntanglesToValidWithHighScaledJacobian()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            List<int> interior;
            MakeHexGrid(2, out verts, out hexes, out interior);
            Assert.Null(HexMeshQuality.NotValidReason(verts, hexes));
            Assert.Single(interior);

            int center = interior[0];
            verts[center] = new Vector3d(1.5, 1.3, -0.4);

            var untangler = new VolumetricMeshUntangler(verts, hexes);
            VolumetricUntangleResult res = untangler.Compute();

            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.Null(HexMeshQuality.NotValidReason(res.Vertices, hexes));
            Assert.True(res.MinScaledJacobian > 0.5, "expected MinScaledJacobian > 0.5, got " + res.MinScaledJacobian);

            HexQualityStatistics stats = HexMeshQuality.Measure(res.Vertices, hexes);
            Assert.Equal(8, stats.Hexes);
            Assert.Equal(0, stats.Invalid);
            Assert.Equal(res.MinScaledJacobian, stats.MinScaledJacobian);
            Assert.True(Math.Abs(stats.TotalVolume - 1.0) < 1e-12);
        }

        [Fact]
        public void HexMeshQuality_OracleValidAndMutantsIncludingNinthSubtet()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            MakeUnitCubeHex(out verts, out hexes);
            Assert.Null(HexMeshQuality.NotValidReason(verts, hexes));
            HexQualityStatistics s0 = HexMeshQuality.Measure(verts, hexes);
            Assert.Equal(0, s0.Invalid);
            Assert.True(Math.Abs(s0.MinScaledJacobian - 1.0) < 1e-12);
            Assert.True(Math.Abs(s0.TotalVolume - 1.0) < 1e-12);

            // Mutant 1: inverted hex (swap bottom and top)
            var m1Hex = new List<int[]> { new[] { 4, 5, 6, 7, 0, 1, 2, 3 } };
            Assert.NotNull(HexMeshQuality.NotValidReason(verts, m1Hex));

            // Mutant 2: collapsed corner vertex
            var m2Verts = new List<Vector3d>(verts);
            m2Verts[6] = Vector3d.Zero;
            Assert.NotNull(HexMeshQuality.NotValidReason(m2Verts, hexes));

            // Mutant 3: NaN vertex
            var m3Verts = new List<Vector3d>(verts);
            m3Verts[0] = new Vector3d(double.NaN, 0, 0);
            Assert.NotNull(HexMeshQuality.NotValidReason(m3Verts, hexes));

            // Mutant 4: repeated vertex index
            var m4Hex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 0 } };
            Assert.NotNull(HexMeshQuality.NotValidReason(verts, m4Hex));

            // Mutant 5: out-of-range vertex index
            var m5Hex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 99 } };
            Assert.NotNull(HexMeshQuality.NotValidReason(verts, m5Hex));

            // Mutant 6: two positively oriented hexes sharing an internal face with the SAME orientation.
            // Hex 0's LocalFaces[3] is (1,2,6,5); hex 1's LocalFaces[1] (top face) is also (1,2,6,5).
            var m6Verts = new List<Vector3d>(verts);
            m6Verts.AddRange(new[] {
                new Vector3d(0, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 1, 1), new Vector3d(0, 0, 1)
            });
            var m6Hex = new List<int[]> {
                new[] { 0, 1, 2, 3, 4, 5, 6, 7 },
                new[] { 8, 9, 10, 11, 1, 2, 6, 5 }
            };
            string r6 = HexMeshQuality.NotValidReason(m6Verts, m6Hex);
            Assert.NotNull(r6);
            Assert.Contains("same orientation", r6);

            // Mutant 7: all 8 corner tets strictly positive (min det = +2), 9th principal-axes subtet negative (det = -32).
            var w7 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1)
            };
            for (int c = 0; c < 8; c++) {
                int[] ct = HexMeshQuality.CornerTets[c];
                Assert.True(ExactPredicates.Orient3d(w7[ct[3]], w7[ct[0]], w7[ct[1]], w7[ct[2]]) > 0);
            }
            double sj7;
            Assert.False(HexMeshQuality.IsHexValid(w7[0], w7[1], w7[2], w7[3], w7[4], w7[5], w7[6], w7[7], out sj7));
            string r7 = HexMeshQuality.NotValidReason(w7, hexes);
            Assert.NotNull(r7);
            Assert.Contains("principal-axes", r7);
        }

        [Fact]
        public void RefusalsAndEdgeCases()
        {
            // Null / empty
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler((TetMesh3)null).Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(new List<Vector3d>(), new List<Index4i>()).Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(new List<Vector3d>(), new List<int[]>()).Compute().Status);

            // Invalid options
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { ShapeWeight = 0.0 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { ShapeWeight = 1.5 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { TargetWeight = -1.0 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { MinimumEpsilon = 0.0 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { InitialEpsilon = 1e-6, MinimumEpsilon = 1e-3 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { MaxStages = -1 }.Compute().Status);
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, new VolumetricMeshUntangler(grid) { SweepsPerStage = 0 }.Compute().Status);

            // Out-of-range & duplicate indices
            var badIdx = new List<Index4i> { new Index4i(0, 1, 2, 999) };
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(grid.Vertices, badIdx).Compute().Status);
            var dupIdx = new List<Index4i> { new Index4i(0, 1, 2, 0) };
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(grid.Vertices, dupIdx).Compute().Status);

            // NaN vertex
            var nanVerts = new List<Vector3d>(grid.Vertices);
            nanVerts[0] = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(nanVerts, grid.Tets).Compute().Status);

            // Inverted RestVertices refused
            var badRest = new List<Vector3d>(grid.Vertices);
            badRest[interior[0]] = new Vector3d(2.0, 2.0, 2.0);
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, new VolumetricMeshUntangler(grid) { RestVertices = badRest }.Compute().Status);

            // Impossible all-pinned inverted tet must report InvertedElements, never Success
            var singleVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, -1)
            };
            var singleTet = new List<Index4i> { new Index4i(0, 1, 2, 3) };
            VolumetricUntangleResult impossible = new VolumetricMeshUntangler(singleVerts, singleTet).Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, impossible.Status);
            Assert.False(impossible.Ok);
            Assert.Equal(1, impossible.FinalInvalidElements);

            // CancelF returns Cancelled cleanly
            grid.Vertices[interior[0]] = new Vector3d(1.5, -0.2, 1.4);
            VolumetricUntangleResult cancelled = new VolumetricMeshUntangler(grid) { CancelF = () => true }.Compute();
            Assert.Equal(VolumetricUntangleStatus.Cancelled, cancelled.Status);
        }

        [Fact]
        public void Invariance_SimilarityAll_Pow2BitIdentical()
        {
            List<int> interior;
            TetMesh3 baseMesh = MakeTetGrid(2, out interior);
            int center = interior[0];
            baseMesh.Vertices[center] = new Vector3d(1.3, -0.25, 1.2);

            VolumetricUntangleResult baseline = new VolumetricMeshUntangler(baseMesh).Compute();
            Assert.True(baseline.Ok, baseline.Error);
            Assert.Null(TetMeshQuality.NotValidReason(baseline.TetMesh));

            foreach (Similarity sim in Similarity.All()) {
                TetMesh3 copy = TransformTetMesh(baseMesh, sim);
                VolumetricUntangleResult res = new VolumetricMeshUntangler(copy).Compute();
                Assert.True(res.Ok, sim.Name + ": " + res.Error);
                Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));

                for (int i = 0; i < baseMesh.Vertices.Count; i++) {
                    Vector3d mappedBack = sim.Inverse(res.TetMesh.Vertices[i]);
                    if (sim.IsExact) {
                        Assert.Equal(baseline.TetMesh.Vertices[i], mappedBack);
                    } else {
                        double tol = Math.Max(1e-5, sim.Resolution(1.0) * 1e6);
                        Assert.True(BitDiff(baseline.TetMesh.Vertices[i], mappedBack) <= tol,
                            sim.Name + " v" + i + ": " + baseline.TetMesh.Vertices[i] + " vs " + mappedBack);
                    }
                }
            }
        }

        [Fact]
        public void Reuse_ComputeTwiceOnSameInstance_BitIdentical()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(3, out interior);
            var rng = new Random(123);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            var untangler = new VolumetricMeshUntangler(mesh);
            VolumetricUntangleResult r1 = untangler.Compute();
            VolumetricUntangleResult r2 = untangler.Compute();

            Assert.True(r1.Ok, r1.Error);
            Assert.True(r2.Ok, r2.Error);
            Assert.Equal(r1.InitialInvalidElements, r2.InitialInvalidElements);
            Assert.Equal(r1.FinalInvalidElements, r2.FinalInvalidElements);
            Assert.Equal(r1.StagesUsed, r2.StagesUsed);
            Assert.Equal(r1.SweepsUsed, r2.SweepsUsed);
            for (int i = 0; i < r1.Vertices.Length; i++)
                Assert.Equal(r1.Vertices[i], r2.Vertices[i]);
        }

        [Fact]
        public void Determinism_ParallelEqualsSerialAndRepeat_BitIdentical()
        {
            // n=6 gives 5^3 = 125 interior vertices; coloring yields classes large enough to exercise gParallel.ForRange.
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(6, out interior);
            var rng = new Random(999);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble(),
                    0.1 + 0.8 * rng.NextDouble());
            }

            VolumetricUntangleResult rPar1 = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
            VolumetricUntangleResult rPar2 = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
            VolumetricUntangleResult rSer = new VolumetricMeshUntangler(mesh) { EnableParallel = false }.Compute();

            VolumetricUntangleResult rThreadSerial;
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                rThreadSerial = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }

            Assert.True(rPar1.Ok, rPar1.Error);
            Assert.Null(TetMeshQuality.NotValidReason(rPar1.TetMesh));

            for (int i = 0; i < rPar1.Vertices.Length; i++) {
                Assert.Equal(rPar1.Vertices[i], rPar2.Vertices[i]);
                Assert.Equal(rPar1.Vertices[i], rSer.Vertices[i]);
                Assert.Equal(rPar1.Vertices[i], rThreadSerial.Vertices[i]);
            }
        }

        [Fact]
        public void HexMeshQuality_ExtremePow2Scales_ValidAndUnitScaledJacobian()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            MakeUnitCubeHex(out verts, out hexes);

            foreach (int exp in new[] { -500, 500 }) {
                var scaled = new List<Vector3d>(verts.Count);
                foreach (Vector3d v in verts) {
                    scaled.Add(new Vector3d(
                        ExactPoint3.ScaleB(v.x, exp),
                        ExactPoint3.ScaleB(v.y, exp),
                        ExactPoint3.ScaleB(v.z, exp)));
                }
                double sj;
                Assert.True(HexMeshQuality.IsHexValid(
                    scaled[0], scaled[1], scaled[2], scaled[3],
                    scaled[4], scaled[5], scaled[6], scaled[7], out sj));
                Assert.True(Math.Abs(sj - 1.0) < 1e-12, "exp=" + exp + " sj=" + sj);
                Assert.True(Math.Abs(HexMeshQuality.ScaledJacobian(
                    scaled[0], scaled[1], scaled[2], scaled[3],
                    scaled[4], scaled[5], scaled[6], scaled[7]) - 1.0) < 1e-12);
                Assert.Null(HexMeshQuality.NotValidReason(scaled, hexes));
            }
        }

        [Fact]
        public void MidRunCancellation_StopsAndSameInstanceReusesCleanly()
        {
            List<int> interior;
            TetMesh3 mesh = MakeTetGrid(4, out interior);
            var rng = new Random(77);
            foreach (int vid in interior) {
                mesh.Vertices[vid] = new Vector3d(
                    0.05 + 0.9 * rng.NextDouble(),
                    0.05 + 0.9 * rng.NextDouble(),
                    0.05 + 0.9 * rng.NextDouble());
            }

            int polls = 0;
            var untangler = new VolumetricMeshUntangler(mesh) {
                CancelF = () => ++polls > 2
            };
            VolumetricUntangleResult cancelled = untangler.Compute();
            Assert.Equal(VolumetricUntangleStatus.Cancelled, cancelled.Status);
            Assert.True(cancelled.SweepsUsed >= 1, "expected at least one sweep before cancellation, got " + cancelled.SweepsUsed);

            // Reuse the same instance after clearing CancelF; result must match a fresh instance bit-for-bit.
            untangler.CancelF = null;
            VolumetricUntangleResult reused = untangler.Compute();
            VolumetricUntangleResult fresh = new VolumetricMeshUntangler(mesh).Compute();
            Assert.True(reused.Ok, reused.Error);
            Assert.True(fresh.Ok, fresh.Error);
            Assert.Null(TetMeshQuality.NotValidReason(reused.TetMesh));
            Assert.Equal(fresh.StagesUsed, reused.StagesUsed);
            Assert.Equal(fresh.SweepsUsed, reused.SweepsUsed);
            for (int i = 0; i < fresh.Vertices.Length; i++)
                Assert.Equal(fresh.Vertices[i], reused.Vertices[i]);
        }

        [Fact]
        public void MaxStagesZero_AndMutant7RestHex_RefuseCleanly()
        {
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);
            grid.Vertices[interior[0]] = new Vector3d(1.4, -0.3, 1.3);
            VolumetricUntangleResult zeroStages = new VolumetricMeshUntangler(grid) { MaxStages = 0 }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvertedElements, zeroStages.Status);
            Assert.False(zeroStages.Ok);
            Assert.True(zeroStages.FinalInvalidElements > 0);

            // Mutant-7 hex (all 8 corner tets > 0, 9th principal-axes subtet < 0) passed as RestVertices must fail.
            List<Vector3d> verts;
            List<int[]> hexes;
            MakeUnitCubeHex(out verts, out hexes);
            var w7 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1)
            };
            VolumetricUntangleResult badRestHex = new VolumetricMeshUntangler(verts, hexes) { RestVertices = w7 }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidInput, badRestHex.Status);
            Assert.False(badRestHex.Ok);
        }

        [Fact]
        public void ReviewFindings_F1_F3_F4_AndMutantsM1_M2_M3_Killed()
        {
            // F1: det < 0 with tiny InitialEpsilon = 1e-9 must not freeze via chi cancellation.
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);
            grid.Vertices[interior[0]] = new Vector3d(1.4, -0.3, 1.3);
            VolumetricUntangleResult smallEps = new VolumetricMeshUntangler(grid) {
                InitialEpsilon = 1e-9,
                MinimumEpsilon = 1e-12,
                MaxStages = 20,
                SweepsPerStage = 8
            }.Compute();
            Assert.True(smallEps.Ok, smallEps.Error);
            Assert.True(smallEps.InitialInvalidElements > 0);
            Assert.Null(TetMeshQuality.NotValidReason(smallEps.TetMesh));

            // F3: Measure must reject repeated opposite vertex indices h[0] == h[6].
            var dupVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(2, 0, -2), new Vector3d(-1, -2, 2), new Vector3d(-1, -1, 2),
                new Vector3d(-1, 1, -2), new Vector3d(0, 0, -2), new Vector3d(0, -1, -2), new Vector3d(0, -1, -2)
            };
            var dupHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 0, 7 } };
            HexQualityStatistics dupStats = HexMeshQuality.Measure(dupVerts, dupHex);
            Assert.Equal(1, dupStats.Invalid);
            Assert.NotNull(HexMeshQuality.NotValidReason(dupVerts, dupHex));

            // F4: Valid cube in [0, 5e307] would overflow x0/x1/x2 = 2e308 without scaling.
            const double big = 5e307;
            var hugeVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(big, 0, 0), new Vector3d(big, big, 0), new Vector3d(0, big, 0),
                new Vector3d(0, 0, big), new Vector3d(big, 0, big), new Vector3d(big, big, big), new Vector3d(0, big, big)
            };
            var singleHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };
            double hugeSj;
            Assert.True(HexMeshQuality.IsHexValid(
                hugeVerts[0], hugeVerts[1], hugeVerts[2], hugeVerts[3],
                hugeVerts[4], hugeVerts[5], hugeVerts[6], hugeVerts[7], out hugeSj));
            Assert.True(Math.Abs(hugeSj - 1.0) < 1e-12);
            Assert.Null(HexMeshQuality.NotValidReason(hugeVerts, singleHex));

            // M3: ScaledJacobian on Mutant-7 hex must be strictly negative (kills removing 9th triple in ScaledJacobian).
            var w7 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-1, 1, 1)
            };
            Assert.True(HexMeshQuality.ScaledJacobian(w7[0], w7[1], w7[2], w7[3], w7[4], w7[5], w7[6], w7[7]) < 0.0);

            // M1: All 8 corner tets strictly positive (min det = +2), 9th principal-axes determinant EXACTLY 0
            // (x0=(1,-2,1), x1=(-9,10,7), x2=(-3,2,5), det = 36 - 48 + 12 = 0). Kills IsHexValid <= 0 -> < 0.
            var z9 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-5, 4, 5)
            };
            for (int c = 0; c < 8; c++) {
                int[] ct = HexMeshQuality.CornerTets[c];
                Assert.True(ExactPredicates.Orient3d(z9[ct[3]], z9[ct[0]], z9[ct[1]], z9[ct[2]]) > 0);
            }
            double sjZ9;
            Assert.False(HexMeshQuality.IsHexValid(z9[0], z9[1], z9[2], z9[3], z9[4], z9[5], z9[6], z9[7], out sjZ9));
            string rZ9 = HexMeshQuality.NotValidReason(z9, singleHex);
            Assert.NotNull(rZ9);
            Assert.Contains("principal-axes", rZ9);

            // Non-equivalent M1 witness: scaling z9's power-of-two y-coordinates {-1,0,1,2,4} by 1.052 preserves
            // exact det([x0,x1,x2]) == 0 and all 8 corners > 0, while HexMeshQuality.ScaledJacobian rounds the 9th
            // triple to +6.94e-18 > 0. Kills PrincipalAxesSign <= 0 -> < 0.
            var z9s = new List<Vector3d>(8);
            foreach (Vector3d v in z9) z9s.Add(new Vector3d(v.x, v.y * 1.052, v.z));
            Assert.True(HexMeshQuality.ScaledJacobian(z9s[0], z9s[1], z9s[2], z9s[3], z9s[4], z9s[5], z9s[6], z9s[7]) > 0.0);
            double sjZ9s;
            Assert.False(HexMeshQuality.IsHexValid(z9s[0], z9s[1], z9s[2], z9s[3], z9s[4], z9s[5], z9s[6], z9s[7], out sjZ9s));
            string rZ9s = HexMeshQuality.NotValidReason(z9s, singleHex);
            Assert.NotNull(rZ9s);
            Assert.Contains("principal-axes", rZ9s);

            // F4 exact fallback: shift the valid unit cube by (2^50, 2^50, 2^50) so double-sum filter is tight; must stay valid.
            double off50 = ExactPoint3.ScaleB(1.0, 50);
            var farVerts = new List<Vector3d> {
                new Vector3d(off50, off50, off50), new Vector3d(off50 + 1, off50, off50),
                new Vector3d(off50 + 1, off50 + 1, off50), new Vector3d(off50, off50 + 1, off50),
                new Vector3d(off50, off50, off50 + 1), new Vector3d(off50 + 1, off50, off50 + 1),
                new Vector3d(off50 + 1, off50 + 1, off50 + 1), new Vector3d(off50, off50 + 1, off50 + 1)
            };
            double farSj;
            Assert.True(HexMeshQuality.IsHexValid(
                farVerts[0], farVerts[1], farVerts[2], farVerts[3],
                farVerts[4], farVerts[5], farVerts[6], farVerts[7], out farSj));
            Assert.True(Math.Abs(farSj - 1.0) < 1e-12);
            Assert.Null(HexMeshQuality.NotValidReason(farVerts, singleHex));

            // M2: Two valid unit cubes sharing a single corner vertex (1,1,1) -> bowtie vertex on boundary.
            var bowtieVerts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1),
                new Vector3d(2, 1, 1), new Vector3d(2, 2, 1), new Vector3d(1, 2, 1),
                new Vector3d(1, 1, 2), new Vector3d(2, 1, 2), new Vector3d(2, 2, 2), new Vector3d(1, 2, 2)
            };
            var bowtieHexes = new List<int[]> {
                new[] { 0, 1, 2, 3, 4, 5, 6, 7 },
                new[] { 6, 8, 9, 10, 11, 12, 13, 14 }
            };
            string rBowtie = HexMeshQuality.NotValidReason(bowtieVerts, bowtieHexes);
            Assert.NotNull(rBowtie);
            Assert.Contains("not a manifold", rBowtie);
        }

        [Fact]
        public void WorkBudgetCaps_RejectExcessAndOverflow_AllowExactCap()
        {
            List<int> interior;
            TetMesh3 grid = MakeTetGrid(2, out interior);

            VolumetricUntangleResult overTotal = new VolumetricMeshUntangler(grid) {
                MaxStages = 65,
                SweepsPerStage = 64
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, overTotal.Status);
            Assert.False(overTotal.Ok);

            // Large product exceeding int32 max must be rejected safely.
            VolumetricUntangleResult overflowProduct = new VolumetricMeshUntangler(grid) {
                MaxStages = 100_000,
                SweepsPerStage = 100_000
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, overflowProduct.Status);
            Assert.False(overflowProduct.Ok);

            // Product wrapping past int32 max to negative (1_000_000 * 2_148 < 0 in unchecked int32, > 4096 in int64).
            VolumetricUntangleResult wrappedNeg = new VolumetricMeshUntangler(grid) {
                MaxStages = 1_000_000,
                SweepsPerStage = 2_148
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, wrappedNeg.Status);
            Assert.False(wrappedNeg.Ok);

            // Product wrapping to a small positive value in unchecked int32 (1_048_577 * 4_096 == 4_096 in int32, > 4096 in int64).
            VolumetricUntangleResult wrappedExactCap = new VolumetricMeshUntangler(grid) {
                MaxStages = 1_048_577,
                SweepsPerStage = 4_096
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, wrappedExactCap.Status);
            Assert.False(wrappedExactCap.Ok);

            VolumetricUntangleResult overSweeps = new VolumetricMeshUntangler(grid) {
                MaxStages = 0,
                SweepsPerStage = VolumetricMeshUntangler.MaxTotalPhase1Sweeps + 1
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, overSweeps.Status);
            Assert.False(overSweeps.Ok);

            VolumetricUntangleResult overPolish = new VolumetricMeshUntangler(grid) {
                PolishSweeps = VolumetricMeshUntangler.MaxPolishSweeps + 1
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.InvalidOptions, overPolish.Status);
            Assert.False(overPolish.Ok);

            // Exact upper boundary on an already-valid mesh succeeds immediately.
            VolumetricUntangleResult exactCap = new VolumetricMeshUntangler(grid) {
                MaxStages = 64,
                SweepsPerStage = 64,
                PolishSweeps = 0
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.Success, exactCap.Status);
            Assert.True(exactCap.Ok);

            VolumetricUntangleResult exactPolishCap = new VolumetricMeshUntangler(grid) {
                MaxStages = 0,
                SweepsPerStage = 1,
                PolishSweeps = VolumetricMeshUntangler.MaxPolishSweeps
            }.Compute();
            Assert.Equal(VolumetricUntangleStatus.Success, exactPolishCap.Status);
            Assert.True(exactPolishCap.Ok);
        }

        static int ExactPrincipalAxesOracle(IReadOnlyList<Vector3d> pts)
        {
            var x0 = new BigInteger[3];
            var x1 = new BigInteger[3];
            var x2 = new BigInteger[3];
            for (int c = 0; c < 3; c++) {
                var num = new BigInteger[8];
                var exp = new int[8];
                int minExp = int.MaxValue;
                for (int i = 0; i < 8; i++) {
                    double v = c == 0 ? pts[i].x : (c == 1 ? pts[i].y : pts[i].z);
                    long bits = BitConverter.DoubleToInt64Bits(v);
                    if ((bits & 0x7FFFFFFFFFFFFFFFL) == 0L) {
                        num[i] = BigInteger.Zero;
                        exp[i] = 0;
                        continue;
                    }
                    bool neg = bits < 0;
                    int rawExp = (int)((bits >> 52) & 0x7FFL);
                    long frac = bits & ((1L << 52) - 1L);
                    long m;
                    int e;
                    if (rawExp == 0) {
                        m = frac;
                        e = -1074;
                    } else {
                        m = (1L << 52) | frac;
                        e = rawExp - 1075;
                    }
                    if (neg) m = -m;
                    num[i] = new BigInteger(m);
                    exp[i] = e;
                    if (e < minExp) minExp = e;
                }
                if (minExp == int.MaxValue) return 0;
                var q = new BigInteger[8];
                for (int i = 0; i < 8; i++)
                    q[i] = num[i].IsZero ? BigInteger.Zero : (num[i] << (exp[i] - minExp));
                x0[c] = (q[1] - q[0]) + (q[2] - q[3]) + (q[5] - q[4]) + (q[6] - q[7]);
                x1[c] = (q[3] - q[0]) + (q[2] - q[1]) + (q[7] - q[4]) + (q[6] - q[5]);
                x2[c] = (q[4] - q[0]) + (q[5] - q[1]) + (q[6] - q[2]) + (q[7] - q[3]);
            }
            BigInteger det = x0[0] * (x1[1] * x2[2] - x1[2] * x2[1])
                           - x0[1] * (x1[0] * x2[2] - x1[2] * x2[0])
                           + x0[2] * (x1[0] * x2[1] - x1[1] * x2[0]);
            return det.Sign;
        }

        [Fact]
        public void HexQuality_MixedExponentNearDegenerate_FilterInconclusive_BigIntegerFallbackDecides()
        {
            var singleHex = new List<int[]> { new[] { 0, 1, 2, 3, 4, 5, 6, 7 } };
            var z9 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-5, 4, 5)
            };
            var z9s = new List<Vector3d>(8);
            foreach (Vector3d v in z9) z9s.Add(new Vector3d(v.x, v.y * 1.052, v.z));

            // (a) filterSafe == true, |det| <= bound, and naive double ScaledJacobian stays strictly positive
            // even when the exact determinant is 0 or strictly negative.
            double[] tinyOffsets = { ExactPoint3.ScaleB(1.0, -60), 0.0, -ExactPoint3.ScaleB(1.0, -60) };
            int[] expectedSigns = { 1, 0, -1 };
            for (int i = 0; i < tinyOffsets.Length; i++) {
                var pts = new List<Vector3d>(z9s);
                pts[1] = new Vector3d(pts[1].x, tinyOffsets[i], pts[1].z);

                int filterSign;
                bool filterDecided = HexMeshQuality.TryPrincipalAxesFilter(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out filterSign);
                Assert.False(filterDecided);

                int oracle = ExactPrincipalAxesOracle(pts);
                Assert.Equal(expectedSigns[i], oracle);
                Assert.Equal(oracle, HexMeshQuality.PrincipalAxesSign(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]));

                double sjFloat = HexMeshQuality.ScaledJacobian(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]);
                Assert.True(sjFloat > 0.0);

                double sj;
                bool valid = HexMeshQuality.IsHexValid(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out sj);
                if (oracle > 0) {
                    Assert.True(valid);
                    Assert.Null(HexMeshQuality.NotValidReason(pts, singleHex));
                } else {
                    Assert.False(valid);
                    string reason = HexMeshQuality.NotValidReason(pts, singleHex);
                    Assert.NotNull(reason);
                    Assert.Contains("principal-axes", reason);
                }
            }

            // (a2) Direct filter-det vs exact-det opposite sign: scaling z9's x-coordinates by 1.029 keeps all 8
            // corner tets strictly positive and makes the filter's own double det strictly positive (~+1.388e-17),
            // while p1.y = -2^-60 yields exact det < 0. Kills weakening (det > bound) to (det > 0.0).
            var z9x = new List<Vector3d>(8);
            foreach (Vector3d v in z9) z9x.Add(new Vector3d(v.x * 1.029, v.y, v.z));
            double[] oppOffsets = { 0.0, -ExactPoint3.ScaleB(1.0, -60) };
            int[] oppExpected = { 0, -1 };
            for (int i = 0; i < oppOffsets.Length; i++) {
                var pts = new List<Vector3d>(z9x);
                pts[1] = new Vector3d(pts[1].x, oppOffsets[i], pts[1].z);

                int filterSign;
                Assert.False(HexMeshQuality.TryPrincipalAxesFilter(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out filterSign));
                int oracle = ExactPrincipalAxesOracle(pts);
                Assert.Equal(oppExpected[i], oracle);
                Assert.Equal(oracle, HexMeshQuality.PrincipalAxesSign(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]));

                double sj;
                Assert.False(HexMeshQuality.IsHexValid(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out sj));
                string reason = HexMeshQuality.NotValidReason(pts, singleHex);
                Assert.NotNull(reason);
                Assert.Contains("principal-axes", reason);
            }

            // (b) Extreme mixed-exponent underflow (filterSafe == false via IsScaledSafe).
            double[] underflowOffsets = { ExactPoint3.ScaleB(1.0, -900), -ExactPoint3.ScaleB(1.0, -900) };
            int[] underflowExpected = { 1, -1 };
            for (int i = 0; i < underflowOffsets.Length; i++) {
                var pts = new List<Vector3d>(z9s);
                pts[1] = new Vector3d(pts[1].x, underflowOffsets[i], pts[1].z);

                int filterSign;
                Assert.False(HexMeshQuality.TryPrincipalAxesFilter(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out filterSign));

                int oracle = ExactPrincipalAxesOracle(pts);
                Assert.Equal(underflowExpected[i], oracle);
                Assert.Equal(oracle, HexMeshQuality.PrincipalAxesSign(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]));

                double sjFloat = HexMeshQuality.ScaledJacobian(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]);
                Assert.True(sjFloat > 0.0);

                double sj;
                bool valid = HexMeshQuality.IsHexValid(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out sj);
                if (oracle > 0) {
                    Assert.True(valid);
                    Assert.Null(HexMeshQuality.NotValidReason(pts, singleHex));
                } else {
                    Assert.False(valid);
                    string reason = HexMeshQuality.NotValidReason(pts, singleHex);
                    Assert.NotNull(reason);
                    Assert.Contains("principal-axes", reason);
                }
            }

            // (c) 900-exponent span: base scaled by 2^450, p1.y = ±2^-450.
            double[] spanSigns = { 1.0, -1.0 };
            for (int i = 0; i < spanSigns.Length; i++) {
                var pts = new List<Vector3d>(8);
                foreach (Vector3d v in z9)
                    pts.Add(new Vector3d(
                        ExactPoint3.ScaleB(v.x, 450),
                        ExactPoint3.ScaleB(v.y, 450),
                        ExactPoint3.ScaleB(v.z, 450)));
                pts[1] = new Vector3d(pts[1].x, spanSigns[i] * ExactPoint3.ScaleB(1.0, -450), pts[1].z);

                int filterSign;
                Assert.False(HexMeshQuality.TryPrincipalAxesFilter(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out filterSign));

                int oracle = ExactPrincipalAxesOracle(pts);
                Assert.Equal(i == 0 ? 1 : -1, oracle);
                Assert.Equal(oracle, HexMeshQuality.PrincipalAxesSign(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]));
            }
        }

        [Fact]
        public void LargerTangledGrids_TetAndHex_UntangleToValidAndMatchSerialParallel()
        {
            // 6x6x6 scrambled-interior tet grid (1,296 tets, 125 free interior vertices).
            List<int> tetInterior;
            TetMesh3 tetGrid = MakeTetGrid(6, out tetInterior);
            var tetRng = new Random(42);
            foreach (int vid in tetInterior) {
                tetGrid.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * tetRng.NextDouble(),
                    0.1 + 0.8 * tetRng.NextDouble(),
                    0.1 + 0.8 * tetRng.NextDouble());
            }

            VolumetricUntangleResult tetSer = new VolumetricMeshUntangler(tetGrid) { EnableParallel = false }.Compute();
            VolumetricUntangleResult tetPar = new VolumetricMeshUntangler(tetGrid) { EnableParallel = true }.Compute();
            Assert.True(tetSer.Ok, tetSer.Error);
            Assert.True(tetPar.Ok, tetPar.Error);
            Assert.True(tetSer.InitialInvalidElements > 100);
            Assert.Equal(0, tetSer.FinalInvalidElements);
            Assert.Equal(0, tetPar.FinalInvalidElements);
            Assert.Null(TetMeshQuality.NotValidReason(tetSer.TetMesh));
            Assert.Null(TetMeshQuality.NotValidReason(tetPar.TetMesh));
            for (int i = 0; i < tetSer.Vertices.Length; i++)
                Assert.Equal(tetSer.Vertices[i], tetPar.Vertices[i]);

            // 6x6x6 scrambled-interior hex grid (216 hexes, 125 free interior vertices).
            List<Vector3d> hexVerts;
            List<int[]> hexes;
            List<int> hexInterior;
            MakeHexGrid(6, out hexVerts, out hexes, out hexInterior);
            var hexRng = new Random(42);
            foreach (int vid in hexInterior) {
                Vector3d p = hexVerts[vid];
                hexVerts[vid] = new Vector3d(
                    p.x + (hexRng.NextDouble() * 2.0 - 1.0) * (1.2 / 6.0),
                    p.y + (hexRng.NextDouble() * 2.0 - 1.0) * (1.2 / 6.0),
                    p.z + (hexRng.NextDouble() * 2.0 - 1.0) * (1.2 / 6.0));
            }

            VolumetricUntangleResult hexSer = new VolumetricMeshUntangler(hexVerts, hexes) { EnableParallel = false }.Compute();
            VolumetricUntangleResult hexPar = new VolumetricMeshUntangler(hexVerts, hexes) { EnableParallel = true }.Compute();
            Assert.True(hexSer.Ok, hexSer.Error);
            Assert.True(hexPar.Ok, hexPar.Error);
            Assert.True(hexSer.InitialInvalidElements > 10);
            Assert.Equal(0, hexSer.FinalInvalidElements);
            Assert.Equal(0, hexPar.FinalInvalidElements);
            Assert.Null(HexMeshQuality.NotValidReason(hexSer.Vertices, hexes));
            Assert.Null(HexMeshQuality.NotValidReason(hexPar.Vertices, hexes));
            for (int i = 0; i < hexSer.Vertices.Length; i++)
                Assert.Equal(hexSer.Vertices[i], hexPar.Vertices[i]);
        }

        [Fact]
        public void HexQuality_SubnormalCoordinates_KillsBigIntegerFallbackMutant()
        {
            // On z9, perturbing p1 = (-1, a, b) shifts exact det([x0, x1, x2]) from 0 to 32*a + 16*b (checked by ExactPrincipalAxesOracle).
            var z9 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-5, 4, 5)
            };

            (double a, double b, int expected)[] cases = {
                // Subnormal a competes with normal b: kills DecomposeDouble subnormal exponent -1074 -> -1075 (H5).
                (ExactPoint3.ScaleB(3.0, -1024), -ExactPoint3.ScaleB(1.0, -1022), 1),
                (-ExactPoint3.ScaleB(3.0, -1024), ExactPoint3.ScaleB(1.0, -1022), -1),
                // Opposite direction: kills -1074 -> -1073 (H5b).
                (ExactPoint3.ScaleB(3.0, -1025), -ExactPoint3.ScaleB(1.0, -1022), -1),
                (-ExactPoint3.ScaleB(3.0, -1025), ExactPoint3.ScaleB(1.0, -1022), 1),
                // Smallest positive and negative subnormal coordinates.
                (double.Epsilon, 0.0, 1),
                (-double.Epsilon, 0.0, -1),
            };

            for (int i = 0; i < cases.Length; i++) {
                var pts = new List<Vector3d>(z9);
                pts[1] = new Vector3d(-1.0, cases[i].a, cases[i].b);

                int filterSign;
                Assert.False(HexMeshQuality.TryPrincipalAxesFilter(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out filterSign));

                int oracle = ExactPrincipalAxesOracle(pts);
                Assert.Equal(cases[i].expected, oracle);
                Assert.Equal(oracle, HexMeshQuality.PrincipalAxesSign(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]));
            }
        }

        [Fact]
        public void HexGrid_Invariance_SimilarityAll_Pow2BitIdentical_AndReuse()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            List<int> interior;
            MakeHexGrid(3, out verts, out hexes, out interior);
            var rng = new Random(42);
            foreach (int vid in interior) {
                Vector3d p = verts[vid];
                verts[vid] = new Vector3d(
                    p.x + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / 3.0),
                    p.y + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / 3.0),
                    p.z + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / 3.0));
            }

            var untangler = new VolumetricMeshUntangler(verts, hexes);
            VolumetricUntangleResult baseline = untangler.Compute();
            Assert.True(baseline.Ok, baseline.Error);
            Assert.True(baseline.InitialInvalidElements > 0);
            Assert.Equal(0, baseline.FinalInvalidElements);
            Assert.Null(HexMeshQuality.NotValidReason(baseline.Vertices, hexes));

            // Hex reuse: second Compute() on same instance must be bit-identical.
            VolumetricUntangleResult reused = untangler.Compute();
            Assert.True(reused.Ok, reused.Error);
            Assert.Equal(baseline.InitialInvalidElements, reused.InitialInvalidElements);
            Assert.Equal(baseline.FinalInvalidElements, reused.FinalInvalidElements);
            Assert.Equal(baseline.StagesUsed, reused.StagesUsed);
            Assert.Equal(baseline.SweepsUsed, reused.SweepsUsed);
            Assert.Equal(baseline.MinScaledJacobian, reused.MinScaledJacobian);
            Assert.Null(HexMeshQuality.NotValidReason(reused.Vertices, hexes));
            for (int i = 0; i < baseline.Vertices.Length; i++)
                Assert.Equal(baseline.Vertices[i], reused.Vertices[i]);

            // Similarity.All() invariance (exact bit-identity for IsExact transforms, valid oracle for all).
            foreach (Similarity sim in Similarity.All()) {
                var xformed = new List<Vector3d>(verts.Count);
                foreach (Vector3d v in verts) xformed.Add(sim.Apply(v));
                VolumetricUntangleResult res = new VolumetricMeshUntangler(xformed, hexes).Compute();
                Assert.True(res.Ok, sim.Name + ": " + res.Error);
                Assert.Equal(0, res.FinalInvalidElements);
                Assert.Null(HexMeshQuality.NotValidReason(res.Vertices, hexes));

                for (int i = 0; i < verts.Count; i++) {
                    Vector3d mappedBack = sim.Inverse(res.Vertices[i]);
                    if (sim.IsExact) {
                        Assert.Equal(baseline.Vertices[i], mappedBack);
                    } else {
                        double tol = Math.Max(1e-5, sim.Resolution(1.0) * 1e6);
                        Assert.True(BitDiff(baseline.Vertices[i], mappedBack) <= tol,
                            sim.Name + " v" + i + ": " + baseline.Vertices[i] + " vs " + mappedBack);
                    }
                }
            }

            // Direct 2^k scale invariance on the z9 and z9s families.
            var z9 = new List<Vector3d> {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-5, 4, 5)
            };
            double eps60 = ExactPoint3.ScaleB(1.0, -60);
            foreach (int k in new[] { -1000, -500, -10, 0, 10, 500, 900 }) {
                Vector3d[] Scaled(IReadOnlyList<Vector3d> src, double p1y)
                {
                    var dst = new Vector3d[8];
                    for (int i = 0; i < 8; i++) {
                        double py = i == 1 ? p1y : src[i].y;
                        dst[i] = new Vector3d(
                            ExactPoint3.ScaleB(src[i].x, k),
                            ExactPoint3.ScaleB(py, k),
                            ExactPoint3.ScaleB(src[i].z, k));
                    }
                    return dst;
                }

                Vector3d[] s0 = Scaled(z9, 0.0);
                Vector3d[] sp = Scaled(z9, eps60);
                Vector3d[] sn = Scaled(z9, -eps60);
                Assert.Equal(0, HexMeshQuality.PrincipalAxesSign(s0[0], s0[1], s0[2], s0[3], s0[4], s0[5], s0[6], s0[7]));
                Assert.Equal(1, HexMeshQuality.PrincipalAxesSign(sp[0], sp[1], sp[2], sp[3], sp[4], sp[5], sp[6], sp[7]));
                Assert.Equal(-1, HexMeshQuality.PrincipalAxesSign(sn[0], sn[1], sn[2], sn[3], sn[4], sn[5], sn[6], sn[7]));
            }

            var z9s = new List<Vector3d>(8);
            foreach (Vector3d v in z9) z9s.Add(new Vector3d(v.x, v.y * 1.052, v.z));
            foreach (int k in new[] { -500, -10, 0, 10, 500 }) {
                var sp = new Vector3d[8];
                var sn = new Vector3d[8];
                for (int i = 0; i < 8; i++) {
                    double pyPos = i == 1 ? eps60 : z9s[i].y;
                    double pyNeg = i == 1 ? -eps60 : z9s[i].y;
                    sp[i] = new Vector3d(ExactPoint3.ScaleB(z9s[i].x, k), ExactPoint3.ScaleB(pyPos, k), ExactPoint3.ScaleB(z9s[i].z, k));
                    sn[i] = new Vector3d(ExactPoint3.ScaleB(z9s[i].x, k), ExactPoint3.ScaleB(pyNeg, k), ExactPoint3.ScaleB(z9s[i].z, k));
                }
                double sj;
                Assert.True(HexMeshQuality.IsHexValid(sp[0], sp[1], sp[2], sp[3], sp[4], sp[5], sp[6], sp[7], out sj));
                Assert.False(HexMeshQuality.IsHexValid(sn[0], sn[1], sn[2], sn[3], sn[4], sn[5], sn[6], sn[7], out sj));
            }
        }

        [Fact]
        public void HexQuality_FilterAgreesWithBigIntegerOracle_RandomNearDegenerate()
        {
            // Checkerboard offset w = (+1,-1,+1,-1,+1,-1,+1,-1) is orthogonal to x0/x1/x2, so large B*w
            // cancels exactly while differences round. Exact sign is +1; dropping delta (H2/F2) flips filter to -1.
            var checkerboard = new[] {
                new Vector3d(155905834567.38666,  7382.022181032033,  42113128.038710125),
                new Vector3d(-155905834567.44482, -7382.101977231832, -42113127.49284559),
                new Vector3d(155905834566.64438,  7382.2925665374505, 42113128.81379493),
                new Vector3d(-155905834566.47308, -7382.545029423965, -42113127.675826944),
                new Vector3d(155905834567.04706,  7381.2821448611,    42113127.91433894),
                new Vector3d(-155905834567.8201,  -7381.778598273829, -42113129.2610698),
                new Vector3d(155905834567.62723,  7382.4506582532385, 42113129.21756098),
                new Vector3d(-155905834566.41306, -7382.022431716156, -42113125.020696685)
            };
            Assert.Equal(1, ExactPrincipalAxesOracle(checkerboard));
            int cbSign;
            Assert.False(HexMeshQuality.TryPrincipalAxesFilter(
                checkerboard[0], checkerboard[1], checkerboard[2], checkerboard[3],
                checkerboard[4], checkerboard[5], checkerboard[6], checkerboard[7], out cbSign));
            Assert.Equal(1, HexMeshQuality.PrincipalAxesSign(
                checkerboard[0], checkerboard[1], checkerboard[2], checkerboard[3],
                checkerboard[4], checkerboard[5], checkerboard[6], checkerboard[7]));

            var rng = new Random(20261220);
            var z9 = new[] {
                new Vector3d(1, -1, 2), new Vector3d(-1, 0, 0), new Vector3d(0, 1, 2), new Vector3d(-1, 2, -2),
                new Vector3d(2, -1, -1), new Vector3d(0, 0, 0), new Vector3d(-1, 1, 3), new Vector3d(-5, 4, 5)
            };

            int filterDecidedCount = 0;
            int fallbackCount = 0;
            var pts = new Vector3d[8];
            for (int iter = 0; iter < 20_000; iter++) {
                int mode = iter % 4;
                if (mode == 0) {
                    // Perturbed z9 across mixed binary exponents (often hits filter fallback).
                    int baseExp = rng.Next(-20, 21);
                    int pertExp = baseExp - rng.Next(0, 62);
                    for (int i = 0; i < 8; i++) {
                        pts[i] = new Vector3d(
                            ExactPoint3.ScaleB(z9[i].x, baseExp) + ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, pertExp),
                            ExactPoint3.ScaleB(z9[i].y, baseExp) + ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, pertExp),
                            ExactPoint3.ScaleB(z9[i].z, baseExp) + ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, pertExp));
                    }
                } else if (mode == 1) {
                    // Near-coplanar mixed-magnitude hexes.
                    int exp = rng.Next(-30, 31);
                    for (int i = 0; i < 8; i++) {
                        pts[i] = new Vector3d(
                            ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, exp + rng.Next(-2, 3)),
                            ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, exp + rng.Next(-2, 3)),
                            ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, exp - rng.Next(0, 50)));
                    }
                } else if (mode == 2) {
                    // General random mixed-exponent hexes (mostly decided by filter).
                    int exp = rng.Next(-30, 31);
                    for (int i = 0; i < 8; i++) {
                        pts[i] = new Vector3d(
                            ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, exp + rng.Next(-5, 6)),
                            ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, exp + rng.Next(-5, 6)),
                            ExactPoint3.ScaleB(rng.NextDouble() * 2.0 - 1.0, exp + rng.Next(-5, 6)));
                    }
                } else {
                    // Random checkerboard-cancellation family: p_i = rand(-h, h)^3 + w_i * B.
                    double bx = ExactPoint3.ScaleB(1.0 + rng.NextDouble(), rng.Next(0, 46));
                    double by = ExactPoint3.ScaleB(1.0 + rng.NextDouble(), rng.Next(0, 46));
                    double bz = ExactPoint3.ScaleB(1.0 + rng.NextDouble(), rng.Next(0, 46));
                    double h = ExactPoint3.ScaleB(1.0, rng.Next(-10, 11));
                    for (int i = 0; i < 8; i++) {
                        double w = (i & 1) == 0 ? 1.0 : -1.0;
                        pts[i] = new Vector3d(
                            (rng.NextDouble() * 2.0 - 1.0) * h + w * bx,
                            (rng.NextDouble() * 2.0 - 1.0) * h + w * by,
                            (rng.NextDouble() * 2.0 - 1.0) * h + w * bz);
                    }
                }

                int oracle = ExactPrincipalAxesOracle(pts);
                int fSign;
                bool decided = HexMeshQuality.TryPrincipalAxesFilter(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7], out fSign);
                if (decided) {
                    filterDecidedCount++;
                    Assert.NotEqual(0, fSign);
                    Assert.Equal(oracle, fSign);
                } else {
                    fallbackCount++;
                }
                Assert.Equal(oracle, HexMeshQuality.PrincipalAxesSign(
                    pts[0], pts[1], pts[2], pts[3], pts[4], pts[5], pts[6], pts[7]));
            }

            Assert.True(filterDecidedCount > 1000, "expected filter to decide many samples, got " + filterDecidedCount);
            Assert.True(fallbackCount > 100, "expected fallback to run on many samples, got " + fallbackCount);
        }

        [Fact]
        public void HexGrid_PermutedVertexOrder_ParallelEqualsSerial_BitIdentical()
        {
            List<Vector3d> verts;
            List<int[]> hexes;
            List<int> interior;
            MakeHexGrid(10, out verts, out hexes, out interior);
            var rng = new Random(42);
            foreach (int vid in interior) {
                Vector3d p = verts[vid];
                verts[vid] = new Vector3d(
                    p.x + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / 10.0),
                    p.y + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / 10.0),
                    p.z + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / 10.0));
            }

            // Fisher-Yates permutation breaking ascending-z vertex ordering (kills H11 coloring).
            int nv = verts.Count;
            var oldToNew = new int[nv];
            for (int i = 0; i < nv; i++) oldToNew[i] = i;
            var permRng = new Random(1337);
            for (int i = nv - 1; i > 0; i--) {
                int j = permRng.Next(i + 1);
                int tmp = oldToNew[i];
                oldToNew[i] = oldToNew[j];
                oldToNew[j] = tmp;
            }

            var permVerts = new Vector3d[nv];
            for (int i = 0; i < nv; i++) permVerts[oldToNew[i]] = verts[i];
            var permHexes = new List<int[]>(hexes.Count);
            foreach (int[] h in hexes) {
                var ph = new int[8];
                for (int k = 0; k < 8; k++) ph[k] = oldToNew[h[k]];
                permHexes.Add(ph);
            }

            VolumetricUntangleResult ser = new VolumetricMeshUntangler(permVerts, permHexes) { EnableParallel = false }.Compute();
            VolumetricUntangleResult par = new VolumetricMeshUntangler(permVerts, permHexes) { EnableParallel = true }.Compute();
            Assert.True(ser.Ok, ser.Error);
            Assert.True(par.Ok, par.Error);
            Assert.True(ser.InitialInvalidElements > 50);
            Assert.Equal(0, ser.FinalInvalidElements);
            Assert.Equal(0, par.FinalInvalidElements);
            Assert.Null(HexMeshQuality.NotValidReason(ser.Vertices, permHexes));
            Assert.Null(HexMeshQuality.NotValidReason(par.Vertices, permHexes));

            // Prove parallel path (count >= 32) ran and greedy coloring is proper over all 8 hex vertices.
            Assert.True(par.MaxColorClassSize >= 32, "expected MaxColorClassSize >= 32, got " + par.MaxColorClassSize);
            Assert.NotNull(par.VertexColors);
            foreach (int[] h in permHexes) {
                for (int a = 0; a < 8; a++) {
                    int ca = par.VertexColors[h[a]];
                    if (ca < 0) continue;
                    for (int b = a + 1; b < 8; b++) {
                        int cb = par.VertexColors[h[b]];
                        if (cb >= 0) Assert.NotEqual(ca, cb);
                    }
                }
            }

            for (int i = 0; i < nv; i++)
                Assert.Equal(ser.Vertices[i], par.Vertices[i]);
        }
    }
}

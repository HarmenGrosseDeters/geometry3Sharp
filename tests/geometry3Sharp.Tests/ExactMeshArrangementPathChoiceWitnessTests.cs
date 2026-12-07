using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The witness of the path choice (#2293, B2 lever 1): a large plate whose plane also holds a fan with a hub of high degree (one mesh).
    /// #2282's single-mesh rule skips the plane (4 maxDeg &lt; N), so the legacy join pays about deg^2 self-pairs at the hub; the cost rule
    /// S + 300 kmin &gt;= 100 N certifies it (S ~ deg^2). Uses the API of the base only, so that it runs (and fails) there.
    /// </summary>
    public class ExactMeshArrangementPathChoiceWitnessTests
    {
        [Fact]
        public void PlateWithABigHub_CertifiesTheHubPlane()
        {
            // plate of 160 x 160 cells (51k triangles) and a fan of 8000 wedges beside it in z = 0, one mesh; a blob crosses the plate
            List<DMesh3> inputs = PathChoiceCases.PlateWithHub(160, 8000);
            var arr = new ExactMeshArrangement(inputs) { SelfIntersections = true, RegionClipping = true };
            arr.Compute();
            // (the base skipped the plane: Stage5EntriesCertified 0, and the legacy join tested about 8000^2 / 2 hub pairs; 4 threads:
            // 2.5 s legacy, 1.5 s certified)
            Assert.True(arr.UsedLinearCoplanarPairs);
            Assert.True(arr.Stage5EntriesCertified >= 1, $"{arr.Stage5EntriesCertified} entries certified");
            // the arrangement of the legacy pair path (LinearCoplanarPairs = false), pinned: computing it here would take the test past its
            // time. (The inputs use PortableMath's correctly rounded sine and cosine: with Math.Sin / Math.Cos the platforms' libm built other
            // inputs, and windows-net10 and net48 pinned other hashes, #2300)
            Assert.Equal("B5F03927D07058FC6CC91FD90F85C90734E14B5E5AA0B6ACEC8751D5538567E2", PathChoiceCases.ArrangementHash(arr));
        }
    }

    /// <summary> procedural inputs and hashes of the path choice tests (ExactMeshArrangementPathChoice*Tests); the trigonometry is PortableMath's
    /// (correctly rounded), so the inputs are the same on every platform </summary>
    internal static class PathChoiceCases
    {
        // a closed blob: normalized-cube sphere with smooth lobes (no two faces coplanar), rotated generically
        internal static DMesh3 Blob(int edgeVertices, double radius, Vector3d centre, double angleDeg)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = edgeVertices, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1 + 0.3 * PortableMath.Sin(4 * p.x + 0.3) * PortableMath.Sin(7 * p.y + 0.7) * PortableMath.Sin(5 * p.z + 1.1);
                m.SetVertex(v, p * (radius * s));
            }
            MeshTransforms.Rotate(m, Vector3d.Zero, PortableMath.AxisAngleD(new Vector3d(0.3, 0.5, 0.8).Normalized, angleDeg));
            MeshTransforms.Translate(m, centre);
            return m;
        }

        internal static List<DMesh3> BlobPair()
        {
            return new List<DMesh3> { Blob(10, 1.0, Vector3d.Zero, 0), Blob(8, 0.8, new Vector3d(0.21, -0.13, 0.07), 37) };
        }

        // a closed box whose faces are grids of n x n points (vertex degree at most 6)
        internal static DMesh3 FineBox(double x0, double y0, double z0, double x1, double y1, double z1, int n)
        {
            return new GridBox3Generator() {
                Box = new Box3d(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)),
                EdgeVertices = n
            }.Generate().MakeDMesh();
        }

        // a cylinder with fan caps (4 n triangles, a hub of degree n on each cap)
        internal static DMesh3 FanCylinder(int n)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                lo[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 0));
                hi[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 10));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
            }
            return m;
        }

        // the fan cylinder and a small sphere on its top hub (#2257)
        internal static List<DMesh3> FanCylinderAndBall(int n)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            return new List<DMesh3> { FanCylinder(n), ball };
        }

        // open sheets in z: a grid (degree at most 6) and a radial fan of n wedges (hub degree n)
        internal static DMesh3 GridSheetZ(double x0, double y0, double x1, double y1, double z, int nx, int ny)
        {
            var m = new DMesh3();
            var vid = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix)
                for (int iy = 0; iy <= ny; ++iy)
                    vid[ix, iy] = m.AppendVertex(new Vector3d(x0 + (x1 - x0) * ix / nx, y0 + (y1 - y0) * iy / ny, z));
            for (int ix = 0; ix < nx; ++ix)
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            return m;
        }

        internal static DMesh3 RadialFanSheetZ(int n, double r, double z, double cx, double cy)
        {
            var m = new DMesh3();
            int c = m.AppendVertex(new Vector3d(cx, cy, z));
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                ring[i] = m.AppendVertex(new Vector3d(cx + r * PortableMath.Cos(a), cy + r * PortableMath.Sin(a), z));
            }
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(c, ring[i], ring[(i + 1) % n]);
            return m;
        }

        // a plate of cells x cells grid cells over [0, 16]^2 in z = 0 and a fan of hub wedges beside it on the same plane (one mesh), with a
        // blob crossing the plate
        internal static List<DMesh3> PlateWithHub(int cells, int hub)
        {
            DMesh3 plate = GridSheetZ(0, 0, 16, 16, 0.0, cells, cells);
            MeshEditor.Append(plate, RadialFanSheetZ(hub, 4.0, 0.0, 24, 8));
            return new List<DMesh3> { plate, Blob(12, 3.0, new Vector3d(8, 8, 0.5), 37) };
        }

        // vertex ids and bits of the coordinates, triangle ids and corners, in the order of the mesh
        internal static string MeshHash(DMesh3 mesh)
        {
            if (mesh == null)
                return "null";
            var buf = new List<byte>();
            void Int(int v) { buf.AddRange(BitConverter.GetBytes(v)); }
            void Dbl(double d) { buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(d))); }
            Int(mesh.VertexCount); Int(mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                Int(vid); Dbl(p.x); Dbl(p.y); Dbl(p.z);
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Int(tid); Int(t.a); Int(t.b); Int(t.c);
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
        }

        // the output pieces of an arrangement: mesh, source and the exact corners, in output order
        internal static string ArrangementHash(ExactMeshArrangement arr)
        {
            var buf = new List<byte>();
            void Int(int v) { buf.AddRange(BitConverter.GetBytes(v)); }
            void Pt(int pid)
            {
                ExactPoint3 p = arr.Exact(pid);
                foreach (var part in new[] { p.X, p.Y, p.Z, p.W }) {
                    byte[] b = part.ToByteArray();
                    Int(b.Length);
                    buf.AddRange(b);
                }
            }
            Int(arr.ScaleExp);
            Int(arr.Output.Count);
            foreach (var o in arr.Output) {
                Int(o.Mesh); Int(o.Source);
                Pt(o.A); Pt(o.B); Pt(o.C);
            }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
        }
    }
}

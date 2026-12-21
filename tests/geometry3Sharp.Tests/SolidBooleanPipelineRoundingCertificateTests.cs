using System;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The final check of SolidBooleanPipeline reuses the certificate of the boolean's rounding (#2751): where the result is the boolean's
    /// rounded mesh as its rounding certified it clean, unedited since, and has no contacts, the self-intersection search is skipped. The
    /// report and the result are the ones of the full check (CheckRoundingCertificateOnThisThread runs both and throws on a difference); a
    /// result with contacts, an edit after the boolean (MinThickness, a reduction, BeforeReduction), a batched union or a rounding that is
    /// not clean runs the full check as before.
    /// </summary>
    public class SolidBooleanPipelineRoundingCertificateTests
    {
        static DMesh3 Sphere(double r, Vector3d c, int n = 6)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = r, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, c);
            return m;
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();
        }

        static string Hash(DMesh3 m)
        {
            if (m == null) return "null";
            using (var sha = SHA256.Create())
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(m.VertexCount); bw.Write(m.TriangleCount);
                foreach (int vid in m.VertexIndices()) {
                    Vector3d v = m.GetVertex(vid);
                    bw.Write(vid); bw.Write(BitConverter.DoubleToInt64Bits(v.x)); bw.Write(BitConverter.DoubleToInt64Bits(v.y)); bw.Write(BitConverter.DoubleToInt64Bits(v.z));
                }
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    bw.Write(tid); bw.Write(t.a); bw.Write(t.b); bw.Write(t.c);
                }
                bw.Flush();
                return Convert.ToBase64String(sha.ComputeHash(ms.ToArray()));
            }
        }

        // a run with the certificate allowed and checked against the full search, and the same run without the certificate; uses: how often
        // the first used it
        static (SolidBooleanPipeline with, SolidBooleanPipeline without, long uses) Both(Func<SolidBooleanPipeline> make)
        {
            SolidBooleanPipeline a = make(), b = make();
            long before = SolidBooleanPipeline.RoundingCertificateUsesOnThisThread;
            SolidBooleanPipeline.CheckRoundingCertificateOnThisThread = true;
            try { a.Compute(); } finally { SolidBooleanPipeline.CheckRoundingCertificateOnThisThread = false; }
            long uses = SolidBooleanPipeline.RoundingCertificateUsesOnThisThread - before;
            SolidBooleanPipeline.NoRoundingCertificateOnThisThread = true;
            try { b.Compute(); } finally { SolidBooleanPipeline.NoRoundingCertificateOnThisThread = false; }
            Assert.Equal(uses, SolidBooleanPipeline.RoundingCertificateUsesOnThisThread - before);
            AssertSame(a, b);
            return (a, b, uses);
        }

        static void AssertSame(SolidBooleanPipeline a, SolidBooleanPipeline b)
        {
            Assert.Equal(b.Status, a.Status);
            Assert.Equal(Hash(b.Result), Hash(a.Result));
            Assert.Equal(b.Report.NotCleanReason, a.Report.NotCleanReason);
            Assert.Equal(b.Report.ContactsResult, a.Report.ContactsResult);
            Assert.Equal(b.Report.SelfIntersectingTriangles, a.Report.SelfIntersectingTriangles);
            Assert.Equal(b.Report.OnlyContacts, a.Report.OnlyContacts);
            Assert.Equal(b.Report.ResultTriangles, a.Report.ResultTriangles);
        }

        static string Key(SolidBooleanPipeline p) => p.Status + "/" + Hash(p.Result) + "/" + p.Report.NotCleanReason + "/" + p.Report.ContactsResult + "/" +
            p.Report.SelfIntersectingTriangles + "/" + p.Report.OnlyContacts + "/" + p.Report.ResultTriangles;

        // the result and report fields recorded on master f0ec2ab8 (before this change): the certificate's path matches master, not only the
        // switch-off path of this change (REVIEW_CHECKLIST class 15)
        [Theory]
        [InlineData(Ops.Union, "Success/MSxTXkZDikkTNmWfyZ9MtFYzdAL6oNkh2/gEZX7l6Zo=//0/0/False/632")]
        [InlineData(Ops.Difference, "Success/63w5XTjp9ynCnOfY0RheGwNuGr4AukcHuHPNm0oAHZU=//0/0/False/452")]
        [InlineData(Ops.Intersection, "Success/69uuvIOZjqXb+XhWd8A0XoslhmksY9AKLpAAEa8hOuI=//0/0/False/268")]
        public void CertifiedResult_EqualsMaster(Ops op, string master)
        {
            var r = Both(() => new SolidBooleanPipeline(Sphere(1, Vector3d.Zero), Sphere(1, new Vector3d(1.2, 0.1, 0.05)), op));
            Assert.Equal(1, r.uses);
            Assert.Equal(master, Key(r.with));
        }

        [Fact]
        public void ResultWithContacts_EqualsMaster()
        {
            var r = Both(() => new SolidBooleanPipeline(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), Ops.Union));
            Assert.Equal("Success/tecfbTobAQ3WXwrNmogjCqkORiK7QgO0UiFcNQzxK84=/self-intersections/2/0/True/24", Key(r.with));
        }

        [Theory]
        [InlineData(Ops.Union)]
        [InlineData(Ops.Difference)]
        [InlineData(Ops.Intersection)]
        public void CertifiedResult_SkipsTheSearch_WithTheSameResultAndReport(Ops op)
        {
            var r = Both(() => new SolidBooleanPipeline(Sphere(1, Vector3d.Zero), Sphere(1, new Vector3d(1.2, 0.1, 0.05)), op));
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, r.with.Status);
            Assert.Equal("", r.with.Report.NotCleanReason);
            Assert.Equal(0, r.with.Report.ContactsResult);
            Assert.True(r.with.Result.TriangleCount > 0);
            Assert.Equal(1, r.uses);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CertifiedResult_InEveryFrame_IsUsedAndAgrees(string name)
        {
            Similarity s = Similarity.ByName(name);
            var r = Both(() => new SolidBooleanPipeline(Invariance.Transformed(Sphere(1, Vector3d.Zero), s),
                Invariance.Transformed(Sphere(1, new Vector3d(1.2, 0.1, 0.05)), s), Ops.Union));
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, r.with.Status);
            Assert.Equal("", r.with.Report.NotCleanReason);
            Assert.Equal(1, r.uses);
        }

        // two boxes that share an edge: the union keeps two vertices at each position along it (contacts). The rounding treats vertices at one
        // position as one and certifies the mesh; the final check counts the touch as a self-intersection. The certificate does not decide it
        [Fact]
        public void ResultWithContacts_RunsTheFullSearch()
        {
            var r = Both(() => new SolidBooleanPipeline(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), Ops.Union));
            Assert.True(r.with.Report.ContactsResult > 0);
            Assert.Equal("self-intersections", r.with.Report.NotCleanReason);
            Assert.True(r.with.Report.OnlyContacts);
            Assert.Equal(0, r.uses);
        }

        // an edit after the boolean (here a test hook that pushes a vertex through the other side of the sphere) is not covered by the certificate
        [Fact]
        public void EditBeforeReduction_RunsTheFullSearch()
        {
            Func<SolidBooleanPipeline> make = () => {
                var p = new SolidBooleanPipeline(Sphere(1, Vector3d.Zero), Sphere(1, new Vector3d(1.2, 0.1, 0.05)), Ops.Union);
                ExactMeshBoolean last = null;
                p.ConfigureBoolean = (op) => last = op;
                p.BeforeReduction = () => {
                    // (the edit reaches the mesh the pipeline reduces and checks: the boolean's result)
                    DMesh3 m = last.Result;
                    int far = m.VertexIndices().OrderBy(v => m.GetVertex(v).x).First();
                    m.SetVertex(far, m.GetVertex(far) + new Vector3d(3.5, 0, 0));
                };
                return p;
            };
            var r = Both(make);
            Assert.Equal("self-intersections", r.with.Report.NotCleanReason);
            Assert.Equal(0, r.uses);
        }

        [Fact]
        public void Reduction_RunsTheFullSearch()
        {
            var r = Both(() => new SolidBooleanPipeline(Sphere(1, Vector3d.Zero, 10), Sphere(1, new Vector3d(1.2, 0.1, 0.05), 10), Ops.Union) { TargetFraction = 0.5 });
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, r.with.Status);
            Assert.Equal(0, r.uses);
        }

        [Fact]
        public void MinThicknessRemoval_RunsTheFullSearch()
        {
            // (a plate 1e-3 thick far from the spheres: MinThickness 0.01 removes it)
            var r = Both(() => new SolidBooleanPipeline(new[] { Sphere(1, Vector3d.Zero), Sphere(1, new Vector3d(1.2, 0.1, 0.05)), Box(5, 0, 1, 6, 1, 1.001) }, Ops.Union) { MinThickness = 0.01 });
            Assert.True(r.with.Report.RemovedThinSolids.Count > 0);
            Assert.Equal(0, r.uses);
        }

        [Fact]
        public void BatchedUnion_RunsTheFullSearch()
        {
            var r = Both(() => new SolidBooleanPipeline(new[] { Sphere(1, Vector3d.Zero), Sphere(1, new Vector3d(1.2, 0.1, 0.05)), Sphere(1, new Vector3d(0.5, 1.1, -0.1)) }, Ops.Union)
                { BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched });
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, r.with.Status);
            Assert.Equal(0, r.uses);
        }

        // a success whose rounding is not clean (AcceptThinRemovedThickness accepted a removed cube: the audit case of
        // ExactMeshBooleanAcceptThinRemovedTests) certifies nothing; nor does a clean rounding for another mesh than its result
        [Fact]
        public void RoundingCertifies_OnlyACleanRoundingOfThatMesh()
        {
            DMesh3 big = Box(0, 0, 0, 1024, 1024, 1024), tiny = Box(1100, 0, 0, 1100 + Math.Pow(2, -10), Math.Pow(2, -10), Math.Pow(2, -10));
            var accepted = new ExactMeshBoolean(big, tiny, Ops.Union) { StrictRounding = true, AcceptThinRemovedThickness = 1e-3, RoundingMaxDisplacement = 1e-5 };
            accepted.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, accepted.Status);
            Assert.False(accepted.Rounding.IsClean);
            Assert.False(SolidBooleanPipeline.RoundingCertifies(accepted, accepted.Result));

            var clean = new ExactMeshBoolean(Sphere(1, Vector3d.Zero), Sphere(1, new Vector3d(1.2, 0.1, 0.05)), Ops.Union) { StrictRounding = true };
            clean.Compute();
            Assert.True(SolidBooleanPipeline.RoundingCertifies(clean, clean.Result));
            Assert.False(SolidBooleanPipeline.RoundingCertifies(clean, new DMesh3(clean.Result)));
            Assert.False(SolidBooleanPipeline.RoundingCertifies(null, clean.Result));
        }
    }
}

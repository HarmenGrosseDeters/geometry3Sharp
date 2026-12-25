using g3;
using gs;
using PrintPrep.Core.Oracles;
using Xunit;
using Xunit.Abstractions;

namespace PrintSplit.Tests;

public sealed class ObliqueCutDiagnosticTests
{
    private readonly ITestOutputHelper _output;
    public ObliqueCutDiagnosticTests(ITestOutputHelper output) => _output = output;

    [Fact]
    public void Diagnose_SolidPlaneCut_ObliquePlane_Rejoin()
    {
        DMesh3 box = ProceduralParts.Box(300, 100, 80);
        Quaterniond rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 35.0);
        DMesh3 turned = ProceduralParts.TransformCopy(box, 1.0, rot, new Vector3d(25, -40, 15));

        Vector3d center = turned.GetBounds().Center;
        Vector3d normal = (rot * Vector3d.AxisX).Normalized;

        var cut = new SolidPlaneCut(turned, center, normal) { ComputeRemoved = true };
        Assert.True(cut.Compute());
        _output.WriteLine($"SolidPlaneCut: Status={cut.Status}, IsExact={cut.IsExact}, KeptKind={cut.KeptKind}, RemovedKind={cut.RemovedKind}");
        _output.WriteLine($"Kept tris={cut.Kept.TriangleCount}, Removed tris={cut.Removed.TriangleCount}");

        // Check pairwise intersection (overlap between Kept and Removed)
        var inter = new ExactMeshBoolean(cut.Kept, cut.Removed, ExactMeshBoolean.Operations.Intersection) { SafeRounding = true };
        Assert.True(inter.Compute());
        double interVol = inter.Result != null && inter.Result.TriangleCount > 0
            ? ExactVolumeOracle.ComputeSignedVolume(inter.Result).ToDouble()
            : 0.0;
        _output.WriteLine($"Intersection(Kept, Removed): status={inter.Status}, tris={inter.Result?.TriangleCount ?? 0}, vol={interVol:E6}, roundingClean={inter.RoundingClean}");

        // Check union (rejoining Kept and Removed)
        var uni = new ExactMeshBoolean(cut.Kept, cut.Removed, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
        Assert.True(uni.Compute());
        string notClean = MeshRobustRepair.NotCleanReason(uni.Result, checkSelfIntersections: true);
        double uniVol = ExactVolumeOracle.ComputeSignedVolume(uni.Result).ToDouble();
        double origVol = ExactVolumeOracle.ComputeSignedVolume(turned).ToDouble();
        var hd = new MeshHausdorffDistance(turned, uni.Result) { Symmetric = true, Tolerance = 1e-3 };
        hd.Compute();
        _output.WriteLine($"Union(Kept, Removed): status={uni.Status}, tris={uni.Result.TriangleCount}, roundingClean={uni.RoundingClean}, contacts={uni.Contacts}, notClean='{notClean}'");
        _output.WriteLine($"  origVol={origVol:G12}, uniVol={uniVol:G12}, relErr={Math.Abs(uniVol - origVol) / origVol:E3}, Hausdorff=[{hd.LowerBound:G6}, {hd.UpperBound:G6}]");

        // Compare cut-face vertices between Kept and Removed
        double tol = 1e-6;
        var keptCutVerts = cut.Kept.VertexIndices().Select(vid => (vid, v: cut.Kept.GetVertex(vid))).Where(x => Math.Abs((x.v - center).Dot(normal)) < tol).ToList();
        var remCutVerts = cut.Removed.VertexIndices().Select(vid => (vid, v: cut.Removed.GetVertex(vid))).Where(x => Math.Abs((x.v - center).Dot(normal)) < tol).ToList();
        double maxMatchDist = 0;
        int unmatched = 0;
        foreach (var (kvid, kv) in keptCutVerts)
        {
            var nearest = remCutVerts.OrderBy(r => kv.Distance(r.v)).First();
            double best = kv.Distance(nearest.v);
            if (best > maxMatchDist) maxMatchDist = best;
            if (best > 0)
            {
                unmatched++;
                _output.WriteLine($"  Diff vert: Kept[{kvid}]={kv} vs Rem[{nearest.vid}]={nearest.v}, dist={best:E6}, dotN_K={(kv - center).Dot(normal):E6}, dotN_R={(nearest.v - center).Dot(normal):E6}");
            }
        }
        _output.WriteLine($"Cut-face verts: Kept={keptCutVerts.Count}, Removed={remCutVerts.Count}, non-identical={unmatched}, maxDist={maxMatchDist:E6}");

        // Test if snapping the 1-ulp differing cut vertices of Removed onto Kept's identical positions makes Union cancel cleanly!
        var remSnapped = new DMesh3(cut.Removed, bCompact: true);
        int snappedCount = 0;
        foreach (int rvid in remSnapped.VertexIndices())
        {
            Vector3d rv = remSnapped.GetVertex(rvid);
            if (Math.Abs((rv - center).Dot(normal)) >= tol) continue;
            var nearest = keptCutVerts.OrderBy(k => rv.Distance(k.v)).First();
            double d = rv.Distance(nearest.v);
            if (d > 0 && d < 1e-9)
            {
                remSnapped.SetVertex(rvid, nearest.v);
                snappedCount++;
            }
        }
        var uniSnap = new ExactMeshBoolean(cut.Kept, remSnapped, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
        Assert.True(uniSnap.Compute());
        var hdSnap = new MeshHausdorffDistance(turned, uniSnap.Result) { Symmetric = true, Tolerance = 1e-4 };
        hdSnap.Compute();
        _output.WriteLine($"After snapping {snappedCount} cut vert(s): Union tris={uniSnap.Result.TriangleCount}, roundingClean={uniSnap.RoundingClean}, contacts={uniSnap.Contacts}, notClean='{MeshRobustRepair.NotCleanReason(uniSnap.Result, true)}', Hausdorff=[{hdSnap.LowerBound:E3}, {hdSnap.UpperBound:E3}]");
    }

    [Fact]
    public void Diagnose_MeshSweepCollision_FlushSeatingAndBinaryStl()
    {
        DMesh3 box = ProceduralParts.Box(280, 90, 70);
        var pipe = new PrintSplit.Core.PrintSplitPipeline
        {
            Options = new PrintSplit.Core.SplitOptions
            {
                BuildVolume = new Vector3d(200, 200, 200),
                Clearance = 0.2,
                PinRadius = 3.0,
                PinLength = 6.0,
                Format = PrintSplit.Core.OutputFormat.Stl,
                BinaryStl = true
            }
        };
        string tmpDir = Path.Combine(Path.GetTempPath(), "printsplit_binstl_" + Guid.NewGuid().ToString("N"));
        try
        {
            PrintSplit.Core.SplitResult res = pipe.RunMesh(box, tmpDir, "binstl_diag");
            Assert.Equal(PrintSplit.Core.SplitStatus.Success, res.Status);

            // Check flush seating (stopGap = 0.0) on MeshSweepCollision
            var cut = res.Cuts[0];
            var flush = PrintSplit.Core.AssemblyChecker.SweepPair(
                "flush_check", cut.CutId, cut.KeptPieceIds[0], cut.RemovedPieceIds[0],
                res.Pieces[cut.KeptPieceIds[0]].FinalWorldMesh,
                res.Pieces[cut.RemovedPieceIds[0]].FinalWorldMesh,
                cut.PlaneNormal, -cut.PlaneNormal,
                startBackoff: 12.0, stopGap: 0.0);
            _output.WriteLine($"Flush seating (stopGap=0.0): Status={flush.Status}, TOI={flush.EarliestTimeOfImpact:G9}");

            // Check binary STL round-trip cleanliness on pinned meshes
            foreach (string stl in Directory.GetFiles(tmpDir, "*.stl"))
            {
                DMesh3 loaded = StandardMeshReader.ReadMesh(stl);
                CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(loaded, checkSelfIntersections: true);
                _output.WriteLine($"Binary STL '{Path.GetFileName(stl)}': tris={loaded.TriangleCount}, clean={clean.Clean}, reason='{clean.Reason}'");
            }
        }
        finally
        {
            if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
        }
    }
}

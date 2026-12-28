#!/usr/bin/env python3
"""Decide from the changed files of a pull request which parts of CI have to run (docs/internal/QA.md, "Test tiers").

A PR that changes only tools, benchmarks or docs that the library build and the test projects do not read need not run
the library test suites (net10.0, net48 shards, Clipper2): the library is the same, and the tests of the tool or
benchmark that changed run anyway (tool tests, benchmark builds, the package checks). Anything not known to be
irrelevant counts as relevant: a path is "tool only" only if it is under tools/, benchmarks/ or docs/ and is not
one the test projects read (SHARED below; test_ci_scope.py checks that every path a tests/*.csproj includes from
there is listed; a test that opens a file there by path needs a hand-made entry). Markdown files outside docs/internal/design are not CI triggers at all (the paths filter of ci.yml).

Prints key=value lines for $GITHUB_OUTPUT:
    library=true|false    the library test suites run (net10.0, net48, Clipper2)
    g3cli=true|false      the g3cli tests run (the library changed, or tools/g3cli did)
    determinism=true|false  the PR part of determinism.yml runs (the harness, the reach tool, the doc examples, the core math benchmark)
    bench=true|false      the Python tests of the benchmarks (benchmarks/**, tools/FPTaylorPilot/**) run on a PR (owner 2026-12-08, item 2 of the CI audit)
    reader_fuzz=true|false, mesh_fuzz=true|false   the unit tests of tools/ReaderFuzzPilot / tools/MeshFuzzPilot run on a PR
    clipper2=true|false   the Clipper2 test step, pack and package smoke test run on a PR (addons/geometry3Sharp.Clipper2/**, tests/geometry3Sharp.Clipper2.Tests/**)
    godot=true|false      the Godot adapter test step, pack and package smoke test run on a PR (addons/geometry3Sharp.Godot/**, tests/geometry3Sharp.Godot.Tests/**, tests/GodotPackageSmokeTest/**)
    mesher2d=true|false   the acceptance gates of the 2D mesher run on a PR (its sources, benchmarks/Meshing2Benchmark/**)
    printprep=true|false  the tests of the print preparation demo run on a PR (demos/PrintPrep/** and the operations it chains)
                          (a scheduled master batch, workflow_dispatch and tags run all of them: ci.yml)
    ps1=true|false        the benchmark checks of the net48 job run: the reporting regression (benchmarks/MeshRepairBenchmark changed) and
                          the net48 / net10.0 smoke run of benchmarks/net48-compare (that directory or one of its three benchmarks changed)

With --quick (the job `quick` of ci.yml, the first stage of PR CI, owner 2026-11-23) it prints instead:
    filter=<dotnet test filter>   the net10.0 tests of the changed areas (empty: no library test to run)
    broad=true|false              a change too broad to map (test harness, build settings, a type that most tests use):
                                  the smoke set plus the directly named classes only; the full matrix (label `full-ci`) is the gate
                                  (for a type that very many tests use, the tests of the library files that use it are left out too)
and with --summary <file> a markdown summary of the selection (appended).

With --net48-builds (the job `quick`, owner 2026-12-06) it prints one line `<csproj>|<build properties>` for every net48-capable project that
the changed paths on stdin touch (read from the csproj files, see net48_projects), and with --summary <file> a markdown note: the net48 build the
quick stage adds, so that a PR that changes a net48-capable benchmark or tool cannot pass quick and break net48 (#2270). Nothing else is built: the
library and the test projects of the job `netstandard` are not selected.

With --platform (the job `windows-net10` of the full stage, owner 2026-11-27) it prints filter=<dotnet test filter>: the --quick
selection of the changed paths on stdin (none for a run that is not a PR) plus the fixed set PLATFORM_PREFIXES.

With --net48 pr (the job `netstandard` of a pull request or a batched master run, owner 2026-12-03 and 2026-12-25) it prints
filter=<dotnet test filter>: the platform set and the --quick selection of the changed paths on stdin. The full net48 suite
is split by tools/net48_split.py.

Usage:
    git diff --name-only HEAD^1 HEAD | python3 tools/ci_scope.py
    python3 tools/ci_scope.py --all        # push to master, manual runs: everything
    git diff --name-only HEAD^1 HEAD | python3 tools/ci_scope.py --quick [--summary <file>]
    python3 tools/ci_scope.py --net11 a|b      # the filter of a leg of the job net11 (the full suite on .NET 11 in two halves)
    python3 tools/ci_scope.py --quick-g3cli    # the filter of the g3cli contract tests of the job quick
    git diff --name-only HEAD^1 HEAD | python3 tools/ci_scope.py --platform [--leg k/n] [--summary <file>]
    git diff --name-only HEAD^1 HEAD | python3 tools/ci_scope.py --windows-legs   # one leg, or as many as the selection needs by expected test time
    git diff --name-only HEAD^1 HEAD | python3 tools/ci_scope.py --net48-legs     # the same for the leg `pr` of netstandard
    git diff --name-only HEAD^1 HEAD | python3 tools/ci_scope.py --net48 pr [--summary <file>]
"""

import fnmatch
import functools
import json
import os
import re
import sys
import xml.etree.ElementTree as ET

# directories and files below tools/, benchmarks/, docs/ that the test projects (tests/*/*.csproj) or the library read
SHARED = (
    "benchmarks/QuadtreeBenchmark/",
    "benchmarks/Meshing2Benchmark/Oracle/",
    "benchmarks/Meshing2Benchmark/Candidates/",
    "benchmarks/Meshing2Benchmark/MeshCommand.cs",
    "benchmarks/Meshing2Benchmark/golden/",
    "benchmarks/TerrainBenchmark/ClosestFields.cs",
    "tools/QuadJudge/QuadJudge.cs",       # QuadJudgeTests (the judge of quad-reference.yml)
    "benchmarks/Shared/UvEvaluation.cs",   # UVAtlasEvaluationTests (the evaluation of a UV atlas)
    "benchmarks/ReducerRemesherBaseline/Harness.cs",
    "benchmarks/BooleanComparison/ContactTransforms.cs",       # ThingiContactTransformTests
    "benchmarks/BooleanComparison/Pinches.cs",                 # BooleanComparisonPinchesTests
    "benchmarks/BooleanComparison/InsideOutDiagnostics.cs",    # BooleanComparisonInsideOutDiagnosticsTests
    "benchmarks/BooleanComparison/Profile.cs",                 # BooleanComparisonProfileAbTests
    "benchmarks/BooleanComparison/Nary.cs",                    # compiled with Profile.cs
    "benchmarks/BooleanComparison/BenchMesh.cs",               # compiled with Profile.cs
    "benchmarks/net48-compare/NetCompat.cs",                   # compiled with Profile.cs
    "demos/G3Demos/Demos/DigChunks.cs",                         # DigChunksTests (the chunked dig engine of the tunnel digger demo)
    "demos/G3Demos/Demos/DigGame.cs",                          # DigGameTests
    "demos/G3Demos/Demos/MineGame.cs",                         # MineGameTests
    "demos/G3Demos/Demos/TunnelBoring.cs",                     # TunnelBoringTests
    "demos/G3Demos/Demos/TunnelGeology.cs",                    # TunnelGeologyTests
    "demos/G3Demos/Demos/TunnelStability.cs",                  # TunnelStabilityTests
    "demos/G3Demos/Demos/TunnelNav.cs",                        # TunnelNavTests
    "demos/G3Demos/Demos/TunnelChallenge.cs",                  # TunnelChallengeTests
    "demos/G3Demos/Demos/TunnelShare.cs",                      # TunnelShareTests
    "demos/G3Demos/Demos/Core.cs",                             # compiled into the tests with it
    "demos/LigniteDesktop/BooleanHealthLog.cs",   # compiled into the tests (BooleanHealthLogTests)
    "demos/LigniteDesktop/AutoMineCoordinator.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/ManualExcavatorController.cs",   # compiled into the tests (ManualExcavatorTests)
    "demos/LigniteDesktop/MachineModelLoader.cs",   # compiled into the tests (MachineModelLoaderTests)
    "demos/LigniteDesktop/CopernicusDem.cs",   # compiled into the tests (CopernicusDemTests)
    "demos/LigniteDesktop/NrwGroundwaterCalibration.cs",   # compiled into the tests (NrwGroundwaterCalibrationTests)
    "demos/LigniteDesktop/SurfaceTextures.cs",   # compiled into the tests (LigniteSurfaceTexturesTests)
    "demos/LigniteDesktop/ConveyorNetwork.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/DgmGeoTiffImport.cs",   # compiled into the tests (DgmGeoTiffImportTests)
    "demos/LigniteDesktop/GroundSection.cs",   # compiled into the tests (GroundSectionTests)
    "demos/LigniteDesktop/DgmTileStore.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/ExactDigWorld.cs",   # compiled into the tests (ExactDigTests, MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/CutBlockPlan.cs",   # compiled into the tests (CutBlockPlanTests)
    "demos/LigniteDesktop/SurveyReconciliation.cs",   # compiled into the tests (SurveyReconciliationTests)
    "demos/LigniteDesktop/GeologySurfaces.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/LayeredTetMesher.cs",   # compiled into the tests (LigniteLayeredTetTests)
    "demos/LigniteDesktop/MachineAvailability.cs",   # compiled into the tests (LigniteFlowCausalityTests)
    "demos/LigniteDesktop/McpBridgeServer.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/MineTimeModel.cs",   # compiled into the tests (MineTimeModelTests, MinePlanTests, ConveyorSpreaderTests)
    "demos/LigniteDesktop/MinePlan.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/PitLake.cs",   # compiled into the tests (PitLakeTests)
    "demos/LigniteDesktop/MineWater.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/MiningPlan.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/ScanVolume.cs",   # compiled into the tests (ScanVolumeTests)
    "demos/LigniteDesktop/ExcavatorWheelKinematics.cs",   # compiled into the tests (LigniteThreadingArchitectureTests)
    "demos/LigniteDesktop/EgoKinematicsEngine.cs",   # compiled into the tests (LigniteThreadingArchitectureTests)
    "demos/LigniteDesktop/SimBackgroundPlanner.cs",   # compiled into the tests (LigniteThreadingArchitectureTests)
    "demos/LigniteDesktop/SimPerfCensus.cs",   # compiled into the tests (LigniteThreadingArchitectureTests)
    "demos/LigniteDesktop/SliceOptimizer.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/PitDesign.cs",   # compiled into the tests (PitDesignTests)
    "demos/LigniteDesktop/DesignSurface.cs",   # compiled into the tests (DesignSurfaceTests)
    "demos/LigniteDesktop/CutToDesignPlanner.cs",   # compiled into the tests (DesignSurfaceTests)
    "demos/LigniteDesktop/UltimatePitShell.cs",   # compiled into the tests (UltimatePitShellTests)
    "demos/LigniteDesktop/PushbackScheduler.cs",   # compiled into the tests (PushbackSchedulerTests)
    "demos/LigniteDesktop/MassHaulBalance.cs",   # compiled into the tests (MassHaulBalanceTests)
    "demos/LigniteDesktop/CorridorAlignment.cs",   # compiled into the tests (CorridorAlignmentTests)
    "demos/LigniteDesktop/GeologyPartition.cs",   # compiled into the tests (GeologyPartitionTests)
    "demos/LigniteDesktop/PitOffsetDesign.cs",   # compiled into the tests (PitOffsetDesignTests)
    "demos/LigniteDesktop/SurfaceChangeRadar.cs",   # compiled into the tests (SurfaceChangeRadarTests)
    "demos/LigniteDesktop/LigniteEvalScorecard.cs",   # compiled into the tests (LigniteEvalScorecardTests)
    "demos/LigniteDesktop/EarthworksSlice.cs",   # compiled into the tests (EarthworksSliceTests)
    "demos/LigniteDesktop/ExtractionSequence.cs",   # compiled into the tests (PitDesignTests)
    "demos/LigniteDesktop/SimulationWorker.cs",   # compiled into the tests (ConveyorSpreaderTests)
    "demos/LigniteDesktop/SpreaderAgent.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/TerrainPlanner.cs",   # compiled into the tests (MinePlanTests, ConveyorSpreaderTests, MineWaterTests)
    "demos/LigniteDesktop/TerrainRouteGrid.cs",   # compiled into the tests (LigniteDriveRouteTests)
    "demos/G3Demos/Demos/ComplexShapes.cs",
    "demos/G3Demos/Demos/CorridorDemo.cs",                      # CorridorDemoTests (the road corridor demo)
    "tools/analyzers/",
    "tools/PredicateCompiler/Compiler.cs",
    "tools/PredicateCompiler/Monomials.cs",
    "tools/PredicateCompiler/SymbolicTaylorVerify.cs",
    "tools/PredicateCompiler/predicates.spec",
    "tools/PredicateCompiler/indirect.spec",
    "tools/PredicateCompiler/doubles.spec",
    "tools/PredicateCompiler/bisector.spec",   # GeneratedPredicatesBisectorTests
    "tools/g3cli/TrianglePolyFormat.cs",
    "tools/ReaderFuzzPilot/FuzzTarget.cs",        # ReaderFuzzReplayTests
    "tools/ReaderFuzzPilot/ReaderTargets.cs",
    "tools/ReaderFuzzPilot/ReplayMutations.cs",
    "docs/examples/",
    "docs/OPERATIONS.md",             # DocExamplesTests
    "docs/ROBUSTNESS_SWEEP.md",      # RobustnessSweepTests
    "docs/internal/design/EXACT_FALLBACK_MONOMIALS.md",
    "docs/internal/design/FIXED_WIDTH_EXACT_POINTS.md",
    "docs/internal/design/DETERMINISM_PROOF.md",       # DeterminismScopeAnalyzerTests (the stage 0 ledger)
    "docs/internal/design/INDIRECT_PREDICATES.md",
    "docs/internal/design/BISECTOR_PREDICATES.md",     # GeneratedPredicatesBisectorTests (the bound table)
    "docs/internal/design/MESHING2D_GOLDEN_FORMAT.md",
    "docs/internal/design/MESHING2D_CATALOGUE.md",
)
TOOL_DIRS = ("tools/", "benchmarks/", "docs/", "demos/")   # demos/: the browser demos (demos/G3Demos), built by the linux job
PS1_DIRS = ("benchmarks/MeshRepairBenchmark/", "benchmarks/net48-compare/", "benchmarks/BooleanComparison/", "benchmarks/SmallInputWrapBenchmark/")


def is_shared(path):
    return any(path == s or (s.endswith("/") and path.startswith(s)) for s in SHARED)


# workflows that run no library test and that no test reads: a change to them alone runs no library suite
TOOL_FILES = (".github/workflows/pages.yml",            # the Pages deploy of the browser demos (demos/G3Demos)
              ".github/workflows/remesh-quality.yml")   # the manual Thingi10K remesh benchmark (no library test)


def affects_library_tests(path):
    """True if the library test suites must run for a change to this path."""
    if path.startswith(TOOL_DIRS) and not is_shared(path):
        return False
    if path in TOOL_FILES:
        return False
    return True


# --- the path gates of steps that had no failure in 30 days (owner 2026-12-08, CI audit, docs/internal/qa/ci-and-gates.md 2.19): on a pull
# request each runs only when its area changed; a master batch, workflow_dispatch and tags run all of them (ci.yml reads the outputs
# only on a PR). A change to ci.yml or to this file runs all of them (the gates themselves changed).
GATE_FILES = (".github/workflows/ci.yml", "tools/ci_scope.py")
BENCH_PATHS = ("benchmarks/", "tools/FPTaylorPilot/")
READER_FUZZ_PATHS = ("tools/ReaderFuzzPilot/",)
MESH_FUZZ_PATHS = ("tools/MeshFuzzPilot/",)
CLIPPER2_PATHS = ("addons/geometry3Sharp.Clipper2/", "tests/geometry3Sharp.Clipper2.Tests/")
GODOT_PATHS = ("addons/geometry3Sharp.Godot/", "tests/geometry3Sharp.Godot.Tests/", "tests/GodotPackageSmokeTest/")
# the 2D mesher: the sources the acceptance gates of benchmarks/Meshing2Benchmark (`ci`) test, and that benchmark
MESHER2D_PATHS = ("benchmarks/Meshing2Benchmark/", "comp_geom/ConstrainedDelaunayMesh2.", "comp_geom/ConstrainedMesh2",
                  "comp_geom/DelaunayKernel2", "comp_geom/DelaunayMesh2.cs", "comp_geom/QualityMesh2", "comp_geom/TriangulationMesh2.cs",
                  "math/Exact", "math/AdaptivePredicates.cs")   # (the exact predicates the mesher decides with)

# the print preparation demo (demos/PrintPrep, owner 2026-12-21): the demo and the operations its chain calls
PRINTPREP_PATHS = ("demos/PrintPrep/", "addons/geometry3Sharp.Clipper2/", "mesh/Reducer", "mesh_ops/ExactMeshBoolean",
                   "mesh_ops/SolidBooleanPipeline", "mesh_ops/MeshOffset", "mesh_ops/MeshRobustRepair", "mesh_ops/MeshPostRepairCleanup",
                   "mesh_ops/MeshRepairOrientation", "mesh_ops/MeshRoundingRepair", "mesh_ops/MeshFidelityMetrics", "mesh_ops/MeshPlaneCut",
                   "mesh_ops/MeshWallThickness", "mesh_ops/MeshAutoRepair", "mesh/MeshRefinerBase")


def path_gates(paths):
    """{output: bool} of the path-gated steps for the changed paths; every gate is true when a gate file (ci.yml, this file) changed"""
    all_on = any(p in GATE_FILES for p in paths)
    return {
        "bench": all_on or any(p.startswith(BENCH_PATHS) for p in paths),
        "reader_fuzz": all_on or any(p.startswith(READER_FUZZ_PATHS) for p in paths),
        "mesh_fuzz": all_on or any(p.startswith(MESH_FUZZ_PATHS) for p in paths),
        "clipper2": all_on or any(p.startswith(CLIPPER2_PATHS) for p in paths),
        "godot": all_on or any(p.startswith(GODOT_PATHS) for p in paths),
        "mesher2d": all_on or any(p.startswith(MESHER2D_PATHS) for p in paths),
        "printprep": all_on or any(p.startswith(PRINTPREP_PATHS) for p in paths),
    }


def scope(paths):
    paths = [p.strip() for p in paths if p.strip()]
    library = any(affects_library_tests(p) for p in paths)
    return {
        "library": library,
        "g3cli": library or any(p.startswith("tools/g3cli/") for p in paths),
        "ps1": library or any(p.startswith(PS1_DIRS) for p in paths),
        # (the cross-runtime comparison, determinism.yml: only for a PR that changes what it runs)
        "determinism": any(p.startswith(DETERMINISM_PATHS) for p in paths),
        **path_gates(paths),
    }


# --- the quick stage: which net10.0 test classes a change needs (a signal; the full matrix on the final head is the gate)
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEST_DIR = "tests/geometry3Sharp.Tests/"
HARNESS = TEST_DIR + "Harness/"
# more test files than this for one change: broad (the quick stage stays near 5 minutes)
MAX_CLASSES = 30
# a changed library file also picks the tests of the library files that use its types (2026-12-23, #3467: a change to PointCloudNormals
# did not run PointCloudSurface's tests), one level deep, if at most this many library files use them; more than that is a core
# type, whose indirect users are the full run's job
MAX_LIBRARY_USERS = 10
_WORD = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
# a few fast classes over the core types, run for every library change (and alone for a broad one)
SMOKE = ("DMesh3PropertyTests", "MeshEditOpsPropertyTests", "VectorIsFiniteTests", "Frame3dQueryTests",
         "PolygonSignedAreaTests", "MeshNormalsScaleTests",
         # the repo-wide convention tests (owner 2026-12-08, CI audit item 7): they scan the whole library, so any library change can break
         # them; the full matrix found their failures only after the quick stage had passed (the EdgeKeyHash comparers, the XML
         # documentation of the public API)
         "EdgeKeyHashTests", "MeshMiteredOffsetTests_EdgeKeyHash", "XmlDocumentationTests")
# the same idea for tools/g3cli: the contract tests of the CLI result fields and of the MCP server, run by the job `quick` as a second step
# (tests/g3cli.Tests) whenever the library or tools/g3cli changed (the scope output g3cli)
G3CLI_QUICK = ("ResultFieldsCliTests", "McpTests")
# files that the tests read by path and the classes that read them
READ_BY = {
    "docs/OPERATIONS.md": ("DocExamplesTests",),
    "docs/ROBUSTNESS_SWEEP.md": ("RobustnessSweepTests",),
    "global.json": ("ToolchainPinTests",),
}
QUICK_FILTER_TAIL = "Category!=Slow&Category!=Nightly"
_CLASS = re.compile(r"^[^/\n]*?\b(?:class|struct|interface|enum|record)\s+([A-Za-z_][A-Za-z0-9_]*)", re.M)
_TEST_ATTR = re.compile(r"\[(?:Fact|Theory|Property)\b")
_NAMESPACE = re.compile(r"^\s*namespace\s", re.M)


def _read(root, path):
    try:
        with open(os.path.join(root, path), encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return None


@functools.lru_cache(maxsize=None)
def declared_types(text):
    """the type names a C# file declares (not in a `//` comment line). Kept: a batch asks for each file up to 100 times (3 min of the Windows job); callers must not change the list"""
    return sorted({m.group(1) for m in _CLASS.finditer(text or "")})


@functools.lru_cache(maxsize=None)
def _all_words(text):
    return frozenset(re.findall(r"\w+", text))


def _names_one_of(types, text):
    """does the text have one of the names as a whole word?"""
    return not _all_words(text).isdisjoint(types)


def test_files(root):
    """repository-relative paths of the .cs files of the test project, without the harness"""
    out = []
    base = os.path.join(root, TEST_DIR)
    for d, _, files in os.walk(base):
        for f in files:
            if f.endswith(".cs"):
                rel = os.path.relpath(os.path.join(d, f), root).replace(os.sep, "/")
                if not rel.startswith(HARNESS) and "/bin/" not in rel and "/obj/" not in rel:
                    out.append(rel)
    return sorted(out)


@functools.lru_cache(maxsize=None)
def test_classes_of(text):
    """the test classes a test file declares (names with `Test` in them), [] for a file without tests"""
    if not text or not _TEST_ATTR.search(text):
        return []
    return [t for t in declared_types(text) if "Test" in t]


def quick_tests(paths, root=ROOT, files=None, narrow=False):
    """{"classes": sorted test class names, "broad": bool, "notes": [why]} for the changed paths"""
    paths = [p.strip() for p in paths if p.strip()]
    files = test_files(root) if files is None else files
    texts = {}

    def text(f):
        if f not in texts:
            texts[f] = _read(root, f) or ""
        return texts[f]

    classes, notes, broad, library = set(), [], False, False
    indirect, words = set(), {}
    for p in paths:
        if not affects_library_tests(p) and p not in READ_BY:
            continue
        if p in READ_BY:
            classes |= set(READ_BY[p])
            library = True
            continue
        if p.startswith(HARNESS):
            broad = library = True
            notes.append(f"`{p}`: test harness")
            continue
        if p.startswith(TEST_DIR):
            library = True
            if not p.endswith(".cs"):
                broad = True
                notes.append(f"`{p}`: test project file")
                continue
            found = test_classes_of(text(p))
            if found:
                classes |= set(found)
            elif os.path.exists(os.path.join(root, p)):
                # a helper of the tests (no [Fact] in it): the tests that use its types
                broad |= _users(p, text, files, classes, notes)
            continue
        if p.startswith("tests/"):
            notes.append(f"`{p}`: another test project, full run only")
            continue
        if p.startswith("docs/examples/"):
            classes.add("DocExamplesTests")
            library = True
            continue
        if p.startswith("addons/"):
            notes.append(f"`{p}`: add-on, its tests run in the full run only")
            continue
        library = True
        if not p.endswith(".cs"):
            broad = True
            notes.append(f"`{p}`: build settings or data")
            continue
        if not os.path.exists(os.path.join(root, p)):
            # (a deleted file: the build is the check)
            notes.append(f"`{p}`: deleted, the build checks it")
            continue
        wide = _users(p, text, files, classes, notes)
        broad |= wide
        if wide and narrow:
            # (owner 2026-12-27: a type that very many test files use has library users all over; a comment in such a file
            # selected 187 classes. Only for the job `quick`: the full stage's selections keep them)
            notes.append(f"`{p}`: widely used, the tests of the library files that use it are left to the full stage")
        else:
            _indirect_users(p, root, text, files, words, indirect, notes)
    if library:
        classes |= set(SMOKE)
    # classes in files without a namespace have the FullyQualifiedName `C.M` (no leading dot): quick_filter matches them by `C.`
    indirect -= classes
    classes |= indirect
    in_global = {c for f in files if not _NAMESPACE.search(text(f)) for c in test_classes_of(text(f))} & classes if classes else set()
    return {"classes": sorted(classes), "broad": broad, "notes": notes, "global": sorted(in_global), "indirect": sorted(indirect)}


def library_files(root):
    """repository-relative paths of the .cs files of the library"""
    out = []
    for d, dirs, names in os.walk(root):
        rel = os.path.relpath(d, root).replace(os.sep, "/")
        prefix = "" if rel == "." else rel + "/"
        dirs[:] = [x for x in dirs if x not in ("bin", "obj") and not x.startswith(".")
                   and not (prefix == "" and x + "/" in TOOL_DIRS + ("tests/", "addons/"))]
        out += [prefix + n for n in names if n.endswith(".cs")]
    return sorted(out)


def _own_types(path, text):
    """the file's own types: those whose names the file name starts with or that start with it (MeshRoundingRepairIncremental.cs:
    partial class MeshRoundingRepair), else every type it declares; nested helpers (Before, Ghost, ...) would match far too much"""
    stem = os.path.basename(path)[:-len(".cs")].split(".")[0]
    declared = [t for t in declared_types(text(path)) if len(t) > 3]
    return [t for t in declared if stem.startswith(t) or t.startswith(stem)] or declared


def _indirect_users(path, root, text, files, words, indirect, notes):
    """adds to `indirect` the own tests of the library files that use a type of `path`: the test classes named after their types,
    or, where there is none, those of the test files that name them (at most MAX_CLASSES files)"""
    types = set(_own_types(path, text))
    if not types:
        return
    if not words:
        for f in library_files(root):
            # (a type named in a comment only is not a use)
            words[f] = set(_WORD.findall(re.sub(r"//.*", "", text(f))))
    users = [f for f, w in words.items() if f != path and not types.isdisjoint(w) and types.isdisjoint(_own_types(f, text))]
    if len(users) > MAX_LIBRARY_USERS:
        notes.append(f"`{path}`: {len(users)} library files use its types; the tests of those are left to the full run")
        return
    for user in users:
        own = _own_types(user, text)
        if not own:
            continue
        named = {c for f in files for c in test_classes_of(text(f)) if c.startswith(tuple(own))}
        if not named:
            naming = [f for f in files if _names_one_of(own, text(f))]
            if len(naming) <= MAX_CLASSES:
                named = {c for f in naming for c in test_classes_of(text(f))}
        indirect.update(named)


def _short_names(types):
    """the type names without their prefix Mesh, from 8 letters on: the tests of MeshRobustRepair are also named RobustRepair...Tests
    (#3968). A shorter rest (Editor, Queries) would match the classes of other types"""
    return tuple(t[len("Mesh"):] for t in types if t.startswith("Mesh") and len(t) >= len("Mesh") + 8)


def _users(path, text, files, classes, notes):
    """adds the test classes of the files that name a type `path` declares; True if they are too many (broad): then only the
    classes whose names start with such a type (or with its name without Mesh) are added"""
    types = _own_types(path, text)
    if not types:
        notes.append(f"`{path}`: declares no type")
        return False
    users = [f for f in files if f != path and _names_one_of(types, text(f))]
    if len(users) > MAX_CLASSES:
        starts = tuple(types) + _short_names(types)
        named = {c for f in users for c in test_classes_of(text(f)) if c.startswith(starts)}
        classes |= named
        notes.append(f"`{path}`: {len(users)} test files use {', '.join(types[:5])}{' ...' if len(types) > 5 else ''}; only the directly named classes")
        return True
    for f in users:
        classes |= set(test_classes_of(text(f)))
    return False


def _class_terms(classes, in_global=()):
    terms = []
    for c in sorted(classes):
        terms += [f"FullyQualifiedName~{c}."] if c in in_global else [f"FullyQualifiedName~.{c}.", f"FullyQualifiedName~+{c}."]
    return terms


def quick_filter(classes, in_global=()):
    """the dotnet test filter for the classes: `.C.` matches the class C in any namespace (not C2 or XC), `+C.` a nested class C,
    and `C.` a class of the global namespace (FullyQualifiedName `C.M`; it may match more, never less); '' for none"""
    if not classes:
        return ""
    return "(" + "|".join(_class_terms(classes, in_global)) + ")&" + QUICK_FILTER_TAIL


# --- the Windows net10.0 leg of the full stage (job windows-net10 of ci.yml, owner 2026-11-27, #1713): the quick selection of the
# changed areas plus a fixed set whose results depend on the platform libm if a call slips back in (the quad pipeline, whose
# extraction a 1-ulp change can decide, and the correctly rounded CoreMath itself). Class-name prefixes: `.P` matches every class
# whose name starts with P in any namespace.
PLATFORM_PREFIXES = ("Quad", "CrossField", "PureQuad", "QuadFixtureInput", "CoreMath")
# (PositionField and IntegrableFrames have no test class of their own: their tests are in the Quad* classes and PureQuadTests)


# the Windows command line holds at most 32,767 characters; a filter of the Windows legs stays at or below this many characters
MAX_WINDOWS_FILTER_CHARS = 30000

# A selection runs in as many legs of the job windows-net10 (and of the net48 job) as it needs: at most LEG_SECONDS of expected test time
# per leg and a filter that fits on a command line (owner 2026-12-28: a selection is never cut down to fit; before, a long one fell back to
# a smoke set and stayed green, and one of 147 classes ran past the job's 30 minutes). The expected time of a class is its measured
# time on Windows .NET 10 without the Slow tests (tools/windows_times.json, written by tools/windows_times.py); net48 takes about twice
# as long, and its job has twice the time limit, so both jobs split the same way.
LEG_SECONDS = 3000
UNKNOWN_CLASS_SECONDS = 5
# a class counts at least this long: with times of 0 every such class went to the same leg, and no number of legs held them
LEAST_CLASS_SECONDS = 0.5


@functools.lru_cache(maxsize=None)
def class_seconds():
    with open(os.path.join(ROOT, "tools", "windows_times.json"), encoding="utf-8") as f:
        return json.load(f)


def leg_terms(fixed_prefixes, classes, in_global, tail, balance=None, first_extra=0):
    """the class-term lists of the legs: together the fixed platform set and every class of `classes`, each once. The first leg holds
    the fixed set. Classes are packed by expected time, the longest first into the lightest leg; more legs until every leg is at most
    LEG_SECONDS (unless one class alone is longer) and its filter fits on a Windows command line."""
    times = class_seconds()
    fixed = [f"FullyQualifiedName~.{p}" for p in fixed_prefixes]
    in_fixed = lambda c: any(c.startswith(p) for p in fixed_prefixes)
    fixed_seconds = sum(v for c, v in times.items() if in_fixed(c))
    rest = sorted((c for c in set(classes) if not in_fixed(c)), key=lambda c: (-times.get(c, UNKNOWN_CLASS_SECONDS), c))
    seconds = {c: max(times.get(c, UNKNOWN_CLASS_SECONDS), LEAST_CLASS_SECONDS) for c in rest}
    length = lambda terms: len("(" + "|".join(terms) + ")&" + tail)
    count = max(1, -int(-(fixed_seconds + sum(seconds.values())) // LEG_SECONDS))
    while True:
        bins = [[] for _ in range(count)]
        load = [fixed_seconds] + [0.0] * (count - 1)
        for c in rest:
            i = load.index(min(load))
            bins[i].append(c)
            load[i] += seconds[c]
        if balance and count > 1:
            # as many legs, filled by the times of `balance` instead; the first leg also has steps that are not these tests
            bins = [[] for _ in range(count)]
            weight = {c: max(balance.get(c, seconds[c]), LEAST_CLASS_SECONDS) for c in rest}
            heavy = [sum(v for c, v in balance.items() if in_fixed(c)) + first_extra] + [0.0] * (count - 1)
            for c in sorted(rest, key=lambda c: (-weight[c], c)):
                i = heavy.index(min(heavy))
                bins[i].append(c)
                heavy[i] += weight[c]
            load = [fixed_seconds] + [0.0] * (count - 1)
            for i, b in enumerate(bins):
                load[i] += sum(seconds[c] for c in b)
        # (a selected class of the fixed set keeps its own term, in the first leg: `.P` does not match a class without a namespace)
        legs = [_class_terms(b, in_global) for b in bins]
        legs[0] = fixed + _class_terms([c for c in set(classes) if in_fixed(c)], in_global) + legs[0]
        over_time = any(load[i] > LEG_SECONDS and len(bins[i]) > 1 for i in range(count))
        if not over_time and all(length(t) <= MAX_WINDOWS_FILTER_CHARS for t in legs):
            return [t for t in legs if t]
        if count > len(rest):
            raise ValueError("the selection does not fit into Windows test filters, however many legs")
        count += 1


def _leg_filter(legs, leg, tail):
    """the filter of leg `k/n` of `legs`, or of `all` when there is only one; anything else fails: a selection that does not fit
    must not run in part"""
    if leg == "all" and len(legs) == 1:
        terms = legs[0]
    elif leg in [f"{k}/{len(legs)}" for k in range(1, len(legs) + 1)]:
        terms = legs[int(leg.split("/")[0]) - 1]
    else:
        raise ValueError(f"leg {leg!r}, but the selection needs {len(legs)} leg(s) (all for one, else k/{len(legs)})")
    return "(" + "|".join(terms) + ")&" + tail


def platform_legs(classes=(), in_global=()):
    return leg_terms(PLATFORM_PREFIXES, classes, in_global, QUICK_FILTER_TAIL)


def platform_filter(classes=(), in_global=(), leg="all"):
    """the filter of the Windows net10.0 leg: the fixed platform-sensitive set, plus the classes of the quick selection; never empty.
    With leg `k/n` the k-th of the n parts of it (see windows_legs)"""
    return _leg_filter(platform_legs(classes, in_global), leg, QUICK_FILTER_TAIL)


def windows_legs(classes=(), in_global=()):
    """the matrix of the job windows-net10 for a selection of `classes`"""
    n = len(platform_legs(classes, in_global))
    if n == 1:
        return [{"name": "windows-net10", "leg": "all"}]
    return [{"name": "windows-net10" if k == 1 else f"windows-net10-{chr(ord('a') + k - 1)}", "leg": f"{k}/{n}"} for k in range(1, n + 1)]


# --- the net48 job `netstandard` of ci.yml on a pull request and a batched master run (owner 2026-12-03, 30-day cost audit;
# docs/internal/qa/ci-and-gates.md 2.16): the net48 build of the test project (the missing APIs of .NET Framework), the classes of the
# --quick selection (the PR's own and affected tests, where the audit's real catches were) and the fixed set
# NET48_PLATFORM_PREFIXES. The full net48 suite runs daily, split by measured time (tools/net48_split.py).
# The fixed platform set of the PR run: class-name prefixes (`.P` matches every class whose name starts with P, and so also test
# methods named P*, eg the `Determinism_*` methods of other classes). Chosen from what
# differs between .NET Framework and .NET and from what net48 caught on PRs (the audit: formatting, missing APIs, libm; the
# missing APIs are the build's): number formatting and parsing under a culture (the writers, the readers' doubles, #1803), the
# platform libm and the correctly rounded CoreMath that replaces it, the integer casts and bit patterns that must be the same on
# every runtime (#804, the portable branches of the exact kernel), and the determinism tests (the parallel race #882 was a
# net48-only catch). The analyzer tests (ExactCodeAnalyzerTests, LongKeyHashAnalyzerTests, DeterminismScopeAnalyzerTests, DeterminismStage1ObligationTests)
# are net10.0 only (Roslyn, the test csproj): the net10.0 jobs run them. Every prefix must name an existing class (test_ci_scope.py).
NET48_PLATFORM_PREFIXES = (
    # formatting, locale, parsing
    "LocaleIndependence", "WriterCulture", "WriterFixedFormat", "WriterNonFinite", "SimpleQuadMeshObjCulture", "TextWriterRoundTrip",
    "STLReaderDouble",
    # libm and CoreMath
    "CoreMath", "QuadPipelineCoreMath", "TerrainSlopePlatformLibm", "SolidAnglePlatformIndependence",
    "ExactMeshBooleanTestsAntipodalLibmPerturbation",
    # casts, bit patterns, BitConverter and the portable branches
    "SaturatingCast", "ExactPoint3ShardBits", "KernelPortableBranch",
    # determinism across runs and runtimes (DeterminismTests, DeterminismStage1Tests, ...)
    "Determinism", "ParallelOrderDeterminism", "ExactBooleanDeterminism",
)
NET48_FILTER_TAIL = "Category!=Nightly"


# the steps of the first net48 leg that are not tests of the library (net48 builds, Clipper2, benchmark smoke runs: about 5 minutes
# on the 4 cores of windows-latest), as summed test seconds
NET48_FIRST_LEG_SECONDS = 1100


@functools.lru_cache(maxsize=None)
def net48_seconds():
    with open(os.path.join(ROOT, "tools", "net48_times.json"), encoding="utf-8") as f:
        return json.load(f)


def net48_filter_legs(classes=(), in_global=()):
    # (owner 2026-12-28) net48 times, not Windows .NET 10 times, decide which leg runs a class: repair classes take about three
    # times as long on net48, which gave legs of 49 and 23 minutes
    return leg_terms(NET48_PLATFORM_PREFIXES, classes, in_global, NET48_FILTER_TAIL, net48_seconds(), NET48_FIRST_LEG_SECONDS)


def net48_filter(shard, classes=(), in_global=(), half="all"):
    """the dotnet test filter of the leg `pr` of the net48 job: the platform set plus the classes of the quick selection; without
    Nightly (ci.yml adds Category!=Slow outside the full tier). With half `k/n` the k-th of the n parts of it (see net48_legs)"""
    if shard != "pr":
        raise ValueError(f"unknown net48 leg {shard!r} (pr; the full suite is split by tools/net48_split.py)")
    return _leg_filter(net48_filter_legs(classes, in_global), half, NET48_FILTER_TAIL)


def net48_legs(classes=(), in_global=()):
    """the matrix of the job netstandard on a pull request for a selection of `classes`; `first` runs the steps that are not
    shard tests (Clipper2, the benchmark smoke runs, the net48 builds)"""
    n = len(net48_filter_legs(classes, in_global))
    if n == 1:
        return [{"name": "netstandard", "shard": "pr", "half": "all", "first": True}]
    return [{"name": "netstandard" if k == 1 else f"netstandard-{k}", "shard": "pr", "half": f"{k}/{n}", "first": k == 1}
            for k in range(1, n + 1)]


# --- the job `linux` of ci.yml (owner 2026-12-07): the net10.0 run of tests/geometry3Sharp.Tests in three shards with complementary
# filters (every test exactly once), to cut the wall time of the full matrix, of which the job was the critical path (35 min median,
# 46 min p90; the test step ~20 min on 4 cores with 4304 s of summed test time, so it was already fully parallel and only more jobs
# cut it). Shard a is the substrings of LINUX_SHARD_A, shard b those of LINUX_SHARD_B (minus a class that also matches a), shard c
# everything else. The substrings are
# matched against the FullyQualifiedName (dotnet test compares ignoring case); prefer whole families. test_ci_scope.py checks that the three are
# disjoint and complete and that every substring matches a class. Balance (2026-12-07, summed net10.0 durations of a local full run
# without Nightly on 4 cores, 30,204 tests, 6022 s; the CI runner is faster, 4304 s summed in run 47918336549, the shares are what
# counts): a 1996 s (33.1 %), b 2031 s (33.7 %), c 1995 s (33.1 %), each within 1 % of a third. The substrings are whole families
# (Terrain, Tet, ... also match the other classes and methods that contain them). The job time-rule prints the sums per shard and
# per class from the CI trx (trx_durations.py --by-class): rebalance from there when a shard drifts above ~10 % of a third.
# Rebalance 2026-12-07 (first sharded full run 47934495615, summed trx a 2784 s, b 2107 s, c 2497 s; a runner does about 3.5 s of
# summed test time per wall second): the benchmark steps (about 6.5 min) moved to leg b, so the legs are balanced on
# test wall + fixed steps, not on test time alone. Estimated sums now a 2307 s, b 1878 s, c 3201 s (the per-test durations of
# the unsharded run 7526, scaled per old shard to the sums above), about 16.2 / 16.3 / 16.3 min per leg.
LINUX_SHARD_A = (
    "Terrain", "Tet", "Quality", "Triangle", "Lignite", "Alpha"
)
# Rebalance 2026-12-14 (the CI time analysis): the benchmark and tool steps (5.7 min) left leg b for the job `linux-tools`, so leg b had room; the
# Quad families (about 550 s of summed test time, the second heaviest group of leg c) moved from c to b: legs a / b / c were 12.1 / 14.5 / 14.4 min
# (median wall of the legs, 12-08 to 12-14), estimated about 12.1 / 11.7 / 12.3 min. Re-measure from the trx (trx_durations.py --by-class).
# Rebalance 2026-12-22 (owner OK): leg c's test step was 21.7 min against 9.9 (a) and 12.5 (b), medians of 19 full-ci runs, so the other two
# waited for it. Lignite moved from c to a; MeshMitered, MeshRobust, Remesher and Reducer to b. Estimated 11.6 / 16.4 / 16.5 min (per-test means of
# five full runs; leg a has about 5 min more of fixed steps than b and c, so the three jobs end together).
LINUX_SHARD_B = (
    "Meshing2", "Rounding", "Volume", "Boolean", "Quad", "MeshMitered", "Remesher", "Reducer"
)
# Rebalance 2026-12-28 (master run 52237409626, summed trx a 85, b 179, c 81 min): Alpha moved from b to a, the MeshRobust families
# from b to c; estimated job times 32.0 / 32.6 / 33.3 min on that runner. The net11 legs keep their classes (NET11_SHARD_A below).
LINUX_FILTER_TAIL = "Category!=Nightly"


def linux_filter(shard):
    """the dotnet test filter of a leg of the job linux: shard `a`, `b` or `c` (complementary, the full suite); without Nightly
    (ci.yml adds Category!=Slow outside the full tier)"""
    if shard == "a":
        terms = "(" + "|".join(f"FullyQualifiedName~{s}" for s in LINUX_SHARD_A) + ")"
    elif shard == "b":
        # (a class that matches a substring of both lists belongs to a: b is its list minus a's)
        terms = ("(" + "|".join(f"FullyQualifiedName~{s}" for s in LINUX_SHARD_B) + ")&("
                 + "&".join(f"FullyQualifiedName!~{s}" for s in LINUX_SHARD_A) + ")")
    elif shard == "c":
        terms = "(" + "&".join(f"FullyQualifiedName!~{s}" for s in LINUX_SHARD_A + LINUX_SHARD_B) + ")"
    else:
        raise ValueError(f"unknown linux shard {shard!r} (a, b or c)")
    return terms + "&" + LINUX_FILTER_TAIL


# --- the job `net11` of ci.yml (the suite on .NET 11, #2261), in two legs with complementary filters since 2026-12-27 (owner OK): the
# one job no longer fitted into its 75 minutes. Leg a is the substrings of NET11_SHARD_A (the linux shard b and the Exact families),
# leg b everything else: 7142 s and 7031 s of summed test time (local full run of 2026-12-27 on .NET 11, 47,874 tests).
NET11_SHARD_A = ("Meshing2", "Alpha", "Rounding", "Volume", "Boolean", "Quad", "MeshMitered", "MeshRobust", "Remesher", "Reducer", "Exact")


def net11_filter(shard):
    """the dotnet test filter of a leg of the job net11: `a` or `b` (complementary, the full suite without Nightly)"""
    if shard == "a":
        terms = "(" + "|".join(f"FullyQualifiedName~{s}" for s in NET11_SHARD_A) + ")"
    elif shard == "b":
        terms = "(" + "&".join(f"FullyQualifiedName!~{s}" for s in NET11_SHARD_A) + ")"
    else:
        raise ValueError(f"unknown net11 shard {shard!r} (a or b)")
    return terms + "&" + LINUX_FILTER_TAIL


def g3cli_quick_filter():
    """the dotnet test filter of the g3cli step of the job quick: the contract classes G3CLI_QUICK (not Slow, not Nightly)"""
    return "(" + "|".join(f"FullyQualifiedName~.{c}." for c in G3CLI_QUICK) + ")&" + QUICK_FILTER_TAIL


def quick_summary(result):
    lines = ["### Quick stage: net10.0 tests of the changed areas", ""]
    if result["broad"]:
        lines.append("**Broad change: smoke set only** (plus the directly named classes). The full matrix (label `full-ci`) is the gate.")
        lines.append("")
    if result["classes"]:
        lines.append(f"{len(result['classes'])} classes, without Slow and Nightly: " + ", ".join(f"`{c}`" for c in result["classes"]))
    else:
        lines.append("No library test to run (build only).")
    for n in result["notes"]:
        lines.append(f"- {n}")
    return "\n".join(lines) + "\n"


# Markdown that ci.yml does run for (its pull_request paths, kept equal by test_ci_scope.py): the Markdown files of SHARED (the
# tests read them: DocExamplesTests, RobustnessSweepTests, the generator and golden-format tests, the determinism ledger) and the
# operation guides (the tier rule reads docs/OPERATIONS.md and docs/guides). (Matched case-sensitively, like GitHub's filter.)
CI_MARKDOWN = tuple(s for s in SHARED if s.endswith(".md")) + ("docs/guides/**",)


def is_ci_markdown(path):
    return any(path == m or (m.endswith("/**") and path.startswith(m[:-2])) for m in CI_MARKDOWN)


def docs_only(paths):
    """True if ci.yml does not run for these changes at all (only Markdown outside CI_MARKDOWN): docs.yml then posts the
    merge gate `full-ci` itself (owner 2026-11-23), as no full matrix will ever run on such a PR"""
    paths = [p.strip() for p in paths if p.strip()]
    return bool(paths) and all(p.endswith(".md") and not is_ci_markdown(p) for p in paths)


# The PR part of determinism.yml (a job of ci.yml's full stage): its former trigger paths
DETERMINISM_PATHS = ("tools/DeterminismHarness/", "tools/DeterminismReach/", "docs/examples/", "benchmarks/CoreMathBenchmark/",
                     ".github/workflows/determinism.yml")


# --- the net48 builds of the quick stage (owner 2026-12-06): the net48-capable projects that a PR changes are built for net48 too.
# A project is net48-capable when a TargetFrameworks element of its csproj lists net48 and its condition can be switched on on Linux: a property
# set to true ('$(BenchNet48)' == 'true', '$(TestNet48)' == 'true', alone or in an Or with a Windows test) or no condition at all; a condition that is
# only Windows ($([MSBuild]::IsOSPlatform('Windows')), '$(OS)' == 'Windows_NT') is not (quick runs on Linux). Nothing is listed by hand.

# built for net48 by the job `netstandard` (the build of the test project is the library's net48 check): not repeated in quick
NET48_COVERED = ("tests/geometry3Sharp.Tests/", "tests/geometry3Sharp.Clipper2.Tests/")
BUILD_EXTS = (".cs", ".csproj", ".props", ".targets")                 # a changed README, script or data file builds nothing
GLOBAL_BUILD_FILES = ("Directory.Build.props", "Directory.Build.targets", "Directory.Packages.props", "global.json", "nuget.config")   # at the root: every project
LIBRARY_PROJECT = "geometry3Sharp_netstandard.csproj"                 # built by quick for netstandard2.0 already (a library change adds nothing)


def csproj_files(root=ROOT):
    out = []
    for d, dirs, files in os.walk(root):
        dirs[:] = [x for x in dirs if x not in (".git", "bin", "obj", "node_modules")]
        out += [os.path.relpath(os.path.join(d, f), root).replace(os.sep, "/") for f in files if f.endswith(".csproj")]
    return sorted(out)


def _net48_switch(condition):
    """(capable on Linux, the -p: properties) from the Condition of a TargetFrameworks element that lists net48"""
    if not condition or not condition.strip():
        return True, []
    props = re.findall(r"'\$\((\w+)\)'\s*==\s*'true'", condition)
    if not props:
        return False, []                                         # only a Windows condition
    return True, ["-p:%s=true" % p for p in (props if re.search(r"\bAnd\b", condition) else props[:1])]


def _rel(root, base_dir, include):
    """a path of an Include / Project attribute, relative to the root, '/' separators; $(MSBuildThisFileDirectory) is the project's directory"""
    inc = include.replace("$(MSBuildThisFileDirectory)", "").replace("\\", "/")
    return os.path.normpath(os.path.join(base_dir, inc)).replace(os.sep, "/")


def net48_projects(root=ROOT):
    """the net48-capable projects: [{'project': csproj path, 'props': [...], 'dir': its directory, 'files': glob patterns of its linked sources,
    'dirs': directories of the projects it references, 'imports': files it imports}], read from the csproj files"""
    found = []
    for rel in csproj_files(root):
        if rel == LIBRARY_PROJECT or rel.startswith(NET48_COVERED):
            continue
        try:
            tree = ET.parse(os.path.join(root, rel))
        except ET.ParseError:
            continue
        base = os.path.dirname(rel)
        props = None
        for el in tree.iter():
            if el.tag in ("TargetFrameworks", "TargetFramework") and el.text and "net48" in el.text:
                ok, p = _net48_switch(el.get("Condition"))
                if ok:
                    props = p
                    break
        if props is None:
            continue
        item = {"project": rel, "props": props, "dir": base, "files": [], "dirs": [], "imports": []}
        for el in tree.iter():
            inc = el.get("Include")
            if el.tag == "Compile" and inc:
                item["files"].append(_rel(root, base, inc))
            elif el.tag == "ProjectReference" and inc:
                target = _rel(root, base, inc)
                if target != LIBRARY_PROJECT:
                    item["dirs"].append(os.path.dirname(target))
            elif el.tag == "Import" and el.get("Project"):
                item["imports"].append(_rel(root, base, el.get("Project")))
        found.append(item)
    return found


def net48_builds(paths, root=ROOT, projects=None):
    """the net48 builds a change needs: [(csproj, [properties])] of the net48-capable projects that a changed path touches (a source or project file
    under the project's directory, a source it links, a project it references, a file it imports and the sources next to that file, or a root build file)"""
    projects = net48_projects(root) if projects is None else projects
    out = []
    for item in projects:
        for path in (p.strip() for p in paths):
            if not path:
                continue
            if path in GLOBAL_BUILD_FILES:
                hit = True
            elif not path.endswith(BUILD_EXTS):
                continue
            else:
                hit = (path.startswith(item["dir"] + "/") or any(fnmatch.fnmatch(path, f.replace("**", "*")) or path == f for f in item["files"])
                       or any(path.startswith(d + "/") for d in item["dirs"])
                       or any(path == i or (path.endswith(".cs") and os.path.dirname(path) == os.path.dirname(i)) for i in item["imports"]))
            if hit:
                out.append((item["project"], item["props"]))
                break
    return out


def net48_summary(builds):
    if not builds:
        return ""
    return ("### Quick: net48 builds of the changed net48-capable projects\n\n"
            + "".join("- `%s` `-f net48 %s`\n" % (p, " ".join(props)) for p, props in builds))


def main(argv):
    # Line ends "\n" on every platform: on Windows, Python writes a text-mode stdout with "\r\n", and the workflow steps read it
    # with bash (`read -r project props`, `sed`), which keep the "\r". `-p:BenchNet48=true` then arrived as "true\r", the csproj
    # condition `'$(BenchNet48)' == 'true'` was false, restore left net48 out, and `-f net48` failed with NETSDK1005 (#2341, #2346).
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(newline="\n")
    if "--net48-builds" in argv:
        builds = net48_builds(sys.stdin.read().split("\n"))
        for project, props in builds:
            print(project + "|" + " ".join(props))
        if "--summary" in argv and builds:
            with open(argv[argv.index("--summary") + 1], "a", encoding="utf-8") as f:
                f.write(net48_summary(builds))
        return 0
    if "--docs-only" in argv:
        print("docs_only=" + ("true" if docs_only(sys.stdin.read().split("\n")) else "false"))
        return 0
    if "--platform" in argv:
        # (a run that is not a PR has no changed list: stdin is empty, and the fixed set runs alone)
        result = quick_tests(sys.stdin.read().split("\n"))
        leg = argv[argv.index("--leg") + 1] if "--leg" in argv else "all"
        print("filter=" + platform_filter(result["classes"], result["global"], leg))
        if "--summary" in argv:
            with open(argv[argv.index("--summary") + 1], "a", encoding="utf-8") as f:
                f.write("### Windows net10.0: the platform-sensitive set (" + ", ".join(f"`{p}*`" for p in PLATFORM_PREFIXES) + ") and the changed areas\n\n"
                        + quick_summary(result).split("\n", 2)[2])
        return 0
    if "--windows-legs" in argv:
        result = quick_tests(sys.stdin.read().split("\n"))
        print("windows_legs=" + json.dumps(windows_legs(result["classes"], result["global"]), separators=(",", ":")))
        return 0
    if "--net48-legs" in argv:
        result = quick_tests(sys.stdin.read().split("\n"))
        print("net48_legs=" + json.dumps(net48_legs(result["classes"], result["global"]), separators=(",", ":")))
        return 0
    if "--net48" in argv:
        shard = argv[argv.index("--net48") + 1]
        if shard != "pr":
            net48_filter(shard)     # raises
        result = quick_tests(sys.stdin.read().split("\n"))
        half = argv[argv.index("--half") + 1] if "--half" in argv else "all"
        print("filter=" + net48_filter(shard, result["classes"], result["global"], half))
        if "--summary" in argv:
            with open(argv[argv.index("--summary") + 1], "a", encoding="utf-8") as f:
                f.write("### net48: the build, the platform set (" + ", ".join(f"`{p}*`" for p in NET48_PLATFORM_PREFIXES)
                        + ") and the changed areas; the full net48 suite runs daily\n\n" + quick_summary(result).split("\n", 2)[2])
        return 0
    if "--linux" in argv:
        shard = argv[argv.index("--linux") + 1]
        print("filter=" + linux_filter(shard))
        if "--summary" in argv:
            with open(argv[argv.index("--summary") + 1], "a", encoding="utf-8") as f:
                f.write(f"### linux: shard {shard} of the full net10.0 suite\n")
        return 0
    if "--net11" in argv:
        print("filter=" + net11_filter(argv[argv.index("--net11") + 1]))
        return 0
    if "--quick-g3cli" in argv:
        print("filter=" + g3cli_quick_filter())
        return 0
    if "--quick" in argv:
        result = quick_tests(sys.stdin.read().split("\n"), narrow=True)
        print("filter=" + quick_filter(result["classes"], result["global"]))
        print("broad=" + ("true" if result["broad"] else "false"))
        # (on standard error too: a script that reads only `filter=` would take a selection that leaves tests out for a complete one)
        for note in result["notes"]:
            print("note: " + note, file=sys.stderr)
        if "--summary" in argv:
            with open(argv[argv.index("--summary") + 1], "a", encoding="utf-8") as f:
                f.write(quick_summary(result))
        return 0
    if "--all" in argv or not paths_available():
        # (determinism.yml is not part of master CI: it has its own dispatch)
        result = {"library": True, "g3cli": True, "ps1": True, "determinism": False, **{k: True for k in path_gates([])}}
    else:
        result = scope(sys.stdin.read().split("\n"))
    for k, v in result.items():
        print(f"{k}={'true' if v else 'false'}")
    return 0


def paths_available():
    return not sys.stdin.isatty()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

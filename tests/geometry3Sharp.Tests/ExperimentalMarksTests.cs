// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ExperimentalMarksTests
    {
        static readonly Dictionary<Type, string> ExpectedMarkedTypes = new Dictionary<Type, string>
        {
            // G3EXP001: point clouds
            { typeof(PointCloudSurface), "G3EXP001" },
            { typeof(PointCloudNormals), "G3EXP001" },

            // G3EXP002: hex meshing
            { typeof(VolumetricMeshUntangler), "G3EXP002" },
            { typeof(VolumetricUntangleResult), "G3EXP002" },
            { typeof(VolumetricUntangleStatus), "G3EXP002" },
            { typeof(HexMeshQuality), "G3EXP002" },
            { typeof(HexQualityStatistics), "G3EXP002" },

            // G3EXP003: skin weights
            { typeof(MeshSkinWeights), "G3EXP003" },

            // G3EXP004: quad remeshing (plus exclusive option/result enums and helper stages)
            { typeof(QuadRemesher), "G3EXP004" },
            { typeof(QuadRemeshStatus), "G3EXP004" },
            { typeof(QuadResultCheckMode), "G3EXP004" },
            { typeof(SizeAdaptationMode), "G3EXP004" },
            { typeof(PureQuadStatus), "G3EXP004" },
            { typeof(PositionField), "G3EXP004" },
            { typeof(PositionFieldStatus), "G3EXP004" },
            { typeof(IntegrableFrames), "G3EXP004" },
            { typeof(IntegrableFramesStatus), "G3EXP004" },

            // G3EXP005: mitered offset (nested OffsetModes and OffsetStatus inherit the mark)
            { typeof(MeshMiteredOffset), "G3EXP005" },

            // G3EXP006: terrain tile exports
            { typeof(TerrainTileNormals), "G3EXP006" },
            { typeof(TerrainTile3DTilesWriter), "G3EXP006" },
            { typeof(TerrainTile3DTilesResult), "G3EXP006" },

            // G3EXP007: PBR texture baking input types (#4634)
#pragma warning disable G3EXP007
            { typeof(TextureWrapMode), "G3EXP007" },
            { typeof(BakeTexture), "G3EXP007" },
            { typeof(BakeMaterial), "G3EXP007" },
#pragma warning restore G3EXP007
        };

        static string GetExperimentalDiagnosticId(MemberInfo member)
        {
            foreach (CustomAttributeData cad in member.GetCustomAttributesData()) {
                if (cad.AttributeType.FullName == "System.Diagnostics.CodeAnalysis.ExperimentalAttribute"
                    && cad.ConstructorArguments.Count == 1
                    && cad.ConstructorArguments[0].Value is string id) {
                    return id;
                }
            }
            return null;
        }

        [Fact]
        public void MarkedTypes_HaveExpectedExperimentalIds_AndNoUnexpectedTypesMarked()
        {
            Assembly asm = typeof(DMesh3).Assembly;
            var actual = new Dictionary<Type, string>();
            foreach (Type t in asm.GetExportedTypes()) {
                string id = GetExperimentalDiagnosticId(t);
                if (id != null)
                    actual[t] = id;
            }

            foreach (var kv in ExpectedMarkedTypes) {
                Assert.True(actual.TryGetValue(kv.Key, out string foundId),
                    $"Expected [Experimental(\"{kv.Value}\")] on {kv.Key.FullName}");
                Assert.Equal(kv.Value, foundId);
            }

            foreach (var kv in actual) {
                Assert.True(ExpectedMarkedTypes.ContainsKey(kv.Key),
                    $"Unexpected [Experimental(\"{kv.Value}\")] on {kv.Key.FullName}");
            }
        }

        [Fact]
        public void UnmarkedTypesAndSingleMembers_AreNotMarkedExperimental()
        {
            Type[] mustNotBeMarked = new[]
            {
                // Removed from previous draft: doc-only experimental labels.
                typeof(Cylinder3Generator),
                // Unmarked since they have a real-data rate (#4834).
                typeof(TerrainTilePyramid),
                typeof(TerrainTile),
                typeof(TerrainTilePyramidStatus),
                typeof(TerrainTileUpdateResult),
                typeof(TerrainBuildingPad),
                typeof(TerrainBuildingPadStatus),
                typeof(LoopSubdivision),
                typeof(CatmullClarkSubdivision),
                typeof(MeshLayoutOptimizer),
                typeof(ThreeMFTransform),
                typeof(LasReader),
                typeof(LasWriter),
                typeof(LasReadOptions),
                typeof(LasWriteOptions),
                typeof(LasPointCloud),
                typeof(ILazDecompressor),
                typeof(SourceMap),
                typeof(SourceTracker),
                typeof(PlanarFacePolygons),
                typeof(MeshSheetQuery2d),
                typeof(DistSegment3Segment3),
                typeof(TerrainContours),
                typeof(TerrainProfile),
                typeof(PathSection),
                typeof(MeshPathSectionResult),
                typeof(PathSectionSegment),
                typeof(TerrainPolygonStatistics),
                typeof(ClothSimulationFilter),
                // Explicitly unmarked polyhedral types.
                typeof(PolyhedralCutCellMesher),
                typeof(PolyhedralMesh3),
                // Separate building blocks and supported/upstream types.
                typeof(CrossField),
                typeof(CrossFieldStatus),
                typeof(ExactMeshBoolean),
                typeof(SolidBooleanPipeline),
                typeof(SolidPlaneCut),
                typeof(ThreeMFWriter),
                typeof(MeshSweepCollision),
                typeof(Curve3Axis3RevolveGenerator),
                typeof(Curve3Curve3RevolveGenerator),
                typeof(DMesh3),
                typeof(Remesher),
                typeof(Reducer),
                typeof(StandardMeshReader),
                typeof(StandardMeshWriter),
            };

            foreach (Type t in mustNotBeMarked) {
                Assert.Null(GetExperimentalDiagnosticId(t));
            }

            // Single members of supported/usable classes remain unmarked.
            Assert.Null(GetExperimentalDiagnosticId(typeof(ExactMeshBoolean).GetField("TrackSources")));
            Assert.Null(GetExperimentalDiagnosticId(typeof(SolidBooleanPipeline).GetField("TrackSources")));
            Assert.Null(GetExperimentalDiagnosticId(typeof(SolidPlaneCut).GetField("TrackSources")));
            Assert.Null(GetExperimentalDiagnosticId(typeof(ThreeMFWriter).GetField("ItemTransforms")));
        }

        [Fact]
        public void NoPublicMemberOfAnySupportedType_IsMarkedExperimental()
        {
            Assembly asm = typeof(DMesh3).Assembly;
            const BindingFlags flags = BindingFlags.Public | BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly;
            foreach (Type t in asm.GetExportedTypes()) {
                foreach (MemberInfo m in t.GetMembers(flags)) {
                    if (m is Type)
                        continue;
                    string id = GetExperimentalDiagnosticId(m);
                    Assert.True(id == null, $"Unexpected member-level [Experimental(\"{id}\")] on {t.FullName}.{m.Name}");
                }
            }
        }
    }
}

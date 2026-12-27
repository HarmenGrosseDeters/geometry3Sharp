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
            // G3EXP001: procedural generators
            { typeof(Cylinder3Generator), "G3EXP001" },

            // G3EXP002: 3MF & LAS I/O extensions
            { typeof(ThreeMFTransform), "G3EXP002" },
            { typeof(LasReader), "G3EXP002" },
            { typeof(LasWriter), "G3EXP002" },
            { typeof(LasReadOptions), "G3EXP002" },
            { typeof(LasWriteOptions), "G3EXP002" },
            { typeof(LasPointCloud), "G3EXP002" },
            { typeof(ILazDecompressor), "G3EXP002" },

            // G3EXP003: face provenance
            { typeof(SourceMap), "G3EXP003" },
            { typeof(SourceTracker), "G3EXP003" },

            // G3EXP004: planar cut polygons & spatial/distance queries
            { typeof(PlanarFacePolygons), "G3EXP004" },
            { typeof(MeshSheetQuery2d), "G3EXP004" },
            { typeof(DistSegment3Segment3), "G3EXP004" },

            // G3EXP005: terrain contours, profiles, sections, polygon statistics & CSF
            { typeof(TerrainContours), "G3EXP005" },
            { typeof(TerrainProfile), "G3EXP005" },
            { typeof(PathSection), "G3EXP005" },
            { typeof(MeshPathSectionResult), "G3EXP005" },
            { typeof(PathSectionSegment), "G3EXP005" },
            { typeof(TerrainPolygonStatistics), "G3EXP005" },
            { typeof(ClothSimulationFilter), "G3EXP005" },

            // G3EXP006: point cloud to surface
            { typeof(PointCloudSurface), "G3EXP006" },
            { typeof(PointCloudNormals), "G3EXP006" },

            // G3EXP007: hex meshing & volumetric untangling
            { typeof(VolumetricMeshUntangler), "G3EXP007" },
            { typeof(HexMeshQuality), "G3EXP007" },
            { typeof(HexQualityStatistics), "G3EXP007" },

            // G3EXP008: skinning weights
            { typeof(MeshSkinWeights), "G3EXP008" },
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
        public void ExcludedTypesAndSingleMembers_AreNotMarkedExperimental()
        {
            Type[] mustNotBeMarked = new[]
            {
                typeof(QuadRemesher),
                typeof(MeshMiteredOffset),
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

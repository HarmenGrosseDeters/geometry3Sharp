using System;
using System.Linq;
using System.Reflection;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The convention of the property campaigns (docs/internal/QA.md 2.4): a test class that carries [Trait("Category", "Campaign")]
    /// carries "Campaign" in its class name.
    /// </summary>
    public class CampaignConventionTests
    {
        static Type[] CampaignClasses() =>
            typeof(CampaignConventionTests).Assembly.GetTypes()
                .Where(t => t.GetCustomAttributesData().Any(d => d.AttributeType == typeof(TraitAttribute) && d.ConstructorArguments.Count == 2
                    && (string)d.ConstructorArguments[0].Value == "Category" && (string)d.ConstructorArguments[1].Value == "Campaign")).ToArray();

        [Fact]
        public void CampaignClasses_Exist() => Assert.NotEmpty(CampaignClasses());

        [Fact]
        public void CampaignClasses_CarryCampaignInTheirName()
        {
            foreach (Type t in CampaignClasses())
                Assert.Contains("Campaign", t.Name);
        }
    }
}

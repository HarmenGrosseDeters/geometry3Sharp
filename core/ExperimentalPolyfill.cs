// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#if !NET8_0_OR_GREATER
#nullable enable

namespace System.Diagnostics.CodeAnalysis
{
    /// <summary>
    /// Polyfill for the .NET 8 <c>ExperimentalAttribute</c> when targeting earlier frameworks such as <c>netstandard2.0</c>.
    /// </summary>
    [AttributeUsage(
        AttributeTargets.Assembly |
        AttributeTargets.Module |
        AttributeTargets.Class |
        AttributeTargets.Struct |
        AttributeTargets.Enum |
        AttributeTargets.Constructor |
        AttributeTargets.Method |
        AttributeTargets.Property |
        AttributeTargets.Field |
        AttributeTargets.Event |
        AttributeTargets.Interface |
        AttributeTargets.Delegate,
        Inherited = false)]
    internal sealed class ExperimentalAttribute : Attribute
    {
        /// <summary>
        /// Initializes a new instance of the <see cref="ExperimentalAttribute"/> class.
        /// </summary>
        /// <param name="diagnosticId">The diagnostic ID reported by the compiler when the attributed API is used.</param>
        public ExperimentalAttribute(string diagnosticId)
        {
            DiagnosticId = diagnosticId;
        }

        /// <summary>
        /// Gets the diagnostic ID reported by the compiler when the attributed API is used.
        /// </summary>
        public string DiagnosticId { get; }

        /// <summary>
        /// Gets or sets the URL format for documentation describing the experimental diagnostic.
        /// </summary>
        public string? UrlFormat { get; set; }
    }
}
#endif

#nullable enable
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Outcome status returned by safe-by-default <see cref="SolidOps"/> and <see cref="MeshOps"/> facade operations.
    /// </summary>
    public enum GeometryStatus
    {
        /// <summary>The operation succeeded and passed all configured cleanliness checks with no warnings.</summary>
        Success = 0,
        /// <summary>The operation succeeded with a usable result, but produced warnings (for example contacts, fallbacks, repair losses, or a rough shell in place of a repair, see <see cref="GeometryResult{T}.IsRoughShell"/>).</summary>
        SuccessWithWarnings = 1,
        /// <summary>An input mesh, parameter, or option value was null, empty, non-finite, or out of range.</summary>
        InvalidInput = 2,
        /// <summary>An input failed solid preconditions or the output failed cleanliness verification.</summary>
        NotClean = 3,
        /// <summary>The underlying geometry algorithm failed or could not resolve the result.</summary>
        OperationFailed = 4,
        /// <summary>The operation was cancelled before completion.</summary>
        Cancelled = 5
    }

    /// <summary>
    /// Result wrapper for safe-by-default <see cref="SolidOps"/> and <see cref="MeshOps"/> operations.
    /// Avoids throwing exceptions for geometric failures and surfaces diagnostics in <see cref="Error"/> and <see cref="Warnings"/>.
    /// </summary>
    /// <typeparam name="T">Type of the returned value on success.</typeparam>
    public sealed class GeometryResult<T>
    {
        private static readonly string[] EmptyWarnings = Array.Empty<string>();

        private GeometryResult(GeometryStatus status, T? value, string error, IReadOnlyList<string> warnings)
        {
            Status = status;
            Value = value;
            Error = error;
            Warnings = warnings;
        }

        /// <summary>True when <see cref="Status"/> is <see cref="GeometryStatus.Success"/> or <see cref="GeometryStatus.SuccessWithWarnings"/>.</summary>
        public bool IsSuccess
        {
            get { return Status == GeometryStatus.Success || Status == GeometryStatus.SuccessWithWarnings; }
        }

        /// <summary>Outcome classification of the operation.</summary>
        public GeometryStatus Status { get; }

        /// <summary>Result value on success, or <c>default</c> on failure.</summary>
        public T? Value { get; }

        /// <summary>Human-readable failure message when <see cref="IsSuccess"/> is false; empty string otherwise.</summary>
        public string Error { get; }

        /// <summary>Non-fatal diagnostics collected during execution (empty when none).</summary>
        public IReadOnlyList<string> Warnings { get; }

        /// <summary>
        /// True where <see cref="Value"/> is a rough shell around the surfaces of the input and not its repair: <see cref="SolidOps.Repair"/> and <see cref="MeshOps.Repair"/> return it, as a success with a warning that says why,
        /// for a file that they cannot repair, or whose repair would fill a large open space. It is closed and clean, but not the solid of the file: narrow gaps are closed, surfaces have some thickness, hollow space may be solid. False for every other operation.
        /// </summary>
        public bool IsRoughShell { get; private set; }

        internal GeometryResult<T> AsRoughShell()
        {
            return new GeometryResult<T>(Status, Value, Error, Warnings) { IsRoughShell = true };
        }

        /// <summary>Creates a successful result with no warnings.</summary>
        /// <param name="value">Computed output value.</param>
        public static GeometryResult<T> Ok(T value)
        {
            return new GeometryResult<T>(GeometryStatus.Success, value, "", EmptyWarnings);
        }

        /// <summary>
        /// Creates a successful result carrying warnings. Returns <see cref="GeometryStatus.Success"/> if
        /// <paramref name="warnings"/> is null or empty.
        /// </summary>
        /// <param name="value">Computed output value.</param>
        /// <param name="warnings">Non-fatal warning messages to copy into the result.</param>
        public static GeometryResult<T> OkWithWarnings(T value, IReadOnlyList<string> warnings)
        {
            IReadOnlyList<string> copied = CopyWarnings(warnings);
            GeometryStatus status = copied.Count > 0 ? GeometryStatus.SuccessWithWarnings : GeometryStatus.Success;
            return new GeometryResult<T>(status, value, "", copied);
        }

        /// <summary>Creates a failed result with no value.</summary>
        /// <param name="status">Failure status (must not be a success status).</param>
        /// <param name="error">Human-readable description of the failure.</param>
        /// <param name="warnings">Optional warning messages collected before failure.</param>
        public static GeometryResult<T> Fail(GeometryStatus status, string error, IReadOnlyList<string>? warnings = null)
        {
            if (status == GeometryStatus.Success || status == GeometryStatus.SuccessWithWarnings)
                throw new ArgumentException("Failure result cannot use a success status.", nameof(status));
            return new GeometryResult<T>(status, default, error ?? "", CopyWarnings(warnings));
        }

        private static IReadOnlyList<string> CopyWarnings(IReadOnlyList<string>? warnings)
        {
            if (warnings == null || warnings.Count == 0)
                return EmptyWarnings;
            var copy = new string[warnings.Count];
            for (int i = 0; i < warnings.Count; ++i)
                copy[i] = warnings[i] ?? "";
            return copy;
        }
    }
}

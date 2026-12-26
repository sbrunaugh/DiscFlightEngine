using System;
using System.Numerics;
using DiscFlightEngine.Internal;

namespace DiscFlightEngine
{
    /// <summary>
    /// Deterministic terrain sample at a horizontal (X, Z) coordinate.
    /// </summary>
    public readonly struct GroundSample
    {
        /// <summary>Ground surface height in meters along +Y.</summary>
        public float HeightY { get; }

        /// <summary>Unit surface normal pointing upward (Y >= 0).</summary>
        public Vector3 Normal { get; }

        public GroundSample(float heightY, Vector3 normal)
        {
            Validation.RequireFinite(heightY, nameof(heightY));
            Validation.RequireFinite(normal, nameof(normal));

            float lenSq = normal.LengthSquared();
            if (lenSq <= 1e-8f)
            {
                throw new ArgumentOutOfRangeException(nameof(normal), normal, "Ground normal must be non-zero.");
            }

            Vector3 unitNormal = Vector3.Normalize(normal);
            if (unitNormal.Y < 0f)
            {
                throw new ArgumentOutOfRangeException(nameof(normal), normal, "Ground normal Y must be non-negative.");
            }

            HeightY = heightY;
            Normal = unitNormal;
        }
    }
}

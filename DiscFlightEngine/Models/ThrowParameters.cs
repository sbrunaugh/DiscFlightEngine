using System;
using System.Numerics;
using DiscFlightEngine.Internal;

namespace DiscFlightEngine
{
    /// <summary>
    /// Initial release parameters for a throw, used to construct the starting <see cref="DiscState"/>.
    /// Coordinate convention: Y-up, +Z forward, +X right.
    /// </summary>
    public readonly struct ThrowParameters
    {
        /// <summary>World-space release position in meters.</summary>
        public Vector3 ReleasePosition { get; }

        /// <summary>Horizontal aim direction in radians (0 = +Z forward, +pi/2 = +X right).</summary>
        public float AimYawRad { get; }

        /// <summary>Vertical launch angle above the horizon in radians.</summary>
        public float LaunchAngleRad { get; }

        /// <summary>
        /// Bank/roll angle around the forward flight axis in radians.
        /// Positive = hyzer (outside edge down for RHBH), negative = anhyzer.
        /// </summary>
        public float HyzerAngleRad { get; }

        /// <summary>
        /// Pitch angle of the disc nose relative to the launch velocity vector in radians.
        /// Positive = nose up, negative = nose down.
        /// </summary>
        public float NoseAngleRad { get; }

        /// <summary>Initial release speed in meters per second.</summary>
        public float SpeedMps { get; }

        /// <summary>
        /// Initial spin rate around the disc's local +Y symmetry axis in radians per second.
        /// Sign encodes spin direction (e.g., negative = clockwise from above for RHBH).
        /// </summary>
        public float SpinRateRadPerSec { get; }

        /// <summary>Maximum allowed release speed in meters per second (~112 mph).</summary>
        public const float MaxSpeedMps = 50f;

        /// <summary>Maximum allowed absolute spin rate in radians per second.</summary>
        public const float MaxAbsSpinRateRadPerSec = 300f;

        public ThrowParameters(
            Vector3 releasePosition,
            float aimYawRad,
            float launchAngleRad,
            float hyzerAngleRad,
            float noseAngleRad,
            float speedMps,
            float spinRateRadPerSec)
        {
            Validation.RequireFinite(releasePosition, nameof(releasePosition));
            Validation.RequireFinite(aimYawRad, nameof(aimYawRad));
            Validation.RequireRange(launchAngleRad, -MathF.PI * 0.5f, MathF.PI * 0.5f, nameof(launchAngleRad));
            Validation.RequireRange(hyzerAngleRad, -MathF.PI, MathF.PI, nameof(hyzerAngleRad));
            Validation.RequireRange(noseAngleRad, -MathF.PI * 0.5f, MathF.PI * 0.5f, nameof(noseAngleRad));
            Validation.RequireRange(speedMps, 0f, MaxSpeedMps, nameof(speedMps));
            Validation.RequireRange(spinRateRadPerSec, -MaxAbsSpinRateRadPerSec, MaxAbsSpinRateRadPerSec, nameof(spinRateRadPerSec));

            ReleasePosition = releasePosition;
            AimYawRad = aimYawRad;
            LaunchAngleRad = launchAngleRad;
            HyzerAngleRad = hyzerAngleRad;
            NoseAngleRad = noseAngleRad;
            SpeedMps = speedMps;
            SpinRateRadPerSec = spinRateRadPerSec;
        }
    }
}

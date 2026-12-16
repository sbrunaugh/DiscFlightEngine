using System;
using System.Numerics;

namespace DiscFlightEngine
{
    /// <summary>
    /// Instantaneous ODE state of a disc in flight.
    /// Coordinate convention: Y-up, +Z forward, +X right.
    /// Disc local frame: +Y is the top face normal (spin axis), +Z is forward, +X is right.
    /// </summary>
    public readonly struct DiscState
    {
        /// <summary>World-space position of the disc center of mass in meters.</summary>
        public Vector3 Position { get; }

        /// <summary>World-space linear velocity in meters per second.</summary>
        public Vector3 Velocity { get; }

        /// <summary>Orientation transforming disc local axes into world space.</summary>
        public Quaternion Orientation { get; }

        /// <summary>
        /// Transverse angular velocity (pitch/roll wobble) in world space in radians per second,
        /// excluding the primary spin around the disc's symmetry axis.
        /// </summary>
        public Vector3 AngularVelocity { get; }

        /// <summary>Spin rate around the disc's local +Y symmetry axis in radians per second.</summary>
        public float SpinRateRadPerSec { get; }

        public DiscState(
            Vector3 position,
            Vector3 velocity,
            Quaternion orientation,
            Vector3 angularVelocity,
            float spinRateRadPerSec)
        {
            Position = position;
            Velocity = velocity;
            Orientation = Quaternion.Normalize(orientation);
            AngularVelocity = angularVelocity;
            SpinRateRadPerSec = spinRateRadPerSec;
        }

        /// <summary>
        /// Constructs an initial <see cref="DiscState"/> from release <see cref="ThrowParameters"/>.
        /// </summary>
        public static DiscState FromThrow(ThrowParameters throwParams)
        {
            Quaternion yawRot = Quaternion.CreateFromAxisAngle(Vector3.UnitY, throwParams.AimYawRad);

            // Launch direction: start with +Z, pitch up by LaunchAngleRad around -X (so +launch raises +Y), then yaw.
            Vector3 localLaunchDir = new Vector3(
                0f,
                MathF.Sin(throwParams.LaunchAngleRad),
                MathF.Cos(throwParams.LaunchAngleRad));
            Vector3 worldVelocity = Vector3.Transform(localLaunchDir, yawRot) * throwParams.SpeedMps;

            // Disc orientation: yaw -> pitch (launch + nose angle) -> roll (hyzer).
            float totalPitchRad = throwParams.LaunchAngleRad + throwParams.NoseAngleRad;
            Quaternion pitchRot = Quaternion.CreateFromAxisAngle(-Vector3.UnitX, totalPitchRad);
            Quaternion hyzerRot = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, throwParams.HyzerAngleRad);

            Quaternion orientation = Quaternion.Normalize(yawRot * pitchRot * hyzerRot);

            return new DiscState(
                position: throwParams.ReleasePosition,
                velocity: worldVelocity,
                orientation: orientation,
                angularVelocity: Vector3.Zero,
                spinRateRadPerSec: throwParams.SpinRateRadPerSec);
        }
    }
}

using System;
using System.Numerics;
using Xunit;

namespace DiscFlightEngine.Tests;

public class DiscModelTests
{
    [Theory]
    [InlineData(0f, 5f, -1f, 3f, 0.175f, 0.212f)]       // speed too low
    [InlineData(16f, 5f, -1f, 3f, 0.175f, 0.212f)]      // speed too high
    [InlineData(12f, 0f, -1f, 3f, 0.175f, 0.212f)]      // glide too low
    [InlineData(12f, 8f, -1f, 3f, 0.175f, 0.212f)]      // glide too high
    [InlineData(12f, 5f, -6f, 3f, 0.175f, 0.212f)]      // turn too low
    [InlineData(12f, 5f, 2f, 3f, 0.175f, 0.212f)]       // turn too high
    [InlineData(12f, 5f, -1f, -1f, 0.175f, 0.212f)]     // negative fade
    [InlineData(12f, 5f, -1f, 6f, 0.175f, 0.212f)]      // fade too high
    [InlineData(12f, 5f, -1f, 3f, 0f, 0.212f)]          // non-positive mass
    [InlineData(12f, 5f, -1f, 3f, 1.5f, 0.212f)]        // mass too high
    [InlineData(12f, 5f, -1f, 3f, 0.175f, -0.1f)]       // negative diameter
    [InlineData(float.NaN, 5f, -1f, 3f, 0.175f, 0.212f)] // NaN
    public void DiscProperties_RejectsOutOfRangeValues(
        float speed,
        float glide,
        float turn,
        float fade,
        float massKg,
        float diameterM)
    {
        Assert.Throws<ArgumentOutOfRangeException>(() =>
            new DiscProperties(speed, glide, turn, fade, massKg, diameterM));
    }

    [Theory]
    [InlineData(0f, 0f, 0f, -5f, -80f)]     // negative speed
    [InlineData(0f, 0f, 0f, 100f, -80f)]    // ridiculously powerful speed
    [InlineData(0f, 0f, 0f, 25f, 500f)]     // extreme positive spin
    [InlineData(0f, 0f, 0f, 25f, -500f)]    // extreme negative spin
    [InlineData(100f, 0f, 0f, 25f, -80f)]   // launch angle > 90 deg
    [InlineData(-100f, 0f, 0f, 25f, -80f)]  // launch angle < -90 deg
    [InlineData(0f, 200f, 0f, 25f, -80f)]   // hyzer angle > 180 deg
    [InlineData(0f, 0f, 95f, 25f, -80f)]    // nose angle > 90 deg
    [InlineData(0f, 0f, 0f, float.NaN, -80f)]
    public void ThrowParameters_RejectsNegativeSpeedAndOutliers(
        float launchDeg,
        float hyzerDeg,
        float noseDeg,
        float speedMps,
        float spinRateRadPerSec)
    {
        const float degToRad = MathF.PI / 180f;

        Assert.Throws<ArgumentOutOfRangeException>(() =>
            new ThrowParameters(
                Vector3.Zero,
                aimYawRad: 0f,
                launchAngleRad: launchDeg * degToRad,
                hyzerAngleRad: hyzerDeg * degToRad,
                noseAngleRad: noseDeg * degToRad,
                speedMps: speedMps,
                spinRateRadPerSec: spinRateRadPerSec));
    }

    [Fact]
    public void DiscState_FromThrow_FlatStraightThrowPointsAlongPositiveZ()
    {
        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 0f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 25f,
            spinRateRadPerSec: -80f);

        var state = DiscState.FromThrow(throwParams);

        Assert.Equal(new Vector3(0f, 1.5f, 0f), state.Position);
        Assert.InRange(state.Velocity.X, -1e-5f, 1e-5f);
        Assert.InRange(state.Velocity.Y, -1e-5f, 1e-5f);
        Assert.Equal(25f, state.Velocity.Z, precision: 4);
        Assert.Equal(-80f, state.SpinRateRadPerSec);
        Assert.Equal(Vector3.Zero, state.AngularVelocity);

        Vector3 discUp = Vector3.Transform(Vector3.UnitY, state.Orientation);
        Vector3 discForward = Vector3.Transform(Vector3.UnitZ, state.Orientation);
        Assert.InRange(Vector3.Distance(discUp, Vector3.UnitY), 0f, 1e-5f);
        Assert.InRange(Vector3.Distance(discForward, Vector3.UnitZ), 0f, 1e-5f);
    }

    [Theory]
    [InlineData(15f, -5f, 20f)]
    [InlineData(10f, 0f, 25f)]
    [InlineData(5f, 5f, 18f)]
    public void DiscState_FromThrow_LaunchAndNoseAnglesTiltVelocityAndDiscUp(
        float launchDeg,
        float noseDeg,
        float speedMps)
    {
        float launchRad = launchDeg * MathF.PI / 180f;
        float noseRad = noseDeg * MathF.PI / 180f;

        var throwParams = new ThrowParameters(
            releasePosition: Vector3.Zero,
            aimYawRad: 0f,
            launchAngleRad: launchRad,
            hyzerAngleRad: 0f,
            noseAngleRad: noseRad,
            speedMps: speedMps,
            spinRateRadPerSec: -70f);

        var state = DiscState.FromThrow(throwParams);

        Assert.Equal(speedMps, state.Velocity.Length(), precision: 4);
        Assert.Equal(MathF.Sin(launchRad) * speedMps, state.Velocity.Y, precision: 4);

        float expectedPitch = launchRad + noseRad;
        Vector3 discForward = Vector3.Transform(Vector3.UnitZ, state.Orientation);
        Assert.Equal(MathF.Sin(expectedPitch), discForward.Y, precision: 4);
        Assert.Equal(MathF.Cos(expectedPitch), discForward.Z, precision: 4);
    }
}

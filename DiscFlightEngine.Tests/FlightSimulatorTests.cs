using System;
using System.Linq;
using System.Numerics;
using Xunit;

namespace DiscFlightEngine.Tests;

public class FlightSimulatorTests
{
    private static ThrowParameters StandardThrow(
        float speedMps = 25f,
        float launchDeg = 10f,
        float spinRateRadPerSec = -90f)
    {
        return new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: launchDeg * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: speedMps,
            spinRateRadPerSec: spinRateRadPerSec);
    }

    [Fact]
    public void CalculateLaunch_IsDeterministic()
    {
        var disc = new DiscProperties(speed: 12, glide: 5, turn: -1, fade: 3);
        var throwParams = StandardThrow();

        var run1 = FlightSimulator.CalculateLaunch(throwParams, disc, stepIntervalSec: 1f / 120f);
        var run2 = FlightSimulator.CalculateLaunch(throwParams, disc, stepIntervalSec: 1f / 120f);

        Assert.Equal(run1.Count, run2.Count);
        for (int i = 0; i < run1.Count; i++)
        {
            Assert.Equal(run1[i].TimeSec, run2[i].TimeSec);
            Assert.Equal(run1[i].State.Position, run2[i].State.Position);
            Assert.Equal(run1[i].State.Velocity, run2[i].State.Velocity);
            Assert.Equal(run1[i].State.Orientation, run2[i].State.Orientation);
        }
    }

    [Theory]
    [InlineData(1f / 60f)]
    [InlineData(1f / 120f)]
    [InlineData(1f / 240f)]
    public void CalculateLaunch_StopsAtGroundAndRespectsStepInterval(float stepIntervalSec)
    {
        var disc = new DiscProperties(speed: 7, glide: 5, turn: 0, fade: 2);
        var throwParams = StandardThrow(speedMps: 20f, launchDeg: 8f);

        var flight = FlightSimulator.CalculateLaunch(throwParams, disc, stepIntervalSec: stepIntervalSec, maxDurationSec: 15f);

        Assert.True(flight.Count > 10);
        Assert.Equal(0f, flight[0].TimeSec);
        Assert.Equal(stepIntervalSec, flight[1].TimeSec, precision: 6);
        Assert.True(flight[flight.Count - 1].State.Position.Y <= 0f);
        Assert.True(flight[flight.Count - 1].State.Position.Z > 30f);
    }

    [Theory]
    [InlineData(-90f, -1)] // RHBH fades left (-X)
    [InlineData(90f, 1)]   // RHFH / LHBH fades right (+X)
    public void OverstableThrow_FadesInSpinConsistentDirection(float spinRate, int expectedSignX)
    {
        var overstable = new DiscProperties(speed: 9, glide: 4, turn: 0, fade: 4);
        var throwParams = StandardThrow(speedMps: 24f, launchDeg: 10f, spinRateRadPerSec: spinRate);

        var flight = FlightSimulator.CalculateLaunch(throwParams, overstable);
        var landing = flight[flight.Count - 1].State.Position;

        Assert.True(landing.X * expectedSignX > 1f, $"Expected fade along sign {expectedSignX}, got X = {landing.X}");
    }

    [Theory]
    [InlineData(-4f, -90f, 1)]  // RHBH understable turns right (+X)
    [InlineData(-3f, -90f, 1)]  // RHBH moderately understable turns right (+X)
    [InlineData(-4f, 90f, -1)]  // RHFH / LHBH understable turns left (-X)
    public void UnderstableThrow_TurnsEarlyInSpinConsistentDirection(
        float turn,
        float spinRate,
        int expectedSignX)
    {
        var understable = new DiscProperties(speed: 9, glide: 5, turn: turn, fade: 1);
        var throwParams = StandardThrow(speedMps: 26f, launchDeg: 10f, spinRateRadPerSec: spinRate);

        var flight = FlightSimulator.CalculateLaunch(throwParams, understable);
        float maxTurnAlongExpectedSign = flight.Max(p => p.State.Position.X * expectedSignX);

        Assert.True(maxTurnAlongExpectedSign > 0.5f, $"Expected turn > 0.5m along sign {expectedSignX}, got {maxTurnAlongExpectedSign}");
    }

    [Theory]
    [InlineData(1f, 4f)]
    [InlineData(2f, 6f)]
    [InlineData(3f, 7f)]
    public void HigherGlide_ProducesLongerFlight(float lowGlideValue, float highGlideValue)
    {
        var lowGlide = new DiscProperties(speed: 7, glide: lowGlideValue, turn: 0, fade: 2);
        var highGlide = new DiscProperties(speed: 7, glide: highGlideValue, turn: 0, fade: 2);
        var throwParams = StandardThrow(speedMps: 22f, launchDeg: 10f);

        var lowFlight = FlightSimulator.CalculateLaunch(throwParams, lowGlide);
        var highFlight = FlightSimulator.CalculateLaunch(throwParams, highGlide);

        float lowDist = lowFlight[lowFlight.Count - 1].State.Position.Z;
        float highDist = highFlight[highFlight.Count - 1].State.Position.Z;

        Assert.True(highDist > lowDist, $"Expected glide {highGlideValue} ({highDist}m) > glide {lowGlideValue} ({lowDist}m)");
    }

    [Fact]
    public void CalculateLaunch_CanReLaunchFromArbitraryContactPoint()
    {
        var disc = new DiscProperties(speed: 7, glide: 5, turn: -1, fade: 2);
        var deflectedLaunch = new ThrowParameters(
            releasePosition: new Vector3(2f, 3f, 25f),
            aimYawRad: -0.4f,
            launchAngleRad: 0.25f,
            hyzerAngleRad: 0.1f,
            noseAngleRad: 0f,
            speedMps: 12f,
            spinRateRadPerSec: -50f);

        var continuation = FlightSimulator.CalculateLaunch(deflectedLaunch, disc, stepIntervalSec: 1f / 60f);

        Assert.True(continuation.Count > 5);
        Assert.Equal(deflectedLaunch.ReleasePosition, continuation[0].State.Position);
        Assert.True(continuation[continuation.Count - 1].State.Position.Y <= 0f);
    }

    [Theory]
    [InlineData(-5f)]
    [InlineData(-20f)]
    public void CalculateLaunch_RespectsCustomMinHeightYForDownhillShots(float minHeightY)
    {
        var disc = new DiscProperties(speed: 7, glide: 5, turn: 0, fade: 2);
        var throwParams = StandardThrow(speedMps: 22f, launchDeg: 8f);

        var flight = FlightSimulator.CalculateLaunch(throwParams, disc, minHeightY: minHeightY);
        var lastY = flight[flight.Count - 1].State.Position.Y;

        Assert.True(lastY <= minHeightY);
        Assert.Contains(flight, p => p.State.Position.Y < 0f);
    }

    [Theory]
    [InlineData(float.NaN)]
    [InlineData(float.NegativeInfinity)]
    public void CalculateLaunch_RejectsNonFiniteMinHeightY(float minHeightY)
    {
        var disc = new DiscProperties(speed: 7, glide: 5, turn: 0, fade: 2);
        var throwParams = StandardThrow();

        Assert.Throws<ArgumentOutOfRangeException>(() =>
            FlightSimulator.CalculateLaunch(throwParams, disc, minHeightY: minHeightY));
    }
}

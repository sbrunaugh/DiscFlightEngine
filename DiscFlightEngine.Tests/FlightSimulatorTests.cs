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

    [Fact]
    public void LowSpeedAndNeutralThrows_DropDecisivelyInsteadOfFloating()
    {
        var straightMid = new DiscProperties(speed: 5, glide: 5, turn: -0.5f, fade: 1);
        var midThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 9f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 23.8f,
            spinRateRadPerSec: -91.6f);

        var midFlight = FlightSimulator.CalculateLaunch(midThrow, straightMid);
        var midLast = midFlight[midFlight.Count - 1];
        Assert.True(midLast.TimeSec < 6.0f, $"Expected mid hang time < 6.0s, got {midLast.TimeSec:F2}s");
        Assert.True(midLast.State.Velocity.Y < -3.0f, $"Expected decisive descent rate, got vy={midLast.State.Velocity.Y:F2} m/s");

        var usFairway = new DiscProperties(speed: 7, glide: 6, turn: -2.5f, fade: 1);
        var softThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 9f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 14.0f,
            spinRateRadPerSec: -53.9f);

        var softFlight = FlightSimulator.CalculateLaunch(softThrow, usFairway);
        var softLast = softFlight[softFlight.Count - 1];
        Assert.True(softLast.TimeSec < 3.2f, $"Expected soft throw hang time < 3.2s, got {softLast.TimeSec:F2}s");
        Assert.True(softLast.State.Position.Z < 35f, $"Expected soft throw distance < 35m, got {softLast.State.Position.Z:F1}m");
    }

    [Fact]
    public void NoseUpRelease_StallsShorterThanFlatRelease()
    {
        var straightMid = new DiscProperties(speed: 5, glide: 5, turn: -0.5f, fade: 1);
        float launchRad = 9f * MathF.PI / 180f;

        var flatThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: launchRad,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 20f,
            spinRateRadPerSec: -77f);

        var noseUpThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: launchRad,
            hyzerAngleRad: 0f,
            noseAngleRad: 8f * MathF.PI / 180f,
            speedMps: 20f,
            spinRateRadPerSec: -77f);

        var flatFlight = FlightSimulator.CalculateLaunch(flatThrow, straightMid);
        var noseUpFlight = FlightSimulator.CalculateLaunch(noseUpThrow, straightMid);

        var flatPos = flatFlight[flatFlight.Count - 1].State.Position;
        var noseUpPos = noseUpFlight[noseUpFlight.Count - 1].State.Position;
        float flatDist = MathF.Sqrt(flatPos.X * flatPos.X + flatPos.Z * flatPos.Z);
        float noseUpDist = MathF.Sqrt(noseUpPos.X * noseUpPos.X + noseUpPos.Z * noseUpPos.Z);

        Assert.True(noseUpDist < flatDist, $"Expected nose-up ({noseUpDist:F1}m) < flat ({flatDist:F1}m)");
    }

    [Fact]
    public void HighSpeedDriver_OutfliesPutterAtHighArmSpeed()
    {
        var driver = new DiscProperties(speed: 12, glide: 5, turn: -1, fade: 3);
        var putter = new DiscProperties(speed: 2, glide: 3, turn: 0, fade: 1);

        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 9f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 28f,
            spinRateRadPerSec: -107.8f);

        var driverPos = FlightSimulator.CalculateLaunch(throwParams, driver).Last().State.Position;
        var putterPos = FlightSimulator.CalculateLaunch(throwParams, putter).Last().State.Position;

        float driverDist = MathF.Sqrt(driverPos.X * driverPos.X + driverPos.Z * driverPos.Z);
        float putterDist = MathF.Sqrt(putterPos.X * putterPos.X + putterPos.Z * putterPos.Z);

        Assert.True(driverDist > putterDist, $"Expected driver ({driverDist:F1}m) > putter ({putterDist:F1}m)");
    }

    private static float MaxRightBankSin(System.Collections.Generic.IReadOnlyList<FlightPoint> flight)
    {
        return flight.Max(p =>
        {
            Vector3 up = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, p.State.Orientation));
            Vector3 horizVel = new Vector3(p.State.Velocity.X, 0f, p.State.Velocity.Z);
            if (horizVel.LengthSquared() < 1e-6f) return 0f;
            Vector3 right = Vector3.Normalize(Vector3.Cross(Vector3.UnitY, horizVel));
            return Vector3.Dot(up, right);
        });
    }

    [Fact]
    public void UnderstableDriverThrownFlatAtHighSpeed_FlipsOverAggressivelyRight()
    {
        var understableDriver = new DiscProperties(speed: 11, glide: 6, turn: -3f, fade: 1.5f);
        var flatRip = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 11f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 28f,
            spinRateRadPerSec: -107.8f);

        var flight = FlightSimulator.CalculateLaunch(flatRip, understableDriver);
        var landing = flight[flight.Count - 1].State.Position;
        float maxRightBankSin = MaxRightBankSin(flight);

        // Should flip past 40 deg anhyzer (sin(40 deg) ~= 0.643) and finish well right (+X).
        Assert.True(maxRightBankSin > 0.64f, $"Expected steep anhyzer bank > 40 deg (sin > 0.64), got sin = {maxRightBankSin:F3}");
        Assert.True(landing.X > 12f, $"Expected burned-over landing well right (+X > 12m), got X = {landing.X:F1}m, Z = {landing.Z:F1}m");
    }

    [Fact]
    public void HyzerFlip_CleanHyzerCarriesStraighterAndFartherThanFlatBurnOver()
    {
        var understableDriver = new DiscProperties(speed: 11, glide: 6, turn: -3f, fade: 1.5f);

        var flatRip = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 11f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 28f,
            spinRateRadPerSec: -107.8f);

        var hyzerFlip = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 11f * MathF.PI / 180f,
            hyzerAngleRad: 26f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 28f,
            spinRateRadPerSec: -107.8f);

        var flatLanding = FlightSimulator.CalculateLaunch(flatRip, understableDriver).Last().State.Position;
        var hyzerLanding = FlightSimulator.CalculateLaunch(hyzerFlip, understableDriver).Last().State.Position;

        float flatSpread = MathF.Abs(flatLanding.X) / MathF.Max(1f, flatLanding.Z);
        float hyzerSpread = MathF.Abs(hyzerLanding.X) / MathF.Max(1f, hyzerLanding.Z);

        Assert.True(hyzerLanding.Z > flatLanding.Z,
            $"Expected hyzer-flip Z ({hyzerLanding.Z:F1}m) > flat burn-over Z ({flatLanding.Z:F1}m)");
        Assert.True(hyzerSpread < flatSpread,
            $"Expected hyzer-flip lateral/distance ratio ({hyzerSpread:F3}, X={hyzerLanding.X:F1}m, Z={hyzerLanding.Z:F1}m) < flat burn-over ({flatSpread:F3}, X={flatLanding.X:F1}m, Z={flatLanding.Z:F1}m)");
    }

    [Fact]
    public void NoseDownRelease_TurnsMoreThanNoseUpAtHighSpeed()
    {
        var fairway = new DiscProperties(speed: 7, glide: 6, turn: -2.5f, fade: 1f);
        float launchRad = 12f * MathF.PI / 180f;

        var noseDown = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: launchRad,
            hyzerAngleRad: 0f,
            noseAngleRad: -3f * MathF.PI / 180f,
            speedMps: 25f,
            spinRateRadPerSec: -96.25f);

        var noseUp = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: launchRad,
            hyzerAngleRad: 0f,
            noseAngleRad: 5f * MathF.PI / 180f,
            speedMps: 25f,
            spinRateRadPerSec: -96.25f);

        float downBankSin = MaxRightBankSin(FlightSimulator.CalculateLaunch(noseDown, fairway));
        float upBankSin = MaxRightBankSin(FlightSimulator.CalculateLaunch(noseUp, fairway));

        Assert.True(downBankSin > upBankSin + 0.10f,
            $"Expected nose-down peak anhyzer sin ({downBankSin:F3}) > nose-up ({upBankSin:F3}) + 0.10");
    }

    [Fact]
    public void HigherSpinRate_ResistsTurningOver()
    {
        var understableDriver = new DiscProperties(speed: 11, glide: 6, turn: -3f, fade: 1.5f);

        var lowSpin = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 11f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 26f,
            spinRateRadPerSec: -75f);

        var highSpin = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 11f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 26f,
            spinRateRadPerSec: -130f);

        float lowSpinBankSin = MaxRightBankSin(FlightSimulator.CalculateLaunch(lowSpin, understableDriver));
        float highSpinBankSin = MaxRightBankSin(FlightSimulator.CalculateLaunch(highSpin, understableDriver));

        Assert.True(lowSpinBankSin > highSpinBankSin + 0.15f,
            $"Expected lower-spin peak anhyzer sin ({lowSpinBankSin:F3}) > high-spin ({highSpinBankSin:F3}) + 0.15");
    }
}

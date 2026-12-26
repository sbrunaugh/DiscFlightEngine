using System;
using System.Linq;
using System.Numerics;
using Xunit;

namespace DiscFlightEngine.Tests;

public class GroundPlayTests
{
    private sealed class SlopedBumpySurface : IGroundSurface
    {
        private readonly float _slopeX;
        private readonly float _slopeZ;
        private readonly float _bumpAmp;
        private readonly float _bumpFreq;

        public SlopedBumpySurface(float slopeX = 0f, float slopeZ = 0f, float bumpAmp = 0f, float bumpFreq = 0.25f)
        {
            _slopeX = slopeX;
            _slopeZ = slopeZ;
            _bumpAmp = bumpAmp;
            _bumpFreq = bumpFreq;
        }

        public GroundSample Sample(float x, float z)
        {
            float y = _slopeX * x + _slopeZ * z + _bumpAmp * MathF.Sin(z * _bumpFreq);
            float dydx = _slopeX;
            float dydz = _slopeZ + _bumpAmp * _bumpFreq * MathF.Cos(z * _bumpFreq);
            Vector3 normal = Vector3.Normalize(new Vector3(-dydx, 1f, -dydz));
            return new GroundSample(y, normal);
        }
    }

    [Fact]
    public void DiscProperties_DerivedRimThicknessAndStability_ScaleMonotonically()
    {
        var putter = new DiscProperties(speed: 2f, glide: 3f, turn: 0f, fade: 1f);
        var mid = new DiscProperties(speed: 5f, glide: 5f, turn: -2f, fade: 1f);
        var fairway = new DiscProperties(speed: 7f, glide: 5f, turn: -0.5f, fade: 2f);
        var driver = new DiscProperties(speed: 12f, glide: 5f, turn: -1f, fade: 3f);

        Assert.True(putter.RimThicknessMm < mid.RimThicknessMm);
        Assert.True(mid.RimThicknessMm < fairway.RimThicknessMm);
        Assert.True(fairway.RimThicknessMm < driver.RimThicknessMm);
        Assert.Equal(driver.RimThicknessMm * 0.001f, driver.RimThicknessM, precision: 5);

        Assert.True(mid.StabilityIndex < 0f);
        Assert.True(driver.StabilityIndex > 0f);
    }

    [Fact]
    public void GroundSample_ValidatesAndNormalizesNormal()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => new GroundSample(float.NaN, Vector3.UnitY));
        Assert.Throws<ArgumentOutOfRangeException>(() => new GroundSample(0f, Vector3.Zero));
        Assert.Throws<ArgumentOutOfRangeException>(() => new GroundSample(0f, new Vector3(0f, -1f, 0f)));

        var sample = new GroundSample(2.5f, new Vector3(0f, 3f, 4f));
        Assert.Equal(2.5f, sample.HeightY);
        Assert.Equal(1f, sample.Normal.Length(), precision: 5);
        Assert.Equal(0.6f, sample.Normal.Y, precision: 5);
    }

    [Fact]
    public void CalculateLaunch_WithSlopedBumpyGroundSurface_IsDeterministic()
    {
        var surface = new SlopedBumpySurface(slopeX: 0.04f, slopeZ: -0.05f, bumpAmp: 0.12f);
        var disc = new DiscProperties(speed: 11f, glide: 6f, turn: -3f, fade: 1.5f);
        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 10f * MathF.PI / 180f,
            hyzerAngleRad: -55f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 25f,
            spinRateRadPerSec: -95f);

        var run1 = FlightSimulator.CalculateLaunch(throwParams, disc, surface, includeGroundPlay: true);
        var run2 = FlightSimulator.CalculateLaunch(throwParams, disc, surface, includeGroundPlay: true);

        Assert.Equal(run1.Count, run2.Count);
        for (int i = 0; i < run1.Count; i++)
        {
            Assert.Equal(run1[i].TimeSec, run2[i].TimeSec);
            Assert.Equal(run1[i].Phase, run2[i].Phase);
            Assert.Equal(run1[i].State.Position, run2[i].State.Position);
            Assert.Equal(run1[i].State.Velocity, run2[i].State.Velocity);
            Assert.Equal(run1[i].State.Orientation, run2[i].State.Orientation);
        }
    }

    [Fact]
    public void CarryOnly_StopsAtFirstTerrainContactWithoutGroundPlay()
    {
        var elevated = new FlatGroundSurface(heightY: 3.0f);
        var disc = new DiscProperties(speed: 7f, glide: 5f, turn: -0.5f, fade: 2f);
        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 4.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 9f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 22f,
            spinRateRadPerSec: -85f);

        var carry = FlightSimulator.CalculateLaunch(throwParams, disc, elevated, includeGroundPlay: false);

        Assert.All(carry, pt => Assert.Equal(FlightPhase.Airborne, pt.Phase));
        Assert.True(carry[carry.Count - 1].State.Position.Y >= 3.0f);
        Assert.True(carry[carry.Count - 1].State.Position.Y < 3.2f);
    }

    [Fact]
    public void GentleFlatLanding_SlidesBeyondCarryAndSettlesFlat()
    {
        var disc = new DiscProperties(speed: 2f, glide: 3f, turn: 0f, fade: 1f);
        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.2f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 5f * MathF.PI / 180f,
            hyzerAngleRad: 0f,
            noseAngleRad: 0f,
            speedMps: 13f,
            spinRateRadPerSec: -42f);

        var carry = FlightSimulator.CalculateLaunch(throwParams, disc, FlatGroundSurface.Default, includeGroundPlay: false);
        var full = FlightSimulator.CalculateLaunch(throwParams, disc, FlatGroundSurface.Default, includeGroundPlay: true);

        float carryZ = carry[carry.Count - 1].State.Position.Z;
        var last = full[full.Count - 1];

        Assert.Contains(full, p => p.Phase == FlightPhase.Sliding);
        Assert.Equal(FlightPhase.Settled, last.Phase);
        Assert.Equal(Vector3.Zero, last.State.Velocity);
        Assert.True(last.State.Position.Z > carryZ + 0.5f,
            $"Expected slide total Z ({last.State.Position.Z:F2}m) > carry Z ({carryZ:F2}m)");

        Vector3 discUp = Vector3.Transform(Vector3.UnitY, last.State.Orientation);
        Assert.True(MathF.Abs(Vector3.Dot(discUp, Vector3.UnitY)) > 0.98f);
    }

    [Fact]
    public void FastModerateHyzerDriver_SkipsAndFlaresLeft()
    {
        var overstableDriver = new DiscProperties(speed: 12f, glide: 4f, turn: 0f, fade: 4f);
        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 4f * MathF.PI / 180f,
            hyzerAngleRad: 22f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 27f,
            spinRateRadPerSec: -102f);

        var carry = FlightSimulator.CalculateLaunch(throwParams, overstableDriver, FlatGroundSurface.Default, includeGroundPlay: false);
        var full = FlightSimulator.CalculateLaunch(throwParams, overstableDriver, FlatGroundSurface.Default, includeGroundPlay: true);

        int firstTouchIdx = carry.Count - 1;
        float firstTouchY = full[firstTouchIdx].State.Position.Y;
        float postTouchMaxY = full.Skip(firstTouchIdx + 1).Max(p => p.State.Position.Y);

        Assert.True(postTouchMaxY > firstTouchY + 0.08f,
            $"Expected skip bounce above touchdown Y ({firstTouchY:F2}m), peak was {postTouchMaxY:F2}m");

        var last = full[full.Count - 1];
        Assert.Equal(FlightPhase.Settled, last.Phase);
        Assert.True(last.State.Position.X < carry[carry.Count - 1].State.Position.X - 0.5f,
            "Expected overstable hyzer skip to flare further left (-X)");
    }

    [Fact]
    public void SteepAnhyzerRoller_RollsFarWithVisualWheelRotationAndSettles()
    {
        var understableDriver = new DiscProperties(speed: 11f, glide: 6f, turn: -3f, fade: 1.5f);
        var throwParams = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 8f * MathF.PI / 180f,
            hyzerAngleRad: -68f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 26f,
            spinRateRadPerSec: -98f);

        var carry = FlightSimulator.CalculateLaunch(throwParams, understableDriver, FlatGroundSurface.Default, includeGroundPlay: false);
        var full = FlightSimulator.CalculateLaunch(throwParams, understableDriver, FlatGroundSurface.Default, includeGroundPlay: true);

        var rollingPoints = full.Where(p => p.Phase == FlightPhase.Rolling).ToList();
        Assert.True(rollingPoints.Count > 30, $"Expected > 30 rolling samples, got {rollingPoints.Count}");

        float carryDist = new Vector2(carry[carry.Count - 1].State.Position.X, carry[carry.Count - 1].State.Position.Z).Length();
        var last = full[full.Count - 1];
        float totalDist = new Vector2(last.State.Position.X, last.State.Position.Z).Length();

        Assert.Equal(FlightPhase.Settled, last.Phase);
        Assert.True(totalDist - carryDist > 15f,
            $"Expected roller to add > 15m after touchdown (carry={carryDist:F1}m, total={totalDist:F1}m)");

        // Verify local +Z rotates relative to world velocity during rolling (visible wheel spin)
        Vector3 fwd0 = Vector3.Transform(Vector3.UnitZ, rollingPoints[0].State.Orientation);
        Vector3 fwdMid = Vector3.Transform(Vector3.UnitZ, rollingPoints[rollingPoints.Count / 4].State.Orientation);
        Assert.True(Vector3.Distance(fwd0, fwdMid) > 0.25f, "Expected visible wheel rotation during rolling");
    }

    [Fact]
    public void DriverOutrollsPutter_AndStabilityAffectsRollerCurl()
    {
        var putter = new DiscProperties(speed: 2f, glide: 3f, turn: 0f, fade: 1f);
        var understableDriver = new DiscProperties(speed: 11f, glide: 6f, turn: -3f, fade: 1.5f);
        var overstableDriver = new DiscProperties(speed: 12f, glide: 4f, turn: 0f, fade: 4f);

        var rollerThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 6f * MathF.PI / 180f,
            hyzerAngleRad: -68f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 25f,
            spinRateRadPerSec: -95f);

        var putterEnd = FlightSimulator.CalculateLaunch(rollerThrow, putter, FlatGroundSurface.Default).Last().State.Position;
        var usEnd = FlightSimulator.CalculateLaunch(rollerThrow, understableDriver, FlatGroundSurface.Default).Last().State.Position;
        var osEnd = FlightSimulator.CalculateLaunch(rollerThrow, overstableDriver, FlatGroundSurface.Default).Last().State.Position;

        Assert.True(usEnd.Z > putterEnd.Z, $"Expected driver roll Z ({usEnd.Z:F1}m) > putter roll Z ({putterEnd.Z:F1}m)");
        Assert.True(usEnd.X > osEnd.X + 2.0f, $"Expected understable roller to finish further right ({usEnd.X:F1}m) than overstable ({osEnd.X:F1}m)");
    }

    [Fact]
    public void TerrainSlope_AffectsRollDistanceAndSideDrift()
    {
        var disc = new DiscProperties(speed: 11f, glide: 6f, turn: -3f, fade: 1.5f);
        var rollerThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 6f * MathF.PI / 180f,
            hyzerAngleRad: -68f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 24f,
            spinRateRadPerSec: -90f);

        var downhill = new SlopedBumpySurface(slopeZ: -0.10f);
        var flat = FlatGroundSurface.Default;
        var uphill = new SlopedBumpySurface(slopeZ: 0.10f);
        var sideSlopeRightDown = new SlopedBumpySurface(slopeX: -0.12f);

        float downZ = FlightSimulator.CalculateLaunch(rollerThrow, disc, downhill).Last().State.Position.Z;
        float flatZ = FlightSimulator.CalculateLaunch(rollerThrow, disc, flat).Last().State.Position.Z;
        float upZ = FlightSimulator.CalculateLaunch(rollerThrow, disc, uphill).Last().State.Position.Z;

        Assert.True(downZ > flatZ + 4f, $"Expected downhill Z ({downZ:F1}m) > flat Z ({flatZ:F1}m)");
        Assert.True(flatZ > upZ + 4f, $"Expected flat Z ({flatZ:F1}m) > uphill Z ({upZ:F1}m)");

        float flatX = FlightSimulator.CalculateLaunch(rollerThrow, disc, flat).Last().State.Position.X;
        float sideX = FlightSimulator.CalculateLaunch(rollerThrow, disc, sideSlopeRightDown).Last().State.Position.X;
        Assert.True(sideX > flatX + 0.5f, $"Expected right-sloping hillside to pull roll further +X ({sideX:F1}m vs {flatX:F1}m)");
    }

    [Fact]
    public void RollingOrientation_AlignsDiscUpPerpendicularToTravelDirection()
    {
        var understableDriver = new DiscProperties(speed: 11f, glide: 6f, turn: -3f, fade: 1.5f);
        var rollerThrow = new ThrowParameters(
            releasePosition: new Vector3(0f, 1.5f, 0f),
            aimYawRad: 0f,
            launchAngleRad: 6f * MathF.PI / 180f,
            hyzerAngleRad: -68f * MathF.PI / 180f,
            noseAngleRad: 0f,
            speedMps: 25f,
            spinRateRadPerSec: -95f);

        var full = FlightSimulator.CalculateLaunch(rollerThrow, understableDriver, FlatGroundSurface.Default);
        var rolling = full.Where(p => p.Phase == FlightPhase.Rolling && p.State.Velocity.LengthSquared() > 1f).ToList();
        Assert.NotEmpty(rolling);

        foreach (var pt in rolling.Skip(1).Take(10))
        {
            Vector3 discUp = Vector3.Transform(Vector3.UnitY, pt.State.Orientation);
            Vector3 velDir = Vector3.Normalize(pt.State.Velocity);
            Assert.True(MathF.Abs(Vector3.Dot(discUp, velDir)) < 0.05f,
                $"Expected rolling discUp perpendicular to velocity, dot={Vector3.Dot(discUp, velDir):F4}");
        }
    }
}

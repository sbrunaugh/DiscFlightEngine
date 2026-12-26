using System.Numerics;

namespace DiscFlightEngine
{
    /// <summary>
    /// Deterministic terrain height and normal lookup for airborne touchdown and ground play.
    /// </summary>
    public interface IGroundSurface
    {
        GroundSample Sample(float x, float z);
    }

    /// <summary>
    /// Flat horizontal ground plane at a constant Y height.
    /// </summary>
    public sealed class FlatGroundSurface : IGroundSurface
    {
        public static FlatGroundSurface Default { get; } = new FlatGroundSurface(0f);

        private readonly GroundSample _sample;

        public FlatGroundSurface(float heightY = 0f)
        {
            _sample = new GroundSample(heightY, Vector3.UnitY);
        }

        public GroundSample Sample(float x, float z) => _sample;
    }
}

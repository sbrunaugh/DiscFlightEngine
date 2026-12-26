namespace DiscFlightEngine
{
    /// <summary>
    /// Motion phase of a simulated <see cref="FlightPoint"/>.
    /// </summary>
    public enum FlightPhase
    {
        Airborne = 0,
        Sliding = 1,
        Rolling = 2,
        Settled = 3
    }
}

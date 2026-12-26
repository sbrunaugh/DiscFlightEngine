namespace DiscFlightEngine
{
    /// <summary>
    /// A single sampled point along a simulated disc flight line.
    /// </summary>
    public readonly struct FlightPoint
    {
        /// <summary>Elapsed simulation time in seconds from the start of the simulation call.</summary>
        public float TimeSec { get; }

        /// <summary>Disc state at <see cref="TimeSec"/>.</summary>
        public DiscState State { get; }

        /// <summary>Motion phase at <see cref="TimeSec"/>.</summary>
        public FlightPhase Phase { get; }

        public FlightPoint(float timeSec, DiscState state, FlightPhase phase = FlightPhase.Airborne)
        {
            TimeSec = timeSec;
            State = state;
            Phase = phase;
        }
    }
}

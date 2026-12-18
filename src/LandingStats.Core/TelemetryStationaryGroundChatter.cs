using System;
using System.IO;

namespace LandingStats.Core;

/// <summary>
/// Recognises <c>SIM ON GROUND</c> chatter of an aircraft at rest: a short
/// airborne flag run that starts after the aircraft has stood still for a while
/// and never moves it or lifts it measurably above its last grounded height.
/// Skids and gear at rest can drop their surface contact for a few frames; such
/// a run is not a departure, so its ground return is not a landing contact.
/// </summary>
internal sealed class TelemetryStationaryGroundChatter
{
    /// <summary>Largest ground speed treated as standing still.</summary>
    internal const double MaximumGroundSpeedKnots = 3;

    /// <summary>Largest rise of a chatter run in either height channel, about 3 cm.</summary>
    internal const double MaximumRiseFeet = .1;

    /// <summary>
    /// Rest that must precede chatter. Bounces right after a touchdown keep the
    /// ordinary rule; chatter runs themselves do not interrupt the rest.
    /// </summary>
    internal const double MinimumRestSeconds = 3;

    /// <summary>Height band, in either height channel, within one rest window.</summary>
    internal const double MaximumRestDriftFeet = .25;

    /// <summary>Pitch, bank and heading band within one rest window.</summary>
    internal const double MaximumRestAttitudeDegrees = 4;

    /// <summary>
    /// The rest band is anchored at most this long ago. A helicopter idling on
    /// its skids creeps (recorded: 4 degrees of heading in 15 s) without leaving
    /// rest; motion faster than the band per window ends it. A longer gap between
    /// observations ends the rest too: unobserved time is no evidence of rest.
    /// </summary>
    internal const double RestWindowSeconds = 1;

    // Differences of recorded altitudes carry binary rounding around the limit.
    private const double RoundingFeet = 1e-9;

    private State _state = State.Empty;
    // A same-instant numeric revision replaces the previous delivery, as offline
    // deduplication keeps only the last one: the state before that delivery and
    // its discrete identity are kept, including across checkpoints.
    private State _beforeLast = State.Empty;
    private TelemetrySample? _last;
    // One reused key: a TelemetrySample allocates its channel arrays.
    private readonly TelemetrySample _key = new TelemetrySample();

    /// <summary>Whether the sample replaces the previous delivery at the same instant.</summary>
    public bool IsRevisionOfLast(TelemetrySample sample) =>
        _last != null && TelemetryDeduplicator.SameDiscreteState(_last, sample) &&
        Math.Abs(TelemetryAnalysisFrames.TimeOf(_last) - TelemetryAnalysisFrames.TimeOf(sample)) <= TelemetryDeduplicator.TimeToleranceSeconds;

    /// <summary>Ends any rest at this delivery; a same-instant revision can still undo that.</summary>
    public void Interrupt(TelemetrySample sample)
    {
        Deliver(sample);
        _state = State.Empty;
    }

    private void Deliver(TelemetrySample sample)
    {
        if (IsRevisionOfLast(sample)) _state = _beforeLast;
        _beforeLast = _state;
        _last = Key(_key, sample);
    }

    /// <summary>Observes an active-physics sample. Returns true for the ground sample that ends a chatter run.</summary>
    public bool Observe(TelemetrySample sample)
    {
        var time = TelemetryAnalysisFrames.TimeOf(sample);
        Deliver(sample);
        if (!sample.MotionSimulation)
        {
            _state = State.Empty;
            return false;
        }

        var s = _state;
        if (AnalysisNumericPolicy.IsFinite(s.LastTime) && AnalysisNumericPolicy.IsFinite(time) &&
            (time - s.LastTime > RestWindowSeconds || s.LastTime - time > TelemetryDeduplicator.TimeToleranceSeconds))
            s = State.Empty;
        var pose = new Pose(sample);
        // Legacy 22-column captures have no altitude or heading columns; the
        // parser leaves all three at zero. Missing channels keep the ordinary rule.
        var channels = !(sample.PlaneAltitudeFeet == 0 && sample.GroundAltitudeFeet == 0 && sample.HeadingTrueDegrees == 0);
        var stationary = AnalysisNumericPolicy.IsFinite(time) && pose.Finite && channels &&
            AnalysisNumericPolicy.IsFinite(sample.GroundSpeedKnots) && Math.Abs(sample.GroundSpeedKnots) <= MaximumGroundSpeedKnots;
        var resting = AnalysisNumericPolicy.IsFinite(s.RestStart);
        // Sparse observations can outlive the anchor before one refreshes it;
        // the last grounded pose, itself inside the band, is the newer reference.
        if (resting && time - s.AnchorTime > RestWindowSeconds)
        {
            s.AnchorTime = s.GroundTime;
            s.Rest = s.Ground;
        }
        var chatter = false;
        if (sample.OnGround)
        {
            var settled = stationary && Settled(s, pose);
            chatter = s.Airborne && s.StationaryRun && settled && s.GroundTime - s.RestStart >= MinimumRestSeconds;
            if (!stationary)
            {
                _state = State.Empty;
                return false;
            }
            // A run that moved or rose, a return that rose, or motion beyond the
            // rest band starts a new rest here.
            if (!resting || (s.Airborne && (!s.StationaryRun || !settled)) || !s.Rest.Within(pose))
            {
                s.RestStart = s.AnchorTime = time;
                s.Rest = pose;
            }
            else if (time - s.AnchorTime >= RestWindowSeconds)
            {
                s.AnchorTime = time;
                s.Rest = pose;
            }
            s.GroundTime = time;
            s.Ground = pose;
            s.Airborne = false;
            s.StationaryRun = false;
        }
        else
        {
            if (!s.Airborne)
            {
                s.Airborne = true;
                s.StationaryRun = resting;
            }
            if (s.StationaryRun && (!stationary || !Settled(s, pose))) s.StationaryRun = false;
        }
        s.LastTime = AnalysisNumericPolicy.IsFinite(time) ? time : double.NaN;
        _state = s;
        return chatter;
    }

    public void Reset()
    {
        _state = _beforeLast = State.Empty;
        _last = null;
    }

    public void WriteCheckpoint(BinaryWriter writer)
    {
        Write(writer, _state);
        Write(writer, _beforeLast);
        writer.Write(_last != null);
        if (_last == null) return;
        writer.Write(TelemetryAnalysisFrames.TimeOf(_last)); writer.Write(_last.FlightSegment); writer.Write((int)_last.SimulatorState);
        writer.Write(_last.MotionSimulation); writer.Write(_last.OnGround); writer.Write(_last.AnalysisPauseReposition);
        writer.Write(_last.LatitudeDegrees); writer.Write(_last.LongitudeDegrees); writer.Write(_last.PlaneAltitudeFeet);
        writer.Write(_last.SourceEvidence != null);
        if (_last.SourceEvidence != null) ReplaySourceEvidenceCodec.Write(writer, _last.SourceEvidence);
    }

    public void RestoreCheckpoint(BinaryReader reader, AircraftSourcePolicy policy = default)
    {
        var state = Read(reader);
        var beforeLast = Read(reader);
        TelemetrySample? last = null;
        if (ReadBoolean(reader))
        {
            last = _key;
            last.SimulationTimeSeconds = last.HostElapsedSeconds = reader.ReadDouble(); last.FlightSegment = reader.ReadInt64();
            last.SimulatorState = (TelemetrySimulatorState)reader.ReadInt32();
            last.MotionSimulation = ReadBoolean(reader); last.OnGround = ReadBoolean(reader); last.AnalysisPauseReposition = ReadBoolean(reader);
            last.LatitudeDegrees = reader.ReadDouble(); last.LongitudeDegrees = reader.ReadDouble(); last.PlaneAltitudeFeet = reader.ReadDouble();
            last.SourceEvidence = ReadBoolean(reader) ? policy.Apply(ReplaySourceEvidenceCodec.Read(reader)) : null;
            if (double.IsInfinity(last.SimulationTimeSeconds) || last.FlightSegment < 0 || !Enum.IsDefined(typeof(TelemetrySimulatorState), last.SimulatorState))
                throw new InvalidDataException("Invalid stationary ground-chatter revision boundary.");
        }
        _state = state;
        _beforeLast = beforeLast;
        _last = last;
    }

    private static TelemetrySample Key(TelemetrySample key, TelemetrySample sample)
    {
        key.SimulationTimeSeconds = key.HostElapsedSeconds = TelemetryAnalysisFrames.TimeOf(sample);
        key.FlightSegment = sample.FlightSegment; key.SimulatorState = sample.SimulatorState; key.MotionSimulation = sample.MotionSimulation;
        key.OnGround = sample.OnGround; key.AnalysisPauseReposition = sample.AnalysisPauseReposition; key.LatitudeDegrees = sample.LatitudeDegrees;
        key.LongitudeDegrees = sample.LongitudeDegrees; key.PlaneAltitudeFeet = sample.PlaneAltitudeFeet; key.SourceEvidence = sample.SourceEvidence;
        return key;
    }

    private static void Write(BinaryWriter writer, State s)
    {
        writer.Write(s.RestStart);
        writer.Write(s.AnchorTime);
        s.Rest.Write(writer);
        writer.Write(s.GroundTime);
        s.Ground.Write(writer);
        writer.Write(s.Airborne);
        writer.Write(s.StationaryRun);
        writer.Write(s.LastTime);
    }

    private static State Read(BinaryReader reader)
    {
        var s = State.Empty;
        s.RestStart = reader.ReadDouble();
        s.AnchorTime = reader.ReadDouble();
        s.Rest = Pose.Read(reader);
        s.GroundTime = reader.ReadDouble();
        s.Ground = Pose.Read(reader);
        s.Airborne = ReadBoolean(reader);
        s.StationaryRun = ReadBoolean(reader);
        s.LastTime = reader.ReadDouble();
        var known = AnalysisNumericPolicy.IsFinite(s.GroundTime);
        var observed = AnalysisNumericPolicy.IsFinite(s.LastTime);
        if (AnalysisNumericPolicy.IsFinite(s.RestStart) != known || AnalysisNumericPolicy.IsFinite(s.AnchorTime) != known ||
            (known && (s.RestStart > s.AnchorTime || s.AnchorTime > s.GroundTime || !s.Rest.Finite || !s.Ground.Finite || !observed || s.GroundTime > s.LastTime)) ||
            (!known && (s.Rest.Any || s.Ground.Any)) || (s.StationaryRun && (!s.Airborne || !known)) || (!observed && s.Airborne) ||
            double.IsInfinity(s.LastTime))
            throw new InvalidDataException("Invalid stationary ground-chatter checkpoint.");
        return s;
    }

    private static bool Settled(State s, Pose pose) =>
        pose.Height - s.Ground.Height <= MaximumRiseFeet + RoundingFeet &&
        pose.Agl - s.Ground.Agl <= MaximumRiseFeet + RoundingFeet && s.Rest.Within(pose);

    private static bool ReadBoolean(BinaryReader reader)
    {
        var value = reader.ReadByte();
        if (value > 1) throw new InvalidDataException("Invalid stationary ground-chatter flag.");
        return value != 0;
    }

    private struct State
    {
        public double RestStart, AnchorTime, GroundTime, LastTime;
        public Pose Rest, Ground;
        public bool Airborne, StationaryRun;

        public static State Empty => new State
        {
            RestStart = double.NaN, AnchorTime = double.NaN, GroundTime = double.NaN, LastTime = double.NaN,
        };
    }

    private readonly struct Pose
    {
        public Pose(TelemetrySample sample)
            : this(sample.PlaneAltitudeFeet - sample.GroundAltitudeFeet, sample.AboveGroundLevelFeet,
                sample.PitchDegrees, sample.BankDegrees, sample.HeadingTrueDegrees)
        {
        }

        private Pose(double height, double agl, double pitch, double bank, double heading)
        {
            Height = height; Agl = agl; Pitch = pitch; Bank = bank; Heading = heading;
            Any = true;
        }

        public double Height { get; }
        public double Agl { get; }
        public double Pitch { get; }
        public double Bank { get; }
        public double Heading { get; }
        public bool Any { get; }

        public bool Finite => Any && AnalysisNumericPolicy.IsFinite(Height) && AnalysisNumericPolicy.IsFinite(Agl) &&
            AnalysisNumericPolicy.IsFinite(Pitch) && AnalysisNumericPolicy.IsFinite(Bank) && AnalysisNumericPolicy.IsFinite(Heading);

        public bool Within(Pose other) =>
            Math.Abs(other.Height - Height) <= MaximumRestDriftFeet && Math.Abs(other.Agl - Agl) <= MaximumRestDriftFeet &&
            Math.Abs(other.Pitch - Pitch) <= MaximumRestAttitudeDegrees && Math.Abs(other.Bank - Bank) <= MaximumRestAttitudeDegrees &&
            Math.Abs(Math.IEEERemainder(other.Heading - Heading, 360)) <= MaximumRestAttitudeDegrees;

        public void Write(BinaryWriter writer)
        {
            writer.Write(Any);
            if (!Any) return;
            writer.Write(Height); writer.Write(Agl); writer.Write(Pitch); writer.Write(Bank); writer.Write(Heading);
        }

        public static Pose Read(BinaryReader reader)
        {
            var any = ReadBoolean(reader);
            return any ? new Pose(reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble()) : default;
        }
    }
}

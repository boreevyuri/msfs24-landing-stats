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

    private State _state = State.Empty;
    // A same-instant numeric revision replaces the previous delivery, as offline
    // deduplication keeps only the last one. Live-only: a checkpoint restores
    // the state after the last delivery, and the next delivery starts afresh.
    private State _beforeLast = State.Empty;
    private TelemetrySample? _last;

    /// <summary>Observes an active-physics sample. Returns true for the ground sample that ends a chatter run.</summary>
    public bool Observe(TelemetrySample sample)
    {
        var time = TelemetryAnalysisFrames.TimeOf(sample);
        if (_last != null && TelemetryDeduplicator.SameDiscreteState(_last, sample) &&
            Math.Abs(TelemetryAnalysisFrames.TimeOf(_last) - time) <= TelemetryDeduplicator.TimeToleranceSeconds)
            _state = _beforeLast;
        _beforeLast = _state;
        _last = sample;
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
        var s = _state;
        writer.Write(s.RestStart);
        writer.Write(s.AnchorTime);
        s.Rest.Write(writer);
        writer.Write(s.GroundTime);
        s.Ground.Write(writer);
        writer.Write(s.Airborne);
        writer.Write(s.StationaryRun);
        writer.Write(s.LastTime);
    }

    public void RestoreCheckpoint(BinaryReader reader)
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
        _state = _beforeLast = s;
        _last = null;
    }

    private static bool Settled(State s, Pose pose) =>
        pose.Height - s.Ground.Height <= MaximumRiseFeet && pose.Agl - s.Ground.Agl <= MaximumRiseFeet && s.Rest.Within(pose);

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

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
    /// rest; motion faster than the band per window ends it.
    /// </summary>
    internal const double RestWindowSeconds = 1;

    private double _restStart = double.NaN;
    private double _anchorTime = double.NaN;
    private Pose _rest;
    private double _groundTime = double.NaN;
    private Pose _ground;
    private bool _airborne;
    private bool _stationaryRun;

    /// <summary>Observes an active-physics sample. Returns true for the ground sample that ends a chatter run.</summary>
    public bool Observe(TelemetrySample sample)
    {
        if (!sample.MotionSimulation)
        {
            Reset();
            return false;
        }

        var time = TelemetryAnalysisFrames.TimeOf(sample);
        var pose = new Pose(sample);
        var stationary = AnalysisNumericPolicy.IsFinite(time) && pose.Finite &&
            AnalysisNumericPolicy.IsFinite(sample.GroundSpeedKnots) && Math.Abs(sample.GroundSpeedKnots) <= MaximumGroundSpeedKnots;
        var resting = AnalysisNumericPolicy.IsFinite(_restStart);
        if (sample.OnGround)
        {
            var chatter = _airborne && _stationaryRun && stationary && Settled(pose) &&
                _groundTime - _restStart >= MinimumRestSeconds;
            if (!stationary)
            {
                Reset();
                return false;
            }
            // A run that moved or rose, or motion beyond the rest band, starts a new rest here.
            if (!resting || (_airborne && !_stationaryRun) || !_rest.Within(pose))
            {
                _restStart = _anchorTime = time;
                _rest = pose;
            }
            else if (time - _anchorTime >= RestWindowSeconds)
            {
                _anchorTime = time;
                _rest = pose;
            }
            _groundTime = time;
            _ground = pose;
            _airborne = false;
            _stationaryRun = false;
            return chatter;
        }

        if (!_airborne)
        {
            _airborne = true;
            _stationaryRun = resting;
        }
        if (_stationaryRun && (!stationary || !Settled(pose))) _stationaryRun = false;
        return false;
    }

    public void Reset()
    {
        _restStart = _anchorTime = _groundTime = double.NaN;
        _rest = _ground = default;
        _airborne = false;
        _stationaryRun = false;
    }

    public void WriteCheckpoint(BinaryWriter writer)
    {
        writer.Write(_restStart);
        writer.Write(_anchorTime);
        _rest.Write(writer);
        writer.Write(_groundTime);
        _ground.Write(writer);
        writer.Write(_airborne);
        writer.Write(_stationaryRun);
    }

    public void RestoreCheckpoint(BinaryReader reader)
    {
        var restStart = reader.ReadDouble();
        var anchorTime = reader.ReadDouble();
        var rest = Pose.Read(reader);
        var groundTime = reader.ReadDouble();
        var ground = Pose.Read(reader);
        var airborne = ReadBoolean(reader);
        var stationaryRun = ReadBoolean(reader);
        var known = AnalysisNumericPolicy.IsFinite(groundTime);
        if (AnalysisNumericPolicy.IsFinite(restStart) != known || AnalysisNumericPolicy.IsFinite(anchorTime) != known ||
            (known && (restStart > anchorTime || anchorTime > groundTime || !rest.Finite || !ground.Finite)) ||
            (!known && (rest.Any || ground.Any)) || (stationaryRun && (!airborne || !known)))
            throw new InvalidDataException("Invalid stationary ground-chatter checkpoint.");
        _restStart = restStart;
        _anchorTime = anchorTime;
        _rest = rest;
        _groundTime = groundTime;
        _ground = ground;
        _airborne = airborne;
        _stationaryRun = stationaryRun;
    }

    private bool Settled(Pose pose) =>
        pose.Height - _ground.Height <= MaximumRiseFeet && pose.Agl - _ground.Agl <= MaximumRiseFeet && _rest.Within(pose);

    private static bool ReadBoolean(BinaryReader reader)
    {
        var value = reader.ReadByte();
        if (value > 1) throw new InvalidDataException("Invalid stationary ground-chatter flag.");
        return value != 0;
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

using System;
using System.IO;

namespace LandingStats.Core;

/// <summary>A contact requires airborne evidence in the same uninterrupted physics segment.</summary>
public sealed class TelemetryContactContinuity
{
    private bool _airborne;
    private readonly TelemetryGroundDeparture _groundDeparture = new TelemetryGroundDeparture();
    private readonly TelemetryPauseContinuity _pauseContinuity = new TelemetryPauseContinuity();
    private readonly TelemetryStationaryGroundChatter _groundChatter = new TelemetryStationaryGroundChatter();
    private bool _requiresReleasedInterval;
    private ReplaySourceEvidence? _blockedSource;
    private ReplaySourceEvidence? _releasedAirSource;
    private double _releasedAirTime = double.NaN;
    private long _releasedAirSegment;
    // The last delivery was a ground return rejected as chatter. Its airborne
    // witness stands until a same-instant revision of that return is decided.
    private bool _chatterReturn;
    private const string ChatterCode = "stationary_ground_chatter_rejected";
    private const string ChatterReason = "The ground flag dropped while the aircraft stood still and never rose measurably above its grounded height; this is not a departure, so its return is not a landing contact.";

    public string RejectionCode { get; private set; } = "physics_discontinuity_rejected";
    public string RejectionReason { get; private set; } = "Ground transition has no airborne evidence in the current active-physics segment.";
    internal bool GroundMeasurementBlocked { get; private set; }
    /// <summary>The last observed sample ended stationary ground-flag chatter rather than a flight.</summary>
    public bool RejectedStationaryChatter { get; private set; }

    /// <summary>Ground displacement or pose replacement invalidates the previous rollout.</summary>
    public bool RolloutInterrupted => GroundMeasurementBlocked || _pauseContinuity.StartsNewMotion;

    public bool Observe(TelemetrySample sample)
    {
        GroundMeasurementBlocked = false;
        RejectedStationaryChatter = false;
        RejectionCode = "physics_discontinuity_rejected";
        RejectionReason = "Ground transition has no airborne evidence in the current active-physics segment.";
        var revisedChatterReturn = _chatterReturn && _groundChatter.IsRevisionOfLast(sample);
        _chatterReturn = false;
        _pauseContinuity.Observe(sample);
        if (_pauseContinuity.StartsNewMotion)
        {
            _groundDeparture.Reset();
            ResetAirborneWitness();
        }
        if (TelemetryContactPhysics.IsBlocked(sample))
        {
            _requiresReleasedInterval = true;
            _blockedSource = sample.SourceEvidence;
            Reset();
            RejectionCode = "source_controlled_contact_rejected";
            RejectionReason = "A blocking freeze, slew or SDK replay cannot establish an airborne witness or touchdown.";
            return false;
        }
        if (sample.SimulatorState == TelemetrySimulatorState.Paused) return false;
        var groundDepartureRejected = _groundDeparture.Observe(sample);
        GroundMeasurementBlocked = groundDepartureRejected || _groundDeparture.HasPendingGroundReplacement;
        if (_pauseContinuity.RequiresAirborneInterval)
        {
            ResetAirborneWitness();
            RejectionCode = "pause_reposition_airborne_interval_required";
            RejectionReason = "Grounded pose changed across a confirmed pause; require an airborne interval entirely in resumed physics before accepting a contact.";
            return false;
        }
        if (_requiresReleasedInterval)
        {
            RejectionCode = "source_release_airborne_interval_required";
            RejectionReason = "After external physics control, require an airborne interval with both endpoints in freshly released physics; retain the unverified transition as diagnostics.";
            var evidence = sample.SourceEvidence;
            var time = TelemetryAnalysisFrames.TimeOf(sample);
            var fresh = TelemetryContactPhysics.IsFreshReleased(sample) &&
                (_blockedSource == null || !evidence!.SameSource(_blockedSource) || evidence.ObservedQpc > _blockedSource.ObservedQpc);
            if (!fresh || !sample.MotionSimulation ||
                sample.SimulatorState == TelemetrySimulatorState.Paused || sample.SimulatorState == TelemetrySimulatorState.Inactive ||
                !AnalysisNumericPolicy.IsFinite(time))
            {
                Reset();
                return false;
            }
            // Released physics is real motion: it can establish rest for the
            // stationary-chatter rule before the first airborne interval.
            var releasedChatter = _groundChatter.Observe(sample);
            if (sample.OnGround)
            {
                if (releasedChatter)
                {
                    RejectedStationaryChatter = true;
                    RejectionCode = ChatterCode;
                    RejectionReason = ChatterReason;
                }
                // Released ground observations cannot establish an airborne
                // interval, but they do support the next departure's motion.
                ResetAirborneWitness(resetChatter: false);
                return false;
            }
            // The first released airborne point starts an interval. Its preceding
            // endpoint can still belong to frozen/buffered physics. Only a later
            // distinct point proves an interval wholly after the interruption.
            // This adds no speed, height or minimum elapsed-time requirement.
            var interval = _releasedAirSource != null && evidence!.SameSource(_releasedAirSource) &&
                evidence.FrameQpc > _releasedAirSource.FrameQpc && time > _releasedAirTime &&
                sample.FlightSegment == _releasedAirSegment;
            _releasedAirSource = evidence;
            _releasedAirTime = time;
            _releasedAirSegment = sample.FlightSegment;
            _airborne = interval && !groundDepartureRejected;
            if (interval)
            {
                _requiresReleasedInterval = false;
                _blockedSource = _releasedAirSource = null;
                _releasedAirTime = double.NaN;
                _releasedAirSegment = 0;
            }
            return false;
        }
        if (groundDepartureRejected)
        {
            _airborne = false;
            // A same-instant revision can still reverse this rejection.
            _groundChatter.Interrupt(sample);
            RejectionCode = "ground_reposition_contact_rejected";
            RejectionReason = "Ground-origin motion exceeded the displacement or rotation supported by observed velocities and local channel mismatch; settling cannot establish a landing.";
            return false;
        }
        if (revisedChatterReturn) _airborne = true;
        var chatter = _groundChatter.Observe(sample);
        var contact = _airborne && sample.MotionSimulation && sample.OnGround;
        if (contact && chatter)
        {
            contact = false;
            _chatterReturn = true;
            RejectedStationaryChatter = true;
            RejectionCode = ChatterCode;
            RejectionReason = ChatterReason;
        }
        _airborne = sample.MotionSimulation && !sample.OnGround;
        return contact;
    }

    public void Reset()
    {
        _groundDeparture.ResetHistory();
        _pauseContinuity.ResetContext();
        ResetAirborneWitness();
    }

    private void ResetAirborneWitness(bool resetChatter = true)
    {
        _airborne = false;
        _chatterReturn = false;
        if (resetChatter) _groundChatter.Reset();
        _releasedAirSource = null;
        _releasedAirTime = double.NaN;
        _releasedAirSegment = 0;
    }
    public bool HasAirborneWitness => _airborne;
    public void RestoreAirborneWitness(bool airborne) => _airborne = airborne;

    /// <summary>Limit provisional ground-motion evidence to observations retained for a future capture.</summary>
    public void RestrictCumulativeGroundHistory(double firstRetainedAnalysisTime) =>
        _groundDeparture.RestrictCumulativeHistory(firstRetainedAnalysisTime);

    public void WriteGroundCheckpoint(BinaryWriter writer) => _groundDeparture.WriteCheckpoint(writer);
    public void WriteChatterCheckpoint(BinaryWriter writer)
    {
        _groundChatter.WriteCheckpoint(writer);
        writer.Write(_chatterReturn);
    }

    public void RestoreChatterCheckpoint(BinaryReader reader, AircraftSourcePolicy policy = default)
    {
        _groundChatter.RestoreCheckpoint(reader, policy);
        var value = reader.ReadByte();
        if (value > 1 || (value == 1 && _airborne)) throw new InvalidDataException("Invalid stationary-chatter return checkpoint.");
        _chatterReturn = value == 1;
    }
    public void WritePauseCheckpoint(BinaryWriter writer) => _pauseContinuity.WriteCheckpoint(writer);
    public void RestorePauseCheckpoint(BinaryReader reader) => _pauseContinuity.RestoreCheckpoint(reader);
    public void WriteGroundRevisionCheckpoint(BinaryWriter writer) => _groundDeparture.WriteRevisionCheckpoint(writer);
    public void RestoreGroundRevisionCheckpoint(BinaryReader reader, AircraftSourcePolicy policy = default) =>
        _groundDeparture.RestoreRevisionCheckpoint(reader, policy);
    public void WriteCumulativeCheckpoint(BinaryWriter writer) => _groundDeparture.WriteCumulativeCheckpoint(writer);
    public void RestoreCumulativeCheckpoint(BinaryReader reader) => _groundDeparture.RestoreCumulativeCheckpoint(reader);
    public void RestoreGroundCheckpoint(BinaryReader reader)
    {
        _groundDeparture.RestoreCheckpoint(reader);
        if (_airborne && _groundDeparture.HasUnverifiedAirborneRun)
            throw new InvalidDataException("An unverified ground departure cannot have an airborne contact witness.");
    }

    public void WriteSourceCheckpoint(BinaryWriter writer)
    {
        writer.Write(_requiresReleasedInterval);
        writer.Write(_blockedSource != null);
        if (_blockedSource != null) ReplaySourceEvidenceCodec.Write(writer, _blockedSource);
        writer.Write(_releasedAirSource != null);
        if (_releasedAirSource != null)
        {
            ReplaySourceEvidenceCodec.Write(writer, _releasedAirSource);
            writer.Write(_releasedAirTime);
            writer.Write(_releasedAirSegment);
        }
    }

    public void RestoreSourceCheckpoint(BinaryReader reader, AircraftSourcePolicy policy = default)
    {
        _requiresReleasedInterval = ReadBoolean(reader);
        _blockedSource = ReadBoolean(reader) ? ReplaySourceEvidenceCodec.Read(reader) : null;
        _releasedAirSource = ReadBoolean(reader) ? policy.Apply(ReplaySourceEvidenceCodec.Read(reader)) : null;
        _releasedAirTime = _releasedAirSource != null ? reader.ReadDouble() : double.NaN;
        _releasedAirSegment = _releasedAirSource != null ? reader.ReadInt64() : 0;
        if (_requiresReleasedInterval != (_blockedSource != null) || (_requiresReleasedInterval && _airborne) ||
            (_releasedAirSource != null && (!_requiresReleasedInterval || !TelemetryContactPhysics.IsFreshReleased(_releasedAirSource) ||
                !AnalysisNumericPolicy.IsFinite(_releasedAirTime) || _releasedAirSegment < 0)))
            throw new InvalidDataException("Invalid contact source-continuity checkpoint.");
    }

    private static bool ReadBoolean(BinaryReader reader)
    {
        var value = reader.ReadByte();
        if (value > 1) throw new InvalidDataException("Invalid contact source-continuity flag.");
        return value != 0;
    }
}

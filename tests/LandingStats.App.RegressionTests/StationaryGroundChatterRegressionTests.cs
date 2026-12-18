using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using LandingStats.App.Telemetry;
using LandingStats.Core;

namespace LandingStats.App.RegressionTests;

/// <summary>
/// A parked helicopter's skid flag can drop for one to three frames without
/// any rise (recorded Cabri G2: up to 56 "contacts" per minute at 0.1-0.5 kt,
/// at most 0.06 ft above the grounded height, G = 1.00). Such chatter is not a
/// landing, while physical bounces and rollout transitions remain contacts.
/// </summary>
internal static class StationaryGroundChatterRegressionTests
{
    private const double GroundHeight = 4.1;

    public static void RunAll()
    {
        RecordedSkidChatterIsNotAContact();
        ThresholdsAreInclusiveAndNarrow();
        RolloutTransitionsAndPhysicalBouncesRemainContacts();
        SettlingRightAfterTouchdownKeepsTheOrdinaryRule();
        MissingChannelsKeepTheOrdinaryRule();
        VerticalLandingIsKeptAndItsChatterIsNot();
        LiveRecorderNeitherCapturesNorExtendsForChatter();
        CheckpointsPreserveAPendingChatterRun();
        RestSurvivesPreRollRestriction();
        MotionOnTheGroundRestartsTheRest();
        PreRollStartsAfterRejectedChatter();
        SameInstantRevisionsFollowTheLastDelivery();
        RestAccumulatesAfterSourceRelease();
        RisingReturnRestartsTheRest();
        ObservationGapsEndTheRest();
        LegacyCaptureWithoutHeightKeepsTheOrdinaryRule();
        ChatterLeavesARecoveryHandoffPending();
        RevisedReturnFollowsTheLastDelivery();
        RevisionContextSurvivesCheckpoints();
        DepartureRejectionRevisionKeepsTheRest();
        SingleFrameChatterAfterSourceRelease();
        RecoveryEvidenceBeforeChatterRemains();
        ChatterIsNotDiagnosticFlightEvidence();
    }

    private static void RevisedReturnFollowsTheLastDelivery()
    {
        // The return is first delivered at rest, then revised at the same
        // instant: the last delivery decides, live as offline.
        foreach (var (first, last, contacts) in new[] { (.3, 4d, 1), (4d, .3, 0) })
        {
            var run = Chatter(4, 2, .02).ToArray();
            var ground = run[run.Length - 1];
            ground.GroundSpeedKnots = first;
            var revised = Frame(ground.SimulationTimeSeconds, true, 0, last);
            var samples = Parked(0, 4).Concat(run).Concat(new[] { revised }).ToArray();
            var offline = Count(TelemetryDeduplicator.Deduplicate(samples));
            Check(offline == contacts && (contacts == 0 || Count(samples) == 1),
                $"A {first} kt return revised to {last} kt lost the contact the last delivery supports.");
        }
        // The recorder keeps the run before that contact in the capture.
        var harness = new ReplayRecordingRegressionTests.Harness();
        var second = Chatter(8, 2, .02).ToArray();
        var corrected = Frame(second[second.Length - 1].SimulationTimeSeconds, true, 0, 4);
        foreach (var sample in Parked(0, 4).Concat(Chatter(4, 2, .02)).Concat(Parked(4.1, 8)).Concat(second).Concat(new[] { corrected }))
            harness.Feed(sample);
        foreach (var sample in Parked(8.1, 30)) harness.Feed(sample);
        harness.Coordinator.Stop();
        Check(harness.Captures.Count == 1 && harness.Captures[0].Samples[0].SimulationTimeSeconds < 8,
            "A revised chatter return kept its own capture boundary and dropped the run before the contact.");
    }

    private static void RevisionContextSurvivesCheckpoints()
    {
        var run = Chatter(4, 2, .02).ToArray();
        var revised = Frame(run[0].SimulationTimeSeconds, false, .01, .3);
        revised.VelocityWorldYFps = run[0].VelocityWorldYFps;
        run[0].GroundSpeedKnots = 4;
        var rule = new TelemetryStationaryGroundChatter();
        foreach (var sample in Parked(0, 4).Concat(new[] { run[0] })) rule.Observe(sample);
        using var stream = new MemoryStream();
        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true)) rule.WriteCheckpoint(writer);
        stream.Position = 0;
        var restored = new TelemetryStationaryGroundChatter();
        using (var reader = new BinaryReader(stream)) restored.RestoreCheckpoint(reader);
        Check(new[] { revised }.Concat(run.Skip(1)).Count(sample => restored.Observe(sample)) == 1,
            "A restored detector decided a same-instant revision on the superseded delivery.");
    }

    private static void DepartureRejectionRevisionKeepsTheRest()
    {
        // An unsupported altitude jump on the first airborne delivery, revised
        // at the same instant to a chatter-sized rise.
        var run = Chatter(4, 2, .02).ToArray();
        var jump = Frame(run[0].SimulationTimeSeconds, false, 60, .3);
        jump.VelocityWorldYFps = 0;
        var samples = Parked(0, 4).Concat(new[] { jump }).Concat(run).ToArray();
        Check(Count(samples) == Count(TelemetryDeduplicator.Deduplicate(samples)),
            "A revised departure rejection made live detection disagree with deduplicated analysis.");
    }

    private static void SingleFrameChatterAfterSourceRelease()
    {
        var index = 0;
        TelemetrySample Observed(TelemetrySample sample, int mask)
        { sample.SourceEvidence = ReplaySourceCoreRegressionTests.Evidence(observed: 1000 + 10 * index, frame: 1100 + 10 * index, mask: mask); index++; return sample; }
        var samples = Parked(0, 1).Select(sample => Observed(sample, 7))
            .Concat(Parked(1, 5).Concat(Chatter(5, 1, .02)).Select(sample => Observed(sample, 0))).ToArray();
        var continuity = new TelemetryContactContinuity();
        foreach (var sample in samples) continuity.Observe(sample);
        Check(continuity.RejectedStationaryChatter && continuity.RejectionCode == "stationary_ground_chatter_rejected",
            "One-frame chatter after a source release was reported as an unverified flight.");
    }

    private static void RecoveryEvidenceBeforeChatterRemains()
    {
        // Settled after recovery, then chatter, then at once a genuine hop.
        var harness = new ReplayRecordingRegressionTests.Harness();
        harness.Coordinator.HandleFlowEvent(SimulatorFlowEvent.BACK_ON_TRACK_START);
        harness.Coordinator.HandleFlowEvent(SimulatorFlowEvent.BACK_ON_TRACK_DONE);
        foreach (var sample in Parked(0, 4).Concat(Chatter(4, 2, .02))) harness.Feed(sample);
        for (var i = 1; i <= 14; i++)
        {
            var rise = i <= 7 ? i * .15 : (14 - i) * .15;
            var hop = Frame(4.051 + i * .017, i == 14, rise, .3);
            hop.VelocityWorldYFps = hop.VerticalSpeedFps = i <= 7 ? 9 : -9;
            harness.Feed(hop);
        }
        foreach (var sample in Parked(4.3, 25)) harness.Feed(sample);
        harness.Coordinator.Stop();
        Check(harness.Captures.Any(c => !c.IsDiagnosticOnly),
            "Trimming the chatter removed the recovery settling evidence before a genuine hop.");
    }

    private static void ChatterIsNotDiagnosticFlightEvidence()
    {
        var harness = new ReplayRecordingRegressionTests.Harness();
        foreach (var sample in Parked(0, 4).Concat(Chatter(4, 2, .02)).Concat(Parked(4.1, 6))) harness.Feed(sample);
        var frozen = Frame(6, false, 0, .3);
        frozen.MotionSimulation = false;
        harness.Feed(frozen);
        foreach (var sample in Parked(6.02, 25)) harness.Feed(sample);
        harness.Coordinator.Stop();
        Check(harness.Captures.Count == 0, "Rejected chatter qualified a later transition for a diagnostic capture.");
    }

    private static void PreRollStartsAfterRejectedChatter()
    {
        // A descending chatter frame opens a capture that its return discards.
        // A short hop later starts a real capture whose 15 s pre-roll still holds
        // that chatter but only 1.5 s of the rest before it.
        var harness = new ReplayRecordingRegressionTests.Harness();
        foreach (var sample in Parked(0, 4).Concat(Chatter(4, 2, .02, descending: true)).Concat(Parked(4.1, 14))) harness.Feed(sample);
        Check(!harness.Coordinator.IsRecording && harness.Captures.Count == 0, "Chatter left a capture open or saved one.");
        for (var time = 14.02; time < 17 - 1e-9; time += .02)
        {
            var lift = Frame(time, false, (time - 14) * 10, 0);
            lift.VelocityWorldYFps = lift.VerticalSpeedFps = 10;
            harness.Feed(lift);
        }
        foreach (var sample in Descent(17, 18).Concat(Parked(18, 40))) harness.Feed(sample);
        harness.Coordinator.Stop();
        var landing = harness.Captures.Single(c => !c.IsDiagnosticOnly).Samples;
        Check(landing[0].SimulationTimeSeconds > 4.05 && landing[0].SimulationTimeSeconds < 5,
            "The capture copied pre-roll up to the rejected chatter, or dropped history after it.");
        Check(TouchdownAnalysis.Analyze(landing).Count == 1, "Stored analysis turned rejected chatter into a landing contact.");
    }

    private static void SameInstantRevisionsFollowTheLastDelivery()
    {
        // Offline deduplication keeps the last delivery of one instant; live
        // detection must decide on that same observation.
        foreach (var (first, last, contacts) in new[] { (4d, .3, 0), (.3, 4d, 1) })
        {
            var run = Chatter(4, 2, .02).ToArray();
            var revised = Frame(run[0].SimulationTimeSeconds, false, .02, first);
            revised.VelocityWorldYFps = run[0].VelocityWorldYFps;
            run[0].GroundSpeedKnots = last;
            var samples = Parked(0, 4).Concat(new[] { revised }).Concat(run).ToArray();
            Check(Count(samples) == contacts && Count(TelemetryDeduplicator.Deduplicate(samples)) == contacts,
                $"A {first} kt delivery revised to {last} kt at the same instant was decided on the superseded value.");
        }
    }

    private static void RestAccumulatesAfterSourceRelease()
    {
        // A freeze ends; released physics then rests on the ground before chatter.
        var index = 0;
        TelemetrySample Observed(TelemetrySample sample, int mask)
        { sample.SourceEvidence = ReplaySourceCoreRegressionTests.Evidence(observed: 1000 + 10 * index, frame: 1100 + 10 * index, mask: mask); index++; return sample; }
        var frozen = Parked(0, 1).Select(sample => Observed(sample, 7));
        var released = Parked(1, 5).Concat(Chatter(5, 2, .02)).Concat(Parked(5.1, 6)).Select(sample => Observed(sample, 0));
        Check(Count(frozen.Concat(released).ToArray()) == 0, "Released physics at rest did not establish the rest for chatter.");
        var early = Parked(0, 1).Select(sample => Observed(sample, 7))
            .Concat(Parked(1, 2).Concat(Chatter(2, 2, .02)).Select(sample => Observed(sample, 0))).ToArray();
        Check(Count(early) == 1, "Frozen samples counted as rest.");
    }

    private static void RisingReturnRestartsTheRest()
    {
        // The return lands 0.15 ft higher: a contact, and the next small run
        // right after it is a bounce, not chatter of the earlier rest.
        var run = Chatter(4, 2, .02).ToArray();
        run[run.Length - 1].PlaneAltitudeFeet += .15; run[run.Length - 1].AboveGroundLevelFeet += .15;
        Check(Count(Parked(0, 4).Concat(run).Concat(Chatter(4.2, 2, .17)).ToArray()) == 2,
            "A return that rose inherited the previous rest and suppressed the following bounce.");
    }

    private static void ObservationGapsEndTheRest()
    {
        var sparse = new[] { Frame(0, true, 0, .3), Frame(4, true, 0, .3) }.Concat(Chatter(4, 2, .02)).ToArray();
        Check(Count(sparse) == 1, "Unobserved time counted as rest.");
        var gap = Parked(0, 2).Concat(Parked(3.5, 5)).Concat(Chatter(5, 2, .02)).ToArray();
        Check(Count(gap) == 1, "Rest continued across a telemetry gap.");
    }

    private static void LegacyCaptureWithoutHeightKeepsTheOrdinaryRule()
    {
        // The 22-column legacy CSV has no altitude or heading columns: zero.
        var samples = Parked(0, 4).Concat(Chatter(4, 2, .02)).ToArray();
        foreach (var sample in samples) sample.PlaneAltitudeFeet = sample.GroundAltitudeFeet = sample.HeadingTrueDegrees = 0;
        Check(Count(samples) == 1, "Absent legacy height channels were treated as stationary evidence.");
    }

    private static void ChatterLeavesARecoveryHandoffPending()
    {
        var harness = new ReplayRecordingRegressionTests.Harness();
        harness.Coordinator.HandleFlowEvent(SimulatorFlowEvent.BACK_ON_TRACK_START);
        harness.Coordinator.HandleFlowEvent(SimulatorFlowEvent.BACK_ON_TRACK_DONE);
        foreach (var sample in Parked(0, 4)) harness.Feed(sample);
        for (var second = 4; second < 10; second++)
            foreach (var sample in Chatter(second, 2, .02).Concat(Parked(second + .1, second + 1))) harness.Feed(sample);
        Check((bool)RecorderTestAccess.Get(harness.Coordinator, "_awaitingRecoveryFlight")!,
            "Chatter consumed the pending aircraft-recovery handoff.");
        harness.Coordinator.Stop();
        Check(harness.Captures.Count == 0, "Chatter after an aircraft recovery reset the rest and produced captures.");
    }

    private static void RecordedSkidChatterIsNotAContact()
    {
        var samples = Parked(0, 4).Concat(Chatter(4, airborneFrames: 1, rise: .001))
            .Concat(Parked(4.1, 4.3)).Concat(Chatter(4.3, airborneFrames: 3, rise: .06, groundSpeed: .5)).Concat(Parked(4.4, 5)).ToArray();
        var before = samples.Select(TelemetryCsv.Format).ToArray();
        Check(Count(samples) == 0, "Stationary skid chatter became a landing contact.");
        var journal = new TelemetryDecisionJournal();
        Check(TouchdownAnalysis.Analyze(samples, new TouchdownAnalysisOptions { DecisionJournal = journal }).Count == 0,
            "Stored analysis accepted stationary chatter.");
        Check(journal.Snapshot().Entries.Count(entry => entry.Code == "stationary_ground_chatter_rejected") == 2,
            "Each rejected chatter return lacks its diagnostic reason.");
        Check(before.SequenceEqual(samples.Select(TelemetryCsv.Format)), "Chatter rejection mutated raw telemetry.");
    }

    private static void ThresholdsAreInclusiveAndNarrow()
    {
        Check(Count(Parked(0, 4).Concat(Chatter(4, 2, TelemetryStationaryGroundChatter.MaximumRiseFeet - .001))) == 0,
            "A rise just below the chatter limit became a contact.");
        Check(Count(Parked(0, 4).Concat(Chatter(4, 2, TelemetryStationaryGroundChatter.MaximumRiseFeet + .01))) == 1,
            "A measurable rise was treated as chatter.");
        var limit = TelemetryStationaryGroundChatter.MaximumGroundSpeedKnots;
        Check(Count(Parked(0, 4, limit).Concat(Chatter(4, 2, .01, limit))) == 0, "Ground speed at the limit was not stationary.");
        for (var moving = 0; moving < 3; moving++)
        {
            var samples = Parked(0, 4).Concat(Chatter(4, 2, .01)).ToArray();
            // Grounded reference, airborne run or touchdown above the limit.
            var index = moving == 0 ? Array.FindLastIndex(samples, s => s.OnGround && s.SimulationTimeSeconds < 4.01) :
                moving == 1 ? Array.FindIndex(samples, s => !s.OnGround) : samples.Length - 1;
            samples[index].GroundSpeedKnots = limit + .1;
            Check(Count(samples) == 1, $"Movement in part {moving} of the run did not keep the ordinary contact rule.");
        }
    }

    private static void RolloutTransitionsAndPhysicalBouncesRemainContacts()
    {
        // Recorded Citation rollout: 0.01 ft for 50 ms at 132 kt stays a contact.
        Check(Count(Parked(0, 4, 132).Concat(Chatter(4, 2, .011, 132))) == 1, "A rollout transition was suppressed.");
        // Recorded Cabri bounce after a 2.97 G landing rose 0.22 ft at 2 kt.
        Check(Count(Parked(0, 4, 2).Concat(Chatter(4, 7, .22, 2))) == 1, "A small physical bounce was suppressed.");
    }

    private static void MissingChannelsKeepTheOrdinaryRule()
    {
        foreach (var channel in new[] { "speed", "altitude", "ground" })
        foreach (var where in new[] { "reference", "airborne" })
        {
            var samples = Parked(0, 4).Concat(Chatter(4, 2, .01)).ToArray();
            var sample = where == "reference" ? samples.Last(s => s.OnGround && s.SimulationTimeSeconds < 4.01) : samples.First(s => !s.OnGround);
            if (channel == "speed") sample.GroundSpeedKnots = double.NaN;
            else if (channel == "altitude") sample.PlaneAltitudeFeet = double.NaN;
            else sample.GroundAltitudeFeet = double.PositiveInfinity;
            Check(Count(samples) == 1, $"Missing {channel} at the {where} sample invented chatter evidence.");
        }
        // An unknown AGL is missing evidence as well.
        var agl = Parked(0, 4).Concat(Chatter(4, 2, .01)).ToArray();
        agl.First(s => !s.OnGround).AboveGroundLevelFeet = double.NaN;
        Check(Count(agl) == 1, "Missing AGL invented chatter evidence.");
        // Either height channel can show a departure.
        var lifted = Parked(0, 4).Concat(Chatter(4, 2, .01)).ToArray();
        lifted.First(s => !s.OnGround).AboveGroundLevelFeet += 5;
        Check(Count(lifted) == 1, "A rise in AGL alone was treated as chatter.");
        // A rise above the chatter limit but inside the rest band, in either channel.
        foreach (var channel in new[] { "altitude", "agl" })
        {
            var small = Parked(0, 4).Concat(Chatter(4, 2, .01)).ToArray();
            var airborne = small.First(s => !s.OnGround);
            if (channel == "agl") airborne.AboveGroundLevelFeet += .15; else airborne.PlaneAltitudeFeet += .15;
            Check(ChatterReturns(small) == 0, $"A {channel} rise beyond the chatter limit was treated as chatter.");
        }
        // A capture that starts airborne has no grounded reference.
        Check(Count(Chatter(0, 3, 0)) == 1, "An airborne capture start was treated as chatter.");
    }

    private static void SettlingRightAfterTouchdownKeepsTheOrdinaryRule()
    {
        // Within the minimum rest a transition remains a bounce, as before.
        var settling = Descent(0, 3).Concat(Parked(3, 3.5)).Concat(Chatter(3.5, 2, .02)).Concat(Parked(3.6, 4)).ToArray();
        Check(Count(settling) == 2, "Settling right after touchdown lost its ordinary bounce contact.");
        // Chatter does not restart the rest, so later chatter is still recognised.
        var later = settling.Concat(Parked(4, 6.2)).Concat(Chatter(6.2, 1, .01)).Concat(Parked(6.3, 7)).ToArray();
        Check(Count(later) == 2, "Chatter after the minimum rest became a contact.");
        // A real hop ends the rest; its own return is a contact, and chatter right after it is a bounce.
        var hop = Parked(0, 4).Concat(Chatter(4, 6, 1.5)).Concat(Parked(4.2, 4.5)).Concat(Chatter(4.5, 1, .01)).ToArray();
        Check(Count(hop) == 2, "A hop did not end the rest.");
    }

    private static void VerticalLandingIsKeptAndItsChatterIsNot()
    {
        var samples = Descent(0, 3).Concat(Parked(3, 7)).Concat(Chatter(7, 2, .02)).Concat(Parked(7.1, 8))
            .Concat(Chatter(8, 1, .003)).Concat(Parked(8.1, 10)).ToArray();
        var results = TouchdownAnalysis.Analyze(samples);
        Check(Count(samples) == 1 && results.Count == 1 && results[0].ContactNumber == 1,
            "A stationary vertical landing lost its contact or kept its chatter.");
    }

    private static void LiveRecorderNeitherCapturesNorExtendsForChatter()
    {
        var harness = new ReplayRecordingRegressionTests.Harness();
        foreach (var sample in Descent(0, 3)) harness.Feed(sample);
        Check(harness.Coordinator.IsRecording, "The approach was not captured.");
        foreach (var sample in Parked(3, 6.5)) harness.Feed(sample);
        Check(harness.Coordinator.HasContact, "The vertical landing was not detected live.");
        // Chatter every second must not restart the 15 s rollout window.
        for (var second = 7; second < 30; second++)
        {
            foreach (var sample in Chatter(second, 2, .02, descending: true)) harness.Feed(sample);
            foreach (var sample in Parked(second + .1, second + 1)) harness.Feed(sample);
        }
        Check(harness.Captures.Count == 1 && !harness.Captures[0].IsDiagnosticOnly,
            "Chatter added captures or the landing capture was not completed.");
        var capture = harness.Captures[0].Samples;
        Check(capture[capture.Count - 1].SimulationTimeSeconds < 3 + 15 + .5, "Chatter extended the post-contact capture.");
        Check(TouchdownAnalysis.Analyze(capture).Count == 1, "Stored analysis disagrees with the live contact decision.");
        Check(!harness.Coordinator.IsRecording, "A descending chatter frame left an approach capture open.");
        harness.Coordinator.Stop();
    }

    private static void CheckpointsPreserveAPendingChatterRun()
    {
        var harness = new ReplayRecordingRegressionTests.Harness();
        foreach (var sample in Parked(0, 4)) harness.Feed(sample);
        var run = Chatter(4, 2, .02).ToArray();
        harness.Feed(run[0]);
        var checkpoint = harness.Coordinator.CaptureCheckpoint();
        Check(BitConverter.ToInt32(checkpoint, 0) == 0x4343454c, "The recorder checkpoint version was not advanced.");
        harness.Restore(checkpoint);
        Check(harness.Coordinator.CaptureCheckpoint().SequenceEqual(checkpoint), "Chatter state changed on a checkpoint round trip.");
        foreach (var sample in run.Skip(1)) harness.Feed(sample);
        Check(!harness.Coordinator.HasContact && harness.Captures.Count == 0, "Recovery turned pending chatter into a contact.");
        harness.Coordinator.Stop();

        // A previous-version checkpoint has no chatter evidence: the ordinary rule applies.
        var legacy = new ReplayRecordingRegressionTests.Harness();
        foreach (var sample in Descent(0, 3)) legacy.Feed(sample);
        legacy.Restore(PauseRepositionRegressionTests.RemoveChatterTail(legacy.Coordinator.CaptureCheckpoint()));
        foreach (var sample in Parked(3, 3.5)) legacy.Feed(sample);
        Check(legacy.Coordinator.HasContact, "A pre-chatter checkpoint did not recover its airborne contact witness.");
        legacy.Coordinator.Stop();

        var continuity = new TelemetryContactContinuity();
        foreach (var sample in Parked(0, 4).Concat(run.Take(1))) continuity.Observe(sample);
        using var stream = new MemoryStream();
        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true)) continuity.WriteChatterCheckpoint(writer);
        var bytes = stream.ToArray();
        bytes[106] = 0; // stationary run without an airborne run
        Check(Throws(() => new TelemetryContactContinuity().RestoreChatterCheckpoint(new BinaryReader(new MemoryStream(bytes)))),
            "An inconsistent chatter checkpoint was accepted.");
    }

    private static void RestSurvivesPreRollRestriction()
    {
        // A capture can start at rest only on a chatter frame, which is then
        // discarded, so the rest is kept across pre-roll trimming and capture
        // boundaries instead of restarting after every completed capture.
        var samples = Parked(0, 4).Concat(Chatter(4, 2, .02)).ToArray();
        var continuity = new TelemetryContactContinuity();
        var contacts = 0;
        foreach (var sample in samples)
        {
            continuity.RestrictCumulativeGroundHistory(sample.SimulationTimeSeconds);
            if (continuity.Observe(sample)) contacts++;
        }
        Check(contacts == 0, "Pre-roll trimming restarted the rest.");
    }

    private static void MotionOnTheGroundRestartsTheRest()
    {
        // Exercised on the rule alone: abrupt synthetic pose steps would also
        // trip the unrelated ground-reposition guard.
        foreach (var motion in new[] { "height", "agl", "pitch", "bank", "heading" })
        {
            var samples = Parked(0, 4).Concat(Chatter(4, 2, .02)).ToArray();
            foreach (var sample in samples.Where(s => s.SimulationTimeSeconds >= 1.5))
            {
                if (motion == "height") sample.PlaneAltitudeFeet += .3;
                else if (motion == "agl") sample.AboveGroundLevelFeet += .3;
                else if (motion == "pitch") sample.PitchDegrees += 4.5;
                else if (motion == "bank") sample.BankDegrees -= 4.5;
                else sample.HeadingTrueDegrees = 358;
            }
            if (motion == "heading") foreach (var sample in samples.Where(s => s.SimulationTimeSeconds < 1.5)) sample.HeadingTrueDegrees = 2.5;
            Check(ChatterReturns(samples) == 0, $"Grounded {motion} motion did not restart the rest.");
            Check(ChatterReturns(Parked(0, 4).Concat(Chatter(4, 2, .02))) == 1, "The unmoved control lost its chatter.");
        }
        // Slow drift inside the band does not restart it.
        var drift = Parked(0, 4).Concat(Chatter(4, 2, .02)).ToArray();
        for (var i = 0; i < drift.Length; i++)
        {
            drift[i].BankDegrees = i * 3.0 / drift.Length;
            drift[i].HeadingTrueDegrees = (359 + i * 3.0 / drift.Length) % 360;
            drift[i].PlaneAltitudeFeet += i * .2 / drift.Length;
        }
        Check(ChatterReturns(drift) == 1 && Count(drift) == 0, "Slow drift inside the rest band restarted the rest.");
        // Idling creep (recorded: 4 degrees in 15 s; here 1.6 degrees/s) turns beyond
        // the band faster than a rest completes, but stays inside it per window.
        var creep = Parked(0, 10).Concat(Chatter(10, 2, .02)).ToArray();
        for (var i = 0; i < creep.Length; i++) creep[i].HeadingTrueDegrees = i * 16.0 / creep.Length;
        Check(ChatterReturns(creep) == 1, "Slow creep beyond the band ended the rest.");
        // The same turn within one window is motion.
        var turn = Parked(0, 4).Concat(Chatter(4, 2, .02)).ToArray();
        for (var i = 0; i < turn.Length; i++) turn[i].HeadingTrueDegrees = Math.Max(0, Math.Min(8, (turn[i].SimulationTimeSeconds - 2) * 16));
        Check(ChatterReturns(turn) == 0, "A fast turn on the ground kept the rest.");
        // Observations every 0.6 s turning 3.5 degrees/s never leave the band
        // within one window, although every second one is 1.2 s from the first.
        var sparse = Enumerable.Range(0, 10).Select(i => Frame(i * .6, true, 0, .3)).Concat(new[] { Frame(5.5, false, .02, .3), Frame(5.6, true, 0, .3) }).ToArray();
        foreach (var sample in sparse) sample.HeadingTrueDegrees = 10 + sample.SimulationTimeSeconds * 3.5;
        Check(ChatterReturns(sparse) == 1, "Sparse observations compared the rest with a reference older than its window.");
        // The rise limit is inclusive despite binary rounding of the altitudes.
        Check(ChatterReturns(Parked(0, 4).Concat(Chatter(4, 2, .1))) == 1, "A rise of exactly the limit was not chatter.");
        // Missing attitude is missing evidence.
        var unknown = Parked(0, 4).Concat(Chatter(4, 2, .02)).ToArray();
        unknown.First(s => !s.OnGround).HeadingTrueDegrees = double.NaN;
        Check(ChatterReturns(unknown) == 0, "A missing heading invented chatter evidence.");
    }

    private static int ChatterReturns(IEnumerable<TelemetrySample> samples)
    { var rule = new TelemetryStationaryGroundChatter(); return samples.Count(sample => rule.Observe(sample)); }

    private static IEnumerable<TelemetrySample> Parked(double start, double end, double groundSpeed = .3)
    {
        for (var time = start; time < end - 1e-9; time += .02)
            yield return Frame(time, true, 0, groundSpeed);
    }

    private static IEnumerable<TelemetrySample> Chatter(double start, int airborneFrames, double rise,
        double groundSpeed = .3, bool descending = false)
    {
        var peak = (airborneFrames + 1) / 2;
        for (var i = 1; i <= airborneFrames; i++)
        {
            var sample = Frame(start + i * .017, false, i == peak ? rise : rise / 2, groundSpeed);
            // Observed vertical motion supports the small pose change.
            sample.VelocityWorldYFps = descending ? -1 : (i <= peak ? 3 : -3) * rise / .017;
            yield return sample;
        }
        yield return Frame(start + (airborneFrames + 1) * .017, true, 0, groundSpeed);
    }

    private static IEnumerable<TelemetrySample> Descent(double start, double end)
    {
        for (var time = start; time < end - 1e-9; time += .02)
        {
            var sample = Frame(time, false, (end - time) * 30, 0);
            sample.VelocityWorldYFps = -8;
            sample.VerticalSpeedFps = -8;
            yield return sample;
        }
    }

    private static TelemetrySample Frame(double time, bool ground, double rise, double groundSpeed) => new TelemetrySample
    {
        Sequence = (long)Math.Round(time * 10000), SimulationTimeSeconds = time, HostElapsedSeconds = time,
        SimulationDeltaSeconds = .017, MotionSimulation = true, OnGround = ground,
        LatitudeDegrees = 42, LongitudeDegrees = 23,
        PlaneAltitudeFeet = 600 + GroundHeight + rise, GroundAltitudeFeet = 600, AboveGroundLevelFeet = GroundHeight + rise,
        GroundSpeedKnots = groundSpeed, IndicatedAirspeedKnots = groundSpeed, GForce = 1,
        TouchdownNormalVelocityFps = ground ? .05 : 0,
    };

    private static int Count(IEnumerable<TelemetrySample> samples)
    { var continuity = new TelemetryContactContinuity(); return samples.Count(sample => continuity.Observe(sample)); }

    private static bool Throws(Action action)
    {
        try { action(); return false; }
        catch (InvalidDataException) { return true; }
    }

    private static void Check(bool condition, string message)
    { if (!condition) throw new InvalidOperationException(message); }
}

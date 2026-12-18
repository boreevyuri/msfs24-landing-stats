using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using LandingStats.App.Models;
using LandingStats.App.Runtime;
using LandingStats.App.Telemetry;
using LandingStats.App.Storage;
using LandingStats.Core;
using LandingStats.Runtime.Contracts;

namespace LandingStats.App.RegressionTests;

internal static class RetainedAnalysisRegressionTests
{
    public static void RepeatedTimeoutsSuspendRecoverableEpisode() => Task.Run(async () =>
    {
        var root = Path.Combine(Path.GetTempPath(), "analysis-timeout-budget-" + Guid.NewGuid().ToString("N"));
        var engines = Path.Combine(root, "engines"); var scratch = Path.Combine(root, "scratch");
        var engine = ProcessingEngineLease.Capture(engines, AppDomain.CurrentDomain.BaseDirectory);
        var store = new EpisodeTransactionStore(Path.Combine(root, "episodes"), engine.Identity);
        var repository = new LandingRepository(Path.Combine(root, "history")); var gate = new object();
        var archives = new BugReportRepository(Path.Combine(root, "archives"));
        var outbox = new DurableOutbox(Path.Combine(root, "outbox"), archives.RootPath);
        var clock = new RuntimeClockEpoch(Guid.NewGuid(), Stopwatch.GetTimestamp(), Stopwatch.Frequency);
        var executor = new RetainedAnalysisExecutor(engines, scratch, store, Guid.NewGuid(), clock, _ => "hang");
        var owner = new EpisodeRuntimeOwner(store, new EpisodeWorkCoordinator(store, null, repository, gate, executor), archives, outbox, _ => { }, TimeSpan.FromSeconds(1));
        LandingEpisodeEventArgs Episode() => new LandingEpisodeEventArgs(1, new[] { new TelemetrySample { SimulationTimeSeconds = 1, MotionSimulation = true } },
            "fixture", "Timeout aircraft", "T", "M", Array.Empty<AirportFacility>(), Array.Empty<string>(), isDiagnosticOnly: true, persistentId: Guid.NewGuid());
        var slow = Episode(); var initial = store.CommitInputs(slow, DateTime.UtcNow, Array.Empty<AirportFacility>(), false, 0);
        store.CommitFacilities(new RuntimeFinalFacilities(slow.PersistentId, slow.InitialFacilities, null));
        var failures = 0; var suspended = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        owner.Failed += (id, message) => { if (id == slow.PersistentId) { Interlocked.Increment(ref failures); if (message.Contains("inputs retained")) suspended.TrySetResult(true); } };
        using var generation = new ManagedComponentGeneration(1, owner.RunAsync);
        var completed = false;
        try
        {
            await generation.StartAsync(CancellationToken.None);
            if (await Task.WhenAny(suspended.Task, Task.Delay(TimeSpan.FromSeconds(60))) != suspended.Task)
                throw new TimeoutException("Repeated analysis deadlines did not exhaust the session retry budget.");
            Check(failures == 5 && !store.HasFailed(initial.Id) && !store.Read(initial.Id).IsFailed && store.Read(initial.Id).InputHash == initial.InputHash,
                "Timeout suspension made recoverable input terminal or changed its bytes.");
            var later = Episode(); var manifest = store.CommitInputs(later, DateTime.UtcNow, Array.Empty<AirportFacility>(), false, 0);
            store.CommitAnalysis(manifest, ProcessedEpisode.Completed(Array.Empty<AirportFacility>(), Array.Empty<LandingRecord>(), new TelemetryDecisionJournal().Snapshot()));
            manifest = store.Read(manifest.Id); store.SaveHistory(manifest, repository, gate);
            store.CommitFacilities(new RuntimeFinalFacilities(later.PersistentId, later.InitialFacilities, null));
            manifest = store.Read(manifest.Id);
            store.CommitReport(manifest, store.ReadAnalysis(manifest), repository, gate);
            owner.Wake();
            var wait = Stopwatch.StartNew();
            while (store.Read(later.PersistentId).Stage != EpisodeWorkStage.Completed)
            { if (wait.Elapsed > TimeSpan.FromSeconds(10)) throw new TimeoutException("Suspended analysis blocked a later completed report."); await Task.Delay(25); }
            // Cross the existing fifth-attempt backoff, and explicitly wake scans.
            await Task.Delay(TimeSpan.FromSeconds(17)); owner.Wake(); await Task.Delay(TimeSpan.FromSeconds(2));
            Check(failures == 5, "Exhausted analysis restarted after its ordinary backoff or an unrelated wake.");
            await generation.StopAsync(TimeSpan.FromSeconds(10));
            Check(store.Read(initial.Id).TimeoutCount == 5, "Attempt deadlines were not retained for later application starts.");

            // The next start still retries, but an episode that already spent a
            // full budget is suspended after one more deadline.
            var nextFailures = 0; var nextSuspended = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            var next = new EpisodeRuntimeOwner(store, new EpisodeWorkCoordinator(store, null, repository, gate,
                new RetainedAnalysisExecutor(engines, scratch, store, Guid.NewGuid(), clock, _ => "hang")), archives, outbox, _ => { }, TimeSpan.FromSeconds(1));
            next.Failed += (id, message) => { if (id == slow.PersistentId) { Interlocked.Increment(ref nextFailures); if (message.Contains("inputs retained")) nextSuspended.TrySetResult(true); } };
            using (var nextGeneration = new ManagedComponentGeneration(1, next.RunAsync))
            {
                await nextGeneration.StartAsync(CancellationToken.None);
                if (await Task.WhenAny(nextSuspended.Task, Task.Delay(TimeSpan.FromSeconds(30))) != nextSuspended.Task)
                    throw new TimeoutException("A previously exhausted episode was not suspended on the next start.");
                await Task.Delay(TimeSpan.FromSeconds(3)); next.Wake(); await Task.Delay(TimeSpan.FromSeconds(1));
                await nextGeneration.StopAsync(TimeSpan.FromSeconds(10));
            }
            Check(nextFailures == 1 && store.Read(initial.Id).TimeoutCount == 6 && !store.Read(initial.Id).IsFailed && !store.HasFailed(initial.Id),
                "A previously exhausted episode spent more than one deadline on the next start or became terminal.");

            // A worker failure other than a deadline is also that start's only attempt.
            var crashFailures = 0; var crashSuspended = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            var crashing = new EpisodeRuntimeOwner(store, new EpisodeWorkCoordinator(store, null, repository, gate,
                new RetainedAnalysisExecutor(engines, scratch, store, Guid.NewGuid(), clock, _ => "crash")), archives, outbox, _ => { }, TimeSpan.FromSeconds(1));
            crashing.Failed += (id, message) => { if (id == slow.PersistentId) { Interlocked.Increment(ref crashFailures); if (message.Contains("inputs retained")) crashSuspended.TrySetResult(true); } };
            using (var crashGeneration = new ManagedComponentGeneration(1, crashing.RunAsync))
            {
                await crashGeneration.StartAsync(CancellationToken.None);
                if (await Task.WhenAny(crashSuspended.Task, Task.Delay(TimeSpan.FromSeconds(30))) != crashSuspended.Task)
                    throw new TimeoutException("A previously exhausted episode was not suspended after a non-deadline failure.");
                await Task.Delay(TimeSpan.FromSeconds(3)); crashing.Wake(); await Task.Delay(TimeSpan.FromSeconds(1));
                await crashGeneration.StopAsync(TimeSpan.FromSeconds(10));
            }
            Check(crashFailures == 1 && store.Read(initial.Id).TimeoutCount == 6 && !store.Read(initial.Id).IsFailed && !store.HasFailed(initial.Id),
                "A previously exhausted episode retried a non-deadline failure in the same start or became terminal.");
            var recovery = new RetainedAnalysisExecutor(engines, scratch, store, Guid.NewGuid(), clock);
            var restarted = new EpisodeRuntimeOwner(store, new EpisodeWorkCoordinator(store, null, repository, gate, recovery), archives, outbox, _ => { });
            using var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(20));
            await restarted.AdvanceAsync(initial.Id, timeout.Token);
            Check(store.Read(initial.Id).Stage == EpisodeWorkStage.Completed && !store.HasFailed(initial.Id) && store.Read(initial.Id).InputHash == initial.InputHash,
                "The next runtime could not resume the suspended immutable episode.");
            completed = true;
        }
        finally { await generation.StopAsync(TimeSpan.FromSeconds(10)); if (completed) Directory.Delete(root, true); }
    }).GetAwaiter().GetResult();

    /// <summary>
    /// Four deadlines, a worker failure, then a deadline: the failure is not the
    /// fifth terminal strike, and the deadline is the fifth of this session.
    /// </summary>
    public static void DeadlinesAreCountedApartFromFailures() => Task.Run(async () =>
    {
        // A substitute engine's first analysis failure after four deadlines is
        // one strike; five analysis failures remain terminal.
        EpisodeRuntimeOwner.Retry? retry = null;
        for (var i = 0; i < 4; i++) retry = EpisodeRuntimeOwner.Retry.Next(retry, new OperationCanceledException(), 0);
        var failed = new AnalysisJobException("Retained analysis failed: fixture");
        retry = EpisodeRuntimeOwner.Retry.Next(retry, failed, 0);
        Check(!retry.Terminal(failed) && retry.Timeouts == 4, "A first analysis failure after four deadlines became terminal.");
        retry = null;
        for (var i = 0; i < 5; i++) retry = EpisodeRuntimeOwner.Retry.Next(retry, failed, 0);
        Check(retry!.Terminal(failed), "Five analysis failures no longer end the episode.");

        var root = Path.Combine(Path.GetTempPath(), "analysis-deadline-mix-" + Guid.NewGuid().ToString("N"));
        var engines = Path.Combine(root, "engines"); var scratch = Path.Combine(root, "scratch");
        var engine = ProcessingEngineLease.Capture(engines, AppDomain.CurrentDomain.BaseDirectory);
        var store = new EpisodeTransactionStore(Path.Combine(root, "episodes"), engine.Identity);
        var repository = new LandingRepository(Path.Combine(root, "history")); var gate = new object();
        var archives = new BugReportRepository(Path.Combine(root, "archives"));
        var outbox = new DurableOutbox(Path.Combine(root, "outbox"), archives.RootPath);
        var clock = new RuntimeClockEpoch(Guid.NewGuid(), Stopwatch.GetTimestamp(), Stopwatch.Frequency);
        var executor = new RetainedAnalysisExecutor(engines, scratch, store, Guid.NewGuid(), clock, generation => generation == 5 ? "crash" : "hang");
        var owner = new EpisodeRuntimeOwner(store, new EpisodeWorkCoordinator(store, null, repository, gate, executor), archives, outbox, _ => { }, TimeSpan.FromSeconds(1));
        var episode = new LandingEpisodeEventArgs(1, new[] { new TelemetrySample { SimulationTimeSeconds = 1, MotionSimulation = true } },
            "fixture", "Deadline aircraft", "T", "M", Array.Empty<AirportFacility>(), Array.Empty<string>(), isDiagnosticOnly: true, persistentId: Guid.NewGuid());
        var manifest = store.CommitInputs(episode, DateTime.UtcNow, Array.Empty<AirportFacility>(), false, 0);
        store.CommitFacilities(new RuntimeFinalFacilities(episode.PersistentId, episode.InitialFacilities, null));
        var failures = 0; var suspended = new TaskCompletionSource<int>(TaskCreationOptions.RunContinuationsAsynchronously);
        owner.Failed += (id, message) => { if (id == episode.PersistentId) { var n = Interlocked.Increment(ref failures); if (message.Contains("inputs retained")) suspended.TrySetResult(n); } };
        using var generation = new ManagedComponentGeneration(1, owner.RunAsync);
        var completed = false;
        try
        {
            await generation.StartAsync(CancellationToken.None);
            if (await Task.WhenAny(suspended.Task, Task.Delay(TimeSpan.FromSeconds(90))) != suspended.Task)
                throw new TimeoutException("Five deadlines with a worker failure between them did not suspend the episode.");
            await generation.StopAsync(TimeSpan.FromSeconds(10));
            Check(suspended.Task.Result == 6 && !store.HasFailed(manifest.Id) && !store.Read(manifest.Id).IsFailed && store.Read(manifest.Id).TimeoutCount == 5,
                "A worker failure after four deadlines became terminal, or reset this session's deadline budget.");
            completed = true;
        }
        finally { await generation.StopAsync(TimeSpan.FromSeconds(10)); if (completed) Directory.Delete(root, true); }
    }).GetAwaiter().GetResult();

    /// <summary>
    /// Four analysis deadlines, then a committed analysis that waits for final
    /// facilities: the report's first deadline is the fifth of this session.
    /// </summary>
    public static void PartialProgressKeepsTheDeadlineBudget() => Task.Run(async () =>
    {
        var root = Path.Combine(Path.GetTempPath(), "analysis-progress-" + Guid.NewGuid().ToString("N").Substring(0, 8));
        var engines = Path.Combine(root, "engines"); var scratch = Path.Combine(root, "scratch");
        var engine = ProcessingEngineLease.Capture(engines, AppDomain.CurrentDomain.BaseDirectory);
        var store = new EpisodeTransactionStore(Path.Combine(root, "episodes"), engine.Identity);
        var repository = new LandingRepository(Path.Combine(root, "history")); var gate = new object();
        var archives = new BugReportRepository(Path.Combine(root, "archives"));
        var outbox = new DurableOutbox(Path.Combine(root, "outbox"), archives.RootPath);
        var clock = new RuntimeClockEpoch(Guid.NewGuid(), Stopwatch.GetTimestamp(), Stopwatch.Frequency);
        var hang = 1;
        var executor = new RetainedAnalysisExecutor(engines, scratch, store, Guid.NewGuid(), clock, _ => Volatile.Read(ref hang) == 1 ? "hang" : null);
        var owner = new EpisodeRuntimeOwner(store, new EpisodeWorkCoordinator(store, null, repository, gate, executor), archives, outbox, _ => { }, TimeSpan.FromSeconds(4));
        var episode = new LandingEpisodeEventArgs(1, new[] { new TelemetrySample { SimulationTimeSeconds = 1, MotionSimulation = true } },
            "fixture", "Progress aircraft", "T", "M", Array.Empty<AirportFacility>(), Array.Empty<string>(), isDiagnosticOnly: true, persistentId: Guid.NewGuid());
        store.CommitInputs(episode, DateTime.UtcNow, Array.Empty<AirportFacility>(), false, 0);
        var failures = 0; var suspended = new TaskCompletionSource<int>(TaskCreationOptions.RunContinuationsAsynchronously);
        owner.Failed += (id, message) =>
        {
            if (id != episode.PersistentId) return;
            var n = Interlocked.Increment(ref failures);
            if (n == 4) Volatile.Write(ref hang, 0);
            if (message.Contains("inputs retained")) suspended.TrySetResult(n);
        };
        using var generation = new ManagedComponentGeneration(1, owner.RunAsync);
        var completed = false;
        try
        {
            await generation.StartAsync(CancellationToken.None);
            var wait = Stopwatch.StartNew();
            while (store.Read(episode.PersistentId).Stage < EpisodeWorkStage.HistorySaved)
            { if (wait.Elapsed > TimeSpan.FromSeconds(90)) throw new TimeoutException("The analysis did not commit after its deadlines."); await Task.Delay(50); }
            // Let the attempt that waits for facilities return.
            await Task.Delay(TimeSpan.FromSeconds(2));
            Check(failures == 4, "The fixture did not spend exactly four analysis deadlines.");
            Volatile.Write(ref hang, 1);
            store.CommitFacilities(new RuntimeFinalFacilities(episode.PersistentId, episode.InitialFacilities, null)); owner.Wake();
            if (await Task.WhenAny(suspended.Task, Task.Delay(TimeSpan.FromSeconds(60))) != suspended.Task)
                throw new TimeoutException("The report deadline did not suspend the episode.");
            Check(suspended.Task.Result == 5, "Partial progress replenished this session's deadline budget.");
            completed = true;
        }
        finally { await generation.StopAsync(TimeSpan.FromSeconds(10)); if (completed) Directory.Delete(root, true); }
    }).GetAwaiter().GetResult();

    public static void ExhaustedRetainedReportUsesCurrentEngine() => Task.Run(async () =>
    {
        var root = Path.Combine(Path.GetTempPath(), "ra-substitute-" + Guid.NewGuid().ToString("N").Substring(0, 8));
        var engines = Path.Combine(root, "e"); var scratch = Path.Combine(root, "j"); var inputRoot = Path.Combine(root, "p");
        Directory.CreateDirectory(root);
        var completed = false;
        try
        {
            var lease = ProcessingEngineLease.Capture(engines, AppDomain.CurrentDomain.BaseDirectory);
            // The retained engine is no longer runnable at all: only a substitute
            // report from the running engine can complete this episode.
            var retained = new string('c', 64);
            var original = new EpisodeTransactionStore(inputRoot, retained);
            var id = Guid.NewGuid(); var episode = new LandingEpisodeEventArgs(1,
                new[] { new TelemetrySample { Sequence = 1, SimulationTimeSeconds = 1, MotionSimulation = true } },
                "fixture", "Retained aircraft", "T", "M", Array.Empty<AirportFacility>(), Array.Empty<string>(), isDiagnosticOnly: true, persistentId: id);
            var manifest = original.CommitInputs(episode, DateTime.UtcNow, Array.Empty<AirportFacility>(), false, 0);
            original.CommitAnalysis(manifest, ProcessedEpisode.Completed(Array.Empty<AirportFacility>(), Array.Empty<LandingRecord>(), new TelemetryDecisionJournal().Snapshot()));
            var repository = new LandingRepository(Path.Combine(root, "h")); var gate = new object();
            manifest = original.Read(id); original.SaveHistory(manifest, repository, gate);
            original.CommitFacilities(new RuntimeFinalFacilities(id, episode.InitialFacilities, null));
            var analysisHash = original.Read(id).AnalysisHash;

            for (var i = 0; i < EpisodeRuntimeOwner.SessionTimeoutBudget - 1; i++) original.Fail(id, new OperationCanceledException(), false);
            Check(!RetainedAnalysisExecutor.UsesCurrentEngineForReport(original.Read(id), lease.Identity),
                "A retained engine lost its report before exhausting a full deadline budget.");
            original.Fail(id, new OperationCanceledException(), false);
            Check(original.Read(id).TimeoutCount == EpisodeRuntimeOwner.SessionTimeoutBudget &&
                RetainedAnalysisExecutor.UsesCurrentEngineForReport(original.Read(id), lease.Identity) &&
                !RetainedAnalysisExecutor.UsesCurrentEngineForReport(original.Read(id), retained),
                "An exhausted retained report was not routed to the running engine, or the running engine substituted for itself.");

            var parent = new EpisodeTransactionStore(inputRoot, lease.Identity);
            var clock = new RuntimeClockEpoch(Guid.NewGuid(), Stopwatch.GetTimestamp(), Stopwatch.Frequency);
            var executor = new RetainedAnalysisExecutor(engines, scratch, parent, Guid.NewGuid(), clock);
            ProcessedEpisode report;
            using (var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(30)))
                report = await executor.FinalizeReportAsync(parent.Read(id), repository, gate, timeout.Token);
            var finalized = parent.Read(id);
            Check(finalized.Stage == EpisodeWorkStage.ReportReady && finalized.Engine == retained && finalized.ReportEngine == lease.Identity &&
                finalized.AnalysisHash == analysisHash && report.Decisions!.Entries.Any(entry => entry.Code == "lookup_not_required"),
                "The substitute report changed the retained analysis provenance or did not record the engine that built it.");

            // An interrupted commit: another substitute engine had recorded itself
            // and written report.json, but the manifest never reached ReportReady.
            // The next attempt adopts those bytes and keeps their producer.
            var earlier = new string('d', 64); var interrupted = parent.Read(id);
            interrupted.Stage = EpisodeWorkStage.HistorySaved; interrupted.ReportHash = ""; interrupted.ReportEngine = earlier;
            DurableFile.WriteJson(Path.Combine(inputRoot, id.ToString("N"), "manifest.json"), interrupted);
            parent.CommitReport(parent.Read(id), report, repository, gate, lease.Identity);
            Check(parent.Read(id).Stage == EpisodeWorkStage.ReportReady && parent.Read(id).ReportEngine == earlier,
                "An adopted report was attributed to the attempt that found it rather than the engine that wrote it.");

            // Pending manifests from before TimeoutCount cannot tell earlier storage
            // failures from deadlines: a trailing deadline counts once.
            var legacy = new EpisodeWorkManifest { FailureCount = 8, LastFailure = "OperationCanceledException: The operation was canceled." };
            Check(legacy.KnownTimeouts == 1 && new EpisodeWorkManifest { FailureCount = 8, LastFailure = "IOException: disk" }.KnownTimeouts == 0,
                "Legacy deadline history was lost or other failures were counted as deadlines.");
            completed = true;
        }
        finally
        {
            if (completed && Path.GetFullPath(root).StartsWith(Path.GetFullPath(Path.GetTempPath()), StringComparison.OrdinalIgnoreCase)) Directory.Delete(root, true);
        }
    }).GetAwaiter().GetResult();

    public static void RunAll() => Task.Run(Run).GetAwaiter().GetResult();
    private static async Task Run()
    {
        var root = Path.Combine(Path.GetTempPath(), "ra-" + Guid.NewGuid().ToString("N").Substring(0, 8));
        var engines = Path.Combine(root, "e"); var scratch = Path.Combine(root, "j"); var inputRoot = Path.Combine(root, "p");
        Directory.CreateDirectory(root);
        var completed = false;
        try
        {
            var lease = ProcessingEngineLease.Capture(engines, AppDomain.CurrentDomain.BaseDirectory);
            var original = new EpisodeTransactionStore(inputRoot, lease.Identity);
            // The running parent's engine differs from the pending episode's.
            // Only the verified retained helper is allowed to produce its result.
            var parent = new EpisodeTransactionStore(inputRoot, new string('b', 64));
            var clock = new RuntimeClockEpoch(Guid.NewGuid(), Stopwatch.GetTimestamp(), Stopwatch.Frequency);
            var executor = new RetainedAnalysisExecutor(engines, scratch, parent, Guid.NewGuid(), clock, generation => generation == 1 ? "hang" : null);
            var id = Guid.NewGuid(); var episode = new LandingEpisodeEventArgs(1,
                new[] { new TelemetrySample { Sequence = 1, SimulationTimeSeconds = 1, MotionSimulation = true } },
                "fixture", "Retained aircraft", "T", "M", Array.Empty<AirportFacility>(), Array.Empty<string>(), isDiagnosticOnly: true, persistentId: id);
            var timestamp = new DateTime(2026, 10, 17, 10, 11, 12, DateTimeKind.Utc);
            var manifest = original.CommitInputs(episode, timestamp, Array.Empty<AirportFacility>(), false, 0);
            var originalHash = manifest.InputHash;
            var ready = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            executor.WorkerStarted += _ => ready.TrySetResult(true);
            using (var cancel = new CancellationTokenSource())
            {
                var blocked = executor.AnalyzeAsync(manifest, cancel.Token);
                try { await Deadline(ready.Task, "Analysis fixture failed to start."); }
                finally { cancel.Cancel(); }
                try { await Deadline(blocked, "Cancelled analysis did not retire its process."); throw new InvalidOperationException("Hung analysis ignored cancellation."); }
                catch (OperationCanceledException) { }
            }
            Check(parent.Read(id).Stage == EpisodeWorkStage.InputsCommitted && parent.Read(id).InputHash == originalHash,
                "Failed analysis changed its source inputs or committed an incomplete result.");
            ProcessedEpisode result;
            using (var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(20))) result = await executor.AnalyzeAsync(manifest, timeout.Token);
            var saved = parent.Read(id);
            Check(saved.Stage == EpisodeWorkStage.Analysed && saved.Engine == lease.Identity && saved.TimestampUtc == timestamp && saved.InputHash == originalHash &&
                result.Records.Count == 0 && result.Decisions!.Entries.Any(entry => entry.Code == "diagnostic_only"),
                "Retained worker used the parent's engine/context or failed to preserve the diagnostic capture.");
            Check(Directory.GetFiles(root, "*.landing.json.gz", SearchOption.AllDirectories).Length == 0 && !Directory.Exists(Path.Combine(inputRoot, id.ToString("N"), "unused-history")),
                "Analysis helper wrote landing history instead of its private result.");
            var jobs = Directory.GetDirectories(scratch).Length;
            await executor.AnalyzeAsync(manifest, CancellationToken.None);
            Check(Directory.GetDirectories(scratch).Length == jobs && parent.Read(id).AnalysisHash == saved.AnalysisHash,
                "Retry recomputed an already accepted result or launched another worker.");
            var repository = new LandingRepository(Path.Combine(root, "h")); var repositoryGate = new object();
            parent.SaveHistory(saved, repository, repositoryGate);
            parent.CommitFacilities(new RuntimeFinalFacilities(id, episode.InitialFacilities, null));
            ProcessedEpisode report;
            using (var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(20)))
                report = await executor.FinalizeReportAsync(saved, repository, repositoryGate, timeout.Token);
            var finalized = parent.Read(id);
            Check(finalized.Stage == EpisodeWorkStage.ReportReady && finalized.Engine == lease.Identity && finalized.ReportHash.Length == 64 &&
                report.Decisions!.Entries.Any(entry => entry.Code == "lookup_not_required"),
                "Final report did not run through the retained engine or lost its terminal facility context.");
            jobs = Directory.GetDirectories(scratch).Length;
            await executor.FinalizeReportAsync(saved, repository, repositoryGate, CancellationToken.None);
            Check(Directory.GetDirectories(scratch).Length == jobs && parent.Read(id).ReportHash == finalized.ReportHash,
                "A frozen final report was recomputed on retry.");
            completed = true;
        }
        finally
        {
            // Executor returns only after its job tree exits; these are exclusively
            // owned fixture copies, never the original deployment or user history.
            if (completed && Path.GetFullPath(root).StartsWith(Path.GetFullPath(Path.GetTempPath()), StringComparison.OrdinalIgnoreCase)) Directory.Delete(root, true);
        }
    }
    private static async Task Deadline(Task operation, string message)
    { if (await Task.WhenAny(operation, Task.Delay(20000)) != operation) throw new TimeoutException(message); await operation; }
    private static void Check(bool value, string message) { if (!value) throw new InvalidOperationException(message); }
}

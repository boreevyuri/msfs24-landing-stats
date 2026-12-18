using System;
using System.Runtime.Serialization;
namespace LandingStats.App.Runtime;

internal enum EpisodeWorkStage { Created, InputsCommitted, Analysed, HistorySaved, ReportReady, ArchivePublished, OutboxEnqueued, Completed }

[DataContract]
internal sealed class EpisodeWorkManifest
{
    [DataMember(Order = 1)] public int Version { get; set; } = 2;
    [DataMember(Order = 2)] public Guid Id { get; set; }
    [DataMember(Order = 3)] public string Engine { get; set; } = "";
    [DataMember(Order = 4)] public long TimestampUtcTicks { get; set; }
    public DateTime TimestampUtc { get => new DateTime(TimestampUtcTicks, DateTimeKind.Utc); set => TimestampUtcTicks = value.ToUniversalTime().Ticks; }
    [DataMember(Order = 5)] public EpisodeWorkStage Stage { get; set; }
    [DataMember(Order = 6)] public string InputHash { get; set; } = "";
    [DataMember(Order = 7)] public string AnalysisHash { get; set; } = "";
    [DataMember(Order = 8)] public Guid ArchiveId { get; set; }
    [DataMember(Order = 9)] public bool AutomaticAllowedAtCapture { get; set; }
    [DataMember(Order = 10)] public long PolicyRevision { get; set; }
    [DataMember(Order = 11)] public string ArchivePath { get; set; } = "";
    [DataMember(Order = 12)] public string ArchiveHash { get; set; } = "";
    [DataMember(Order = 13)] public string ArchiveSkipReason { get; set; } = "";
    [DataMember(Order = 14)] public string LastFailure { get; set; } = "";
    [DataMember(Order = 15)] public int FailureCount { get; set; }
    [DataMember(Order = 16)] public string FacilityHash { get; set; } = "";
    [DataMember(Order = 17)] public string ReportHash { get; set; } = "";
    [DataMember(Order = 18)] public bool IsFailed { get; set; }
    [DataMember(Order = 19, EmitDefaultValue = false)] public string GeometryHash { get; set; } = "";
    /// <summary>Attempt deadlines across application starts; never makes the episode terminal.</summary>
    [DataMember(Order = 20, EmitDefaultValue = false)] public int TimeoutCount { get; set; }
    /// <summary>Set only when the report was built by an engine other than <see cref="Engine"/>.</summary>
    [DataMember(Order = 21, EmitDefaultValue = false)] public string ReportEngine { get; set; } = "";

    /// <summary>
    /// Deadlines this episode is known to have exceeded. Manifests written before
    /// <see cref="TimeoutCount"/> existed kept only the total failure count and the
    /// last failure, which cannot tell earlier storage failures from deadlines.
    /// Their history counts as at most one deadline, so a legacy episode spends one
    /// ordinary budget before a restart restricts it.
    /// </summary>
    internal int KnownTimeouts => TimeoutCount != 0 ? TimeoutCount :
        FailureCount > 0 && ((LastFailure ?? "").StartsWith(nameof(OperationCanceledException) + ":", StringComparison.Ordinal) ||
        (LastFailure ?? "").StartsWith(nameof(System.Threading.Tasks.TaskCanceledException) + ":", StringComparison.Ordinal)) ? 1 : 0;

    public void CopyFrom(EpisodeWorkManifest value)
    {
        Version = value.Version; Id = value.Id; Engine = value.Engine; TimestampUtcTicks = value.TimestampUtcTicks; Stage = value.Stage;
        InputHash = value.InputHash; AnalysisHash = value.AnalysisHash; ArchiveId = value.ArchiveId;
        AutomaticAllowedAtCapture = value.AutomaticAllowedAtCapture; PolicyRevision = value.PolicyRevision;
        ArchivePath = value.ArchivePath; ArchiveHash = value.ArchiveHash; ArchiveSkipReason = value.ArchiveSkipReason;
        LastFailure = value.LastFailure; FailureCount = value.FailureCount; FacilityHash = value.FacilityHash; ReportHash = value.ReportHash;
        IsFailed = value.IsFailed;
        GeometryHash = value.GeometryHash; TimeoutCount = value.TimeoutCount; ReportEngine = value.ReportEngine;
    }
}

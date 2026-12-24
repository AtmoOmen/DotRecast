namespace DotRecast.Detour.Extras.Jumplink;

public sealed class DtJumpLinkBuildDiagnostics
{
    public double EdgeExtractionMs { get; internal set; }

    public double GroundQueryMs { get; internal set; }

    public int GroundQueryBuildCount { get; internal set; }

    public int EdgeCount { get; internal set; }

    public int ShortEdgeCount { get; internal set; }

    public int IsolatedEdgeCount { get; internal set; }

    public long GroundSampleCount { get; internal set; }

    public double GroundSampleMs { get; internal set; }

    public long TrajectoryPairCount { get; internal set; }

    public long ValidTrajectoryCount { get; internal set; }

    public long TrajectoryCollisionCheckCount { get; internal set; }

    public long CollisionRejectedTrajectoryCount { get; internal set; }

    public double TrajectorySampleMs { get; internal set; }

    public long SegmentGridCellCount { get; internal set; }

    public long ReachableRegionCount { get; internal set; }

    public double SegmentBuildMs { get; internal set; }

    public long CandidateSampleCount { get; internal set; }

    public long PolyResolutionCount { get; internal set; }

    public long PolyResolutionFailureCount { get; internal set; }

    public long PathQueryCount { get; internal set; }

    public long PathQueryWalkableCount { get; internal set; }

    public long RedundantCandidateCount { get; internal set; }

    public double CandidateFilterMs { get; internal set; }

    public int GeneratedLinkCount { get; internal set; }
}

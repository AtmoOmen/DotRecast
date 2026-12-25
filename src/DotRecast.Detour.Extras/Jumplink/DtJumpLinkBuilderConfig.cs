using System;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtJumpLinkBuilderConfig
{
    public readonly float cellSize;
    public readonly float cellHeight;
    public readonly float agentClimb;
    public readonly float agentRadius;
    public readonly float sphereCenterY;
    public readonly float agentHeight;
    public readonly float startDistance;
    public readonly float minScanDistance;
    public readonly float endDistance;
    public readonly float minEdgeLength;
    public readonly float minHorizontalSpeed;
    public readonly float maxHorizontalSpeed;
    public readonly float verticalSpeed;
    public readonly float gravity;
    public readonly float minHeight;
    public readonly float heightRange;
    public readonly float walkableDetourRatio;
    public readonly float walkableDetourMargin;
    public readonly float SampleSpacing;
    public readonly float AdjacentMergeDistance;
    public readonly float EdgeSampleStep;
    public readonly float RadialScanStep;

    public DtJumpLinkBuilderConfig
    (
        float cellSize,
        float cellHeight,
        float agentRadius,
        float agentHeight,
        float agentClimb,
        float startDistance,
        float minHorizontalSpeed,
        float maxHorizontalSpeed,
        float verticalSpeed,
        float gravity,
        float minHeight,
        float maxHeight,
        float sphereCenterY         = -1f,
        float minEdgeLength         = -1f,
        float minScanDistance       = -1f,
        float maxScanDistance       = -1f,
        float walkableDetourRatio   = 0f,
        float walkableDetourMargin  = 0f,
        float sampleSpacing         = 0f,
        float adjacentMergeDistance = 0f,
        float edgeSampleStep        = -1f,
        float radialScanStep        = -1f
    )
    {
        this.cellSize    = cellSize;
        this.cellHeight  = cellHeight;
        this.agentRadius = agentRadius;
        this.agentHeight = agentHeight;
        this.agentClimb  = agentClimb;
        this.sphereCenterY = sphereCenterY >= 0f ?
                                 sphereCenterY :
                                 agentHeight - agentRadius;
        this.startDistance      = startDistance;
        this.minHorizontalSpeed = minHorizontalSpeed;
        this.maxHorizontalSpeed = maxHorizontalSpeed;
        this.verticalSpeed      = verticalSpeed;
        this.gravity            = gravity;
        this.minHeight          = minHeight;
        heightRange             = maxHeight - minHeight;
        this.minEdgeLength = minEdgeLength >= 0f ?
                                 minEdgeLength :
                                 2f * agentRadius;
        this.minScanDistance = minScanDistance >= 0f ?
                                   minScanDistance :
                                   2f * agentRadius;
        endDistance = maxScanDistance >= 0f ?
                          maxScanDistance :
                          maxHorizontalSpeed * TimeToFall(verticalSpeed, gravity, -minHeight);
        this.walkableDetourRatio  = walkableDetourRatio;
        this.walkableDetourMargin = walkableDetourMargin;
        SampleSpacing             = sampleSpacing;
        AdjacentMergeDistance     = adjacentMergeDistance;
        EdgeSampleStep = edgeSampleStep > 0f ?
                             edgeSampleStep :
                             cellSize;
        RadialScanStep = radialScanStep > 0f ?
                             radialScanStep :
                             cellSize;
    }

    private static float TimeToFall
    (
        float verticalSpeed,
        float gravity,
        float drop
    ) =>
        (verticalSpeed + MathF.Sqrt((verticalSpeed * verticalSpeed) + (2 * gravity * drop))) / gravity;
}

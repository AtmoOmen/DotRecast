/*
Copyright (c) 2009-2010 Mikko Mononen memon@inside.org
recast4j copyright (c) 2015-2019 Piotr Piastucki piotr@jtilia.org
DotRecast Copyright (c) 2023-2024 Choi Ikpil ikpil@naver.com

This software is provided 'as-is', without any express or implied
warranty.  In no event will the authors be held liable for any damages
arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:
1. The origin of this software must not be misrepresented; you must not
 claim that you wrote the original software. If you use this software
 in a product, an acknowledgment in the product documentation would be
 appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be
 misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

using System;
using DotRecast.Core;

namespace DotRecast.Recast;

using static RcRecast;

public static class RcFilters
{
    /// Marks non-walkable spans as walkable if their maximum is within @p walkableClimb of the span below them.
    /// 
    /// This removes small obstacles that the agent would be able to walk over such as curbs, and also allows agents to move up
    /// structures such as stairs.
    /// This removes small obstacles and rasterization artifacts that the agent would be able to walk over
    /// such as curbs.  It also allows agents to move up terraced structures like stairs.
    /// 
    /// Obstacle spans are marked walkable if:
    /// <tt>obstacleSpan.smax - walkableSpan.smax < walkableClimb</tt>
    /// @warning Will override the effect of #rcFilterLedgeSpans.  If both filters are used, call #rcFilterLedgeSpans only
    /// after applying this filter.
    /// 
    /// @see rcHeightfield, rcConfig
    /// 
    /// @ingroup recast
    /// @param[in,out]	context			The build context to use during the operation.
    /// @param[in]		walkableClimb	Maximum ledge height that is considered to still be traversable. 
    /// [Limit: >=0] [Units: vx]
    /// @param[in,out]	heightfield		A fully built heightfield.  (All spans have been added.)
    public static void FilterLowHangingWalkableObstacles
    (
        RcContext     context,
        int           walkableClimb,
        RcHeightfield heightfield
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_FILTER_LOW_OBSTACLES);

        var xSize = heightfield.width;
        var zSize = heightfield.height;

        for (var z = 0; z < zSize; ++z)
        for (var x = 0; x < xSize; ++x)
        {
            uint previousSpan        = 0;
            var  previousWasWalkable = false;
            var  previousAreaID      = RC_NULL_AREA;

            // For each span in the column...
            for (var span = heightfield.spans[x + (z * xSize)]; span != 0; previousSpan = span, span = heightfield.Span(span).next)
            {
                var walkable = heightfield.Span(span).area != RC_NULL_AREA;

                // If current span is not walkable, but there is walkable span just below it and the height difference
                // is small enough for the agent to walk over, mark the current span as walkable too.
                if (!walkable && previousWasWalkable && heightfield.Span(span).smax - heightfield.Span(previousSpan).smax <= walkableClimb)
                    heightfield.Span(span).area = previousAreaID;

                // Copy the original walkable value regardless of whether we changed it.
                // This prevents multiple consecutive non-walkable spans from being erroneously marked as walkable.
                previousWasWalkable = walkable;
                previousAreaID      = heightfield.Span(span).area;
            }
        }
    }

    /// Marks spans that are ledges as not-walkable.
    /// 
    /// A ledge is a span with one or more neighbors whose maximum is further away than @p walkableClimb
    /// from the current span's maximum.
    /// This method removes the impact of the overestimation of conservative voxelization 
    /// so the resulting mesh will not have regions hanging in the air over ledges.
    /// 
    /// A span is a ledge if:
    /// <tt>rcAbs(currentSpan.smax - neighborSpan.smax) > walkableClimb</tt>
    /// @see rcHeightfield, rcConfig
    /// 
    /// @ingroup recast
    /// @param[in,out]	context				The build context to use during the operation.
    /// @param[in]		walkableHeight	Minimum floor to 'ceiling' height that will still allow the floor area to 
    /// be considered walkable. [Limit: >= 3] [Units: vx]
    /// @param[in]		walkableClimb	Maximum ledge height that is considered to still be traversable. 
    /// [Limit: >=0] [Units: vx]
    /// @param[in,out]	heightfield			A fully built heightfield.  (All spans have been added.)
    public static void FilterLedgeSpans
    (
        RcContext     context,
        int           walkableHeight,
        int           walkableClimb,
        RcHeightfield heightfield
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_FILTER_BORDER);

        var xSize = heightfield.width;
        var zSize = heightfield.height;
        var spans = heightfield.spans;
        var pool  = heightfield.spanPool;

        // Mark spans that are adjacent to a ledge as unwalkable..
        for (var z = 0; z < zSize; ++z)
        {
            var rowBase = z * xSize;

            for (var x = 0; x < xSize; ++x)
            for (var spanIndex = spans[x + rowBase]; spanIndex != 0; spanIndex = pool.Span(spanIndex).next)
            {
                // Skip non-walkable spans.
                ref var span = ref pool.Span(spanIndex);

                if (span.area == RC_NULL_AREA)
                    continue;

                var floor = span.smax;
                var ceiling = span.next != 0 ?
                                  pool.Span(span.next).smin :
                                  RC_SPAN_MAX_HEIGHT;

                var lowestNeighborFloorDifference   = RC_SPAN_MAX_HEIGHT;
                var lowestTraversableNeighborFloor  = floor;
                var highestTraversableNeighborFloor = floor;

                for (var direction = 0; direction < 4; ++direction)
                {
                    var neighborX = x + GetDirOffsetX(direction);
                    var neighborZ = z + GetDirOffsetY(direction);

                    if (neighborX < 0      ||
                        neighborZ < 0      ||
                        neighborX >= xSize ||
                        neighborZ >= zSize)
                    {
                        lowestNeighborFloorDifference = -walkableClimb - 1;
                        break;
                    }

                    var neighborSpanIndex = spans[neighborX + (neighborZ * xSize)];
                    var neighborCeiling = neighborSpanIndex != 0 ?
                                              pool.Span(neighborSpanIndex).smin :
                                              RC_SPAN_MAX_HEIGHT;

                    if (Math.Min(ceiling, neighborCeiling) - floor >= walkableHeight)
                    {
                        lowestNeighborFloorDifference = -walkableClimb - 1;
                        break;
                    }

                    for (; neighborSpanIndex != 0; neighborSpanIndex = pool.Span(neighborSpanIndex).next)
                    {
                        ref var neighborSpan  = ref pool.Span(neighborSpanIndex);
                        var     neighborFloor = neighborSpan.smax;

                        if (neighborFloor >= ceiling)
                            break;

                        neighborCeiling = neighborSpan.next != 0 ?
                                              pool.Span(neighborSpan.next).smin :
                                              RC_SPAN_MAX_HEIGHT;

                        if (Math.Min(ceiling, neighborCeiling) - Math.Max(floor, neighborFloor) < walkableHeight)
                            continue;

                        var neighborFloorDifference = neighborFloor - floor;
                        lowestNeighborFloorDifference = Math.Min(lowestNeighborFloorDifference, neighborFloorDifference);

                        if (Math.Abs(neighborFloorDifference) <= walkableClimb)
                        {
                            lowestTraversableNeighborFloor  = Math.Min(lowestTraversableNeighborFloor, neighborFloor);
                            highestTraversableNeighborFloor = Math.Max(highestTraversableNeighborFloor, neighborFloor);
                        }
                        else if (neighborFloorDifference < -walkableClimb)
                            break;
                    }

                    if (lowestNeighborFloorDifference < -walkableClimb)
                        break;
                }

                if (lowestNeighborFloorDifference                                    < -walkableClimb ||
                    highestTraversableNeighborFloor - lowestTraversableNeighborFloor > walkableClimb)
                    span.area = RC_NULL_AREA;
            }
        }
    }

    /// Marks walkable spans as not walkable if the clearance above the span is less than the specified walkableHeight.
    /// 
    /// For this filter, the clearance above the span is the distance from the span's 
    /// maximum to the minimum of the next higher span in the same column.
    /// If there is no higher span in the column, the clearance is computed as the
    /// distance from the top of the span to the maximum heightfield height.
    /// 
    /// @see rcHeightfield, rcConfig
    /// @ingroup recast
    /// 
    /// @param[in,out]	context			The build context to use during the operation.
    /// @param[in]		walkableHeight	Minimum floor to 'ceiling' height that will still allow the floor area to 
    /// be considered walkable. [Limit: >= 3] [Units: vx]
    /// @param[in,out]	heightfield		A fully built heightfield.  (All spans have been added.)
    public static void FilterWalkableLowHeightSpans
    (
        RcContext     context,
        int           walkableHeight,
        RcHeightfield heightfield
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_FILTER_WALKABLE);

        var xSize = heightfield.width;
        var zSize = heightfield.height;

        // Remove walkable flag from spans which do not have enough
        // space above them for the agent to stand there.
        for (var z = 0; z < zSize; ++z)
        for (var x = 0; x < xSize; ++x)
        for (var spanIndex = heightfield.spans[x + (z * xSize)]; spanIndex != 0; spanIndex = heightfield.Span(spanIndex).next)
        {
            ref var span  = ref heightfield.Span(spanIndex);
            var     floor = span.smax;
            var ceiling = span.next != 0 ?
                              heightfield.Span(span.next).smin :
                              RC_SPAN_MAX_HEIGHT;
            if (ceiling - floor < walkableHeight)
                span.area = RC_NULL_AREA;
        }
    }
}

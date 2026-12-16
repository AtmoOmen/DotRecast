/*
recast4j copyright (c) 2021 Piotr Piastucki piotr@jtilia.org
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
using System.Runtime.CompilerServices;
using DotRecast.Core;

namespace DotRecast.Recast;

using static RcRecast;

public static class RcCompacts
{
    private const int MAX_HEIGHT = RC_SPAN_MAX_HEIGHT;

    /// @}
    /// @name Compact Heightfield Functions
    /// @see rcCompactHeightfield
    /// @{
    /// Builds a compact heightfield representing open space, from a heightfield representing solid space.
    /// 
    /// This is just the beginning of the process of fully building a compact heightfield.
    /// Various filters may be applied, then the distance field and regions built.
    /// E.g: #rcBuildDistanceField and #rcBuildRegions
    /// 
    /// See the #rcConfig documentation for more information on the configuration parameters.
    /// 
    /// @see rcAllocCompactHeightfield, rcHeightfield, rcCompactHeightfield, rcConfig
    /// @ingroup recast
    /// 
    /// @param[in,out]	context				The build context to use during the operation.
    /// @param[in]		walkableHeight		Minimum floor to 'ceiling' height that will still allow the floor area 
    /// to be considered walkable. [Limit: >= 3] [Units: vx]
    /// @param[in]		walkableClimb		Maximum ledge height that is considered to still be traversable. 
    /// [Limit: >=0] [Units: vx]
    /// @param[in]		heightfield			The heightfield to be compacted.
    /// @param[out]		compactHeightfield	The resulting compact heightfield. (Must be pre-allocated.)
    /// @returns True if the operation completed successfully.
    public static RcCompactHeightfield BuildCompactHeightfield
    (
        RcContext     context,
        int           walkableHeight,
        int           walkableClimb,
        RcHeightfield heightfield
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_BUILD_COMPACTHEIGHTFIELD);

        var xSize     = heightfield.width;
        var zSize     = heightfield.height;
        var spanCount = GetHeightFieldSpanCount(heightfield);
        var cells     = GC.AllocateUninitializedArray<RcCompactCell>(xSize * zSize);
        var spans     = GC.AllocateUninitializedArray<RcCompactSpan>(spanCount);
        var areas     = GC.AllocateUninitializedArray<int>(spanCount);

        var currentCellIndex = 0;
        var numColumns       = xSize * zSize;

        for (var columnIndex = 0; columnIndex < numColumns; ++columnIndex)
        {
            var spanIndex = heightfield.spans[columnIndex];
            var tmpIdx    = currentCellIndex;
            var tmpCount  = 0;

            while (spanIndex != 0)
            {
                ref var span = ref heightfield.Span(spanIndex);

                if (span.area != RC_NULL_AREA)
                {
                    var bot = span.smax;
                    var top = span.next != 0 ?
                                  heightfield.Span(span.next).smin :
                                  MAX_HEIGHT;
                    var spanBuilder = new RcCompactSpanBuilder
                    {
                        y = Math.Clamp(bot,       0, MAX_HEIGHT),
                        h = Math.Clamp(top - bot, 0, MAX_HEIGHT)
                    };
                    spans[currentCellIndex] = spanBuilder.Build();
                    areas[currentCellIndex] = span.area;
                    currentCellIndex++;
                    tmpCount++;
                }

                spanIndex = span.next;
            }

            cells[columnIndex] = new(tmpIdx, tmpCount);
        }

        var maxLayerIndex = 0;

        for (var z = 0; z < zSize; ++z)
        {
            for (var x = 0; x < xSize; ++x)
            {
                var              column = x + (z * xSize);
                ref readonly var cell   = ref cells[column];

                for (var i = cell.index; i < cell.index + cell.count; ++i)
                {
                    var span = RcCompactSpanBuilder.NewBuilder(ref spans[i]);
                    SetCon
                    (
                        ref span,
                        0,
                        x > 0 ?
                            FindLayer(column - 1, span.y, span.h) :
                            RC_NOT_CONNECTED
                    );
                    SetCon
                    (
                        ref span,
                        1,
                        z + 1 < zSize ?
                            FindLayer(column + xSize, span.y, span.h) :
                            RC_NOT_CONNECTED
                    );
                    SetCon
                    (
                        ref span,
                        2,
                        x + 1 < xSize ?
                            FindLayer(column + 1, span.y, span.h) :
                            RC_NOT_CONNECTED
                    );
                    SetCon
                    (
                        ref span,
                        3,
                        z > 0 ?
                            FindLayer(column - xSize, span.y, span.h) :
                            RC_NOT_CONNECTED
                    );
                    spans[i] = span.Build();
                }
            }
        }

        if (maxLayerIndex >= RC_NOT_CONNECTED)
        {
            throw new Exception($"rcBuildCompactHeightfield: Heightfield has too many layers {maxLayerIndex} (max: {RC_NOT_CONNECTED - 1})");
        }

        var boundsMax = heightfield.bmax;
        boundsMax.Y += walkableHeight * heightfield.ch;
        return new()
        {
            width          = xSize,
            height         = zSize,
            borderSize     = heightfield.borderSize,
            spanCount      = spanCount,
            walkableHeight = walkableHeight,
            walkableClimb  = walkableClimb,
            bmin           = heightfield.bmin,
            bmax           = boundsMax,
            cs             = heightfield.cs,
            ch             = heightfield.ch,
            cells          = cells,
            spans          = spans,
            areas          = areas
        };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        int FindLayer
        (
            int column,
            int bottom,
            int height
        )
        {
            ref readonly var neighbor = ref cells[column];

            for (var layer = 0; layer < neighbor.count; ++layer)
            {
                ref readonly var other = ref spans[neighbor.index + layer];

                if (Math.Abs(other.y - bottom)                                               > walkableClimb ||
                    Math.Min(bottom + height, other.y + other.h) - Math.Max(bottom, other.y) < walkableHeight)
                {
                    continue;
                }

                if (layer < RC_NOT_CONNECTED)
                {
                    return layer;
                }

                maxLayerIndex = Math.Max(maxLayerIndex, layer);
            }

            return RC_NOT_CONNECTED;
        }
    }

    private static int GetHeightFieldSpanCount
    (
        RcHeightfield heightfield
    )
    {
        var numCols   = heightfield.width * heightfield.height;
        var spanCount = 0;
        for (var columnIndex = 0; columnIndex < numCols; ++columnIndex)
        for (var span = heightfield.spans[columnIndex]; span != 0; span = heightfield.Span(span).next)
            if (heightfield.Span(span).area != RC_NULL_AREA)
                spanCount++;

        return spanCount;
    }
}

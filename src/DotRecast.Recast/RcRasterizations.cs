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
using System.Numerics;
using DotRecast.Core;
using DotRecast.Core.Numerics;

namespace DotRecast.Recast;

using static RcRecast;

public static class RcRasterizations
{
    /// Check whether two bounding boxes overlap
    /// 
    /// @param[in]	aMin	Min axis extents of bounding box A
    /// @param[in]	aMax	Max axis extents of bounding box A
    /// @param[in]	bMin	Min axis extents of bounding box B
    /// @param[in]	bMax	Max axis extents of bounding box B
    /// @returns true if the two bounding boxes overlap.  False otherwise.
    private static bool OverlapBounds
    (
        RcVec3f aMin,
        RcVec3f aMax,
        RcVec3f bMin,
        RcVec3f bMax
    ) =>
        aMin.X <= bMax.X &&
        aMax.X >= bMin.X &&
        aMin.Y <= bMax.Y &&
        aMax.Y >= bMin.Y &&
        aMin.Z <= bMax.Z &&
        aMax.Z >= bMin.Z;

    /// Adds a span to the heightfield.  If the new span overlaps existing spans,
    /// it will merge the new span with the existing ones.
    /// 
    /// @param[in]	heightfield					Heightfield to add spans to
    /// @param[in]	x					The new span's column cell x index
    /// @param[in]	z					The new span's column cell z index
    /// @param[in]	min					The new span's minimum cell index
    /// @param[in]	max					The new span's maximum cell index
    /// @param[in]	areaID				The new span's area type ID
    /// @param[in]	flagMergeThreshold	How close two spans maximum extents need to be to merge area type IDs
    public static bool AddSpan
    (
        RcHeightfield heightfield,
        int           x,
        int           z,
        int           min,
        int           max,
        int           areaID,
        int           flagMergeThreshold
    )
    {
        ref var head     = ref heightfield.spans[x + (z * heightfield.width)];
        var     pool     = heightfield.spanPool;
        var     current  = head;
        uint    previous = 0;

        while (current                 != 0 &&
               pool.Span(current).smax < min)
        {
            previous = current;
            current  = pool.Span(current).next;
        }

        // 首个重叠区间原位扩展，只有完全分离的区间才需要分配新节点。
        if (current                 != 0 &&
            pool.Span(current).smin <= max)
        {
            ref var merged = ref pool.Span(current);
            min = Math.Min(min, merged.smin);
            var next = current;

            do
            {
                ref var span = ref pool.Span(next);
                var     diff = max - span.smax;

                if (diff < -flagMergeThreshold)
                    areaID = span.area;
                else if (diff <= flagMergeThreshold)
                    areaID = Math.Max(areaID, span.area);

                max = Math.Max(max, span.smax);

                var consumed = next;
                next = span.next;

                if (consumed != current)
                    pool.Free(consumed);
            }
            while (next                 != 0 &&
                   pool.Span(next).smin <= max);

            merged.smin = min;
            merged.smax = max;
            merged.area = areaID;
            merged.next = next;
            return true;
        }

        var index = pool.Alloc();
        pool.Span(index) = new()
        {
            smin = min,
            smax = max,
            area = areaID,
            next = current
        };

        if (previous == 0)
            head = index;
        else
            pool.Span(previous).next = index;

        return true;
    }

    /// Adds a span to the specified heightfield.
    /// 
    /// The span addition can be set to favor flags. If the span is merged to
    /// another span and the new @p spanMax is within @p flagMergeThreshold units
    /// from the existing span, the span flags are merged.
    /// 
    /// @ingroup recast
    /// @param[in,out]	context				The build context to use during the operation.
    /// @param[in,out]	heightfield			An initialized heightfield.
    /// @param[in]		x					The column x index where the span is to be added.
    /// [Limits: 0
    /// <
    /// =
    /// value
    /// < rcHeightfield::width]
    ///     @ param[ in] z The column z index where the span is to be added.
    ///     [ Limits:
    /// 0
    /// <
    /// =
    /// value
    /// < rcHeightfield::height]
    ///     @ param[ in] spanMin The minimum height of the span. [ Limit:
    /// < @p spanMax] [ Units: vx]
    ///     @ param[ in] spanMax The maximum height of the span. [ Limit:
    /// <
    /// =
    /// #
    /// RC_SPAN_MAX_HEIGHT
    /// ]
    /// [
    /// Units:
    /// vx
    /// ]
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// areaID
    /// The
    /// area
    /// id
    /// of
    /// the
    /// span.
    /// [
    /// Limit:
    /// <
    /// =
    /// #
    /// RC_WALKABLE_AREA
    /// )
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// flagMergeThreshold
    /// The
    /// merge
    /// threshold.
    /// [
    /// Limit:
    /// >
    /// = 0] [Units: vx]
    /// @returns True if the operation completed successfully.
    public static bool AddSpan
    (
        RcContext     context,
        RcHeightfield heightfield,
        int           x,
        int           z,
        short         spanMin,
        short         spanMax,
        char          areaID,
        int           flagMergeThreshold
    )
    {
#if DEBUG
        RcDebug.Assert(context);
#endif

        // Span is zero size or inverted size. Ignore.
        if (spanMin >= spanMax)
        {
            context.Log(RcLogCategory.RC_LOG_WARNING, "rcAddSpan: Adding a span with zero or negative size. Ignored.");
            return true;
        }

        if (!AddSpan(heightfield, x, z, spanMin, spanMax, areaID, flagMergeThreshold))
        {
            context.Log(RcLogCategory.RC_LOG_ERROR, "rcAddSpan: Out of memory.");
            return false;
        }

        return true;
    }


    /// Divides a convex polygon of max 12 vertices into two convex polygons
    /// across a separating axis.
    /// 
    /// @param[in]	inVerts			The input polygon vertices
    /// @param[in]	inVertsCount	The number of input polygon vertices
    /// @param[out]	outVerts1		Resulting polygon 1's vertices
    /// @param[out]	outVerts1Count	The number of resulting polygon 1 vertices
    /// @param[out]	outVerts2		Resulting polygon 2's vertices
    /// @param[out]	outVerts2Count	The number of resulting polygon 2 vertices
    /// @param[in]	axisOffset		THe offset along the specified axis
    /// @param[in]	axis			The separating axis
    private static void DividePoly
    (
        Span<Vector3> vertices,
        int           inVertsOffset,
        int           inVertsCount,
        int           outVerts1,
        out int       outVerts1Count,
        int           outVerts2,
        out int       outVerts2Count,
        float         axisOffset,
        int           axis
    )
    {
        var input     = vertices.Slice(inVertsOffset, inVertsCount);
        var poly1Vert = 0;
        var poly2Vert = 0;

        if (!input.IsEmpty)
        {
            var previous = input[^1];
            var isAxisX  = axis == RcAxis.RC_AXIS_X;
            var previousDelta = axisOffset -
                                (isAxisX ?
                                     previous.X :
                                     previous.Z);

            foreach (var point in input)
            {
                var delta = axisOffset -
                            (isAxisX ?
                                 point.X :
                                 point.Z);
                var crosses = (delta >= 0) != (previousDelta >= 0);

                if (crosses)
                {
                    var fraction     = previousDelta / (previousDelta - delta);
                    var intersection = previous + ((point - previous) * fraction);
                    vertices[outVerts1 + poly1Vert++] = intersection;
                    vertices[outVerts2 + poly2Vert++] = intersection;
                }

                if (delta > 0 ||
                    (!crosses &&
                     delta >= 0))
                    vertices[outVerts1 + poly1Vert++] = point;

                if (delta < 0 ||
                    (!crosses &&
                     delta <= 0))
                    vertices[outVerts2 + poly2Vert++] = point;

                previous      = point;
                previousDelta = delta;
            }
        }

        outVerts1Count = poly1Vert;
        outVerts2Count = poly2Vert;
    }

    /// Rasterize a single triangle to the heightfield.
    /// 
    /// This code is extremely hot, so much care should be given to maintaining maximum perf here.
    ///  
    /// @param[in] 	v0					Triangle vertex 0
    /// @param[in] 	v1					Triangle vertex 1
    /// @param[in] 	v2					Triangle vertex 2
    /// @param[in] 	areaID				The area ID to assign to the rasterized spans
    /// @param[in] 	heightfield			Heightfield to rasterize into
    /// @param[in] 	heightfieldBoundsMin	The min extents of the heightfield bounding box
    /// @param[in] 	heightfieldBoundsMax	The max extents of the heightfield bounding box
    /// @param[in] 	cellSize			The x and z axis size of a voxel in the heightfield
    /// @param[in] 	inverseCellSize		1 / cellSize
    /// @param[in] 	inverseCellHeight	1 / cellHeight
    /// @param[in] 	flagMergeThreshold	The threshold in which area flags will be merged
    private static void RasterizeTri
    (
        float[]       verts,
        int           v0,
        int           v1,
        int           v2,
        int           areaID,
        RcHeightfield heightfield,
        RcVec3f       heightfieldBoundsMin,
        RcVec3f       heightfieldBoundsMax,
        float         cellSize,
        float         inverseCellSize,
        float         inverseCellHeight,
        int           flagMergeThreshold
    )
    {
        // Calculate the bounding box of the triangle.
        var triBoundsMin = verts.ToVec3(v0 * 3);
        triBoundsMin = RcVec3f.Min(triBoundsMin, verts.ToVec3(v1 * 3));
        triBoundsMin = RcVec3f.Min(triBoundsMin, verts.ToVec3(v2 * 3));

        var triBoundsMax = verts.ToVec3(v0 * 3);
        triBoundsMax = RcVec3f.Max(triBoundsMax, verts.ToVec3(v1 * 3));
        triBoundsMax = RcVec3f.Max(triBoundsMax, verts.ToVec3(v2 * 3));

        // If the triangle does not touch the bounding box of the heightfield, skip the triangle.
        if (!OverlapBounds(triBoundsMin, triBoundsMax, heightfieldBoundsMin, heightfieldBoundsMax))
            return;

        var w  = heightfield.width;
        var h  = heightfield.height;
        var by = heightfieldBoundsMax.Y - heightfieldBoundsMin.Y;

        // Calculate the footprint of the triangle on the grid's y-axis
        var z0 = (int)MathF.Floor((triBoundsMin.Z - heightfieldBoundsMin.Z) * inverseCellSize);
        var z1 = (int)MathF.Floor((triBoundsMax.Z - heightfieldBoundsMin.Z) * inverseCellSize);

        // use -1 rather than 0 to cut the polygon properly at the start of the tile
        z0 = Math.Clamp(z0, -1, h - 1);
        z1 = Math.Clamp(z1, 0,  h - 1);

        // Clip the triangle into all grid cells it touches.
        Span<Vector3> buf   = stackalloc Vector3[7 * 4];
        var           @in   = 0;
        var           inRow = 7;
        var           p1    = 14;
        var           p2    = 21;

        var o0 = v0 * 3;
        var o1 = v1 * 3;
        var o2 = v2 * 3;
        buf[0] = new(verts[o0], verts[o0 + 1], verts[o0 + 2]);
        buf[1] = new(verts[o1], verts[o1 + 1], verts[o1 + 2]);
        buf[2] = new(verts[o2], verts[o2 + 1], verts[o2 + 2]);
        var nvIn = 3;

        for (var z = z0; z <= z1; ++z)
        {
            // Clip polygon to row. Store the remaining polygon as well
            var cellZ = heightfieldBoundsMin.Z                                   + (z * cellSize);
            DividePoly(buf, @in, nvIn, inRow, out var nvRow, p1, out nvIn, cellZ + cellSize, RcAxis.RC_AXIS_Z);
            (@in, p1) = (p1, @in);

            if (nvRow < 3)
                continue;

            if (z < 0)
                continue;

            // find X-axis bounds of the row
            var minX = buf[inRow].X;
            var maxX = minX;

            for (var i = 1; i < nvRow; ++i)
            {
                var v = buf[inRow + i].X;
                minX = MathF.Min(minX, v);
                maxX = MathF.Max(maxX, v);
            }

            var x0 = (int)MathF.Floor((minX - heightfieldBoundsMin.X) * inverseCellSize);
            var x1 = (int)MathF.Floor((maxX - heightfieldBoundsMin.X) * inverseCellSize);

            if (x1 < 0 ||
                x0 >= w)
                continue;

            x0 = Math.Clamp(x0, -1, w - 1);
            x1 = Math.Clamp(x1, 0,  w - 1);

            var nv2 = nvRow;

            for (var x = x0; x <= x1; ++x)
            {
                // Clip polygon to column. store the remaining polygon as well
                var cx = heightfieldBoundsMin.X                             + (x * cellSize);
                DividePoly(buf, inRow, nv2, p1, out var nv, p2, out nv2, cx + cellSize, RcAxis.RC_AXIS_X);
                (inRow, p2) = (p2, inRow);

                if (nv < 3)
                    continue;

                if (x < 0)
                    continue;

                // Calculate min and max of the span.
                var spanMin = buf[p1].Y;
                var spanMax = spanMin;

                for (var i = 1; i < nv; ++i)
                {
                    var y = buf[p1 + i].Y;
                    spanMin = MathF.Min(spanMin, y);
                    spanMax = MathF.Max(spanMax, y);
                }

                spanMin -= heightfieldBoundsMin.Y;
                spanMax -= heightfieldBoundsMin.Y;

                // Skip the span if it is outside the heightfield bbox
                if (spanMax < 0.0f)
                    continue;

                if (spanMin > by)
                    continue;

                // Clamp the span to the heightfield bbox.
                if (spanMin < 0.0f)
                    spanMin = 0;

                if (spanMax > by)
                    spanMax = by;

                // Snap the span to the heightfield height grid.
                var spanMinCellIndex = Math.Clamp((int)MathF.Floor(spanMin   * inverseCellHeight), 0,                    RC_SPAN_MAX_HEIGHT);
                var spanMaxCellIndex = Math.Clamp((int)MathF.Ceiling(spanMax * inverseCellHeight), spanMinCellIndex + 1, RC_SPAN_MAX_HEIGHT);

                AddSpan(heightfield, x, z, spanMinCellIndex, spanMaxCellIndex, areaID, flagMergeThreshold);
            }
        }
    }

    public static void RasterizeTriangleDirect
    (
        Vector3       v0,
        Vector3       v1,
        Vector3       v2,
        float         triMinX,
        float         triMaxX,
        float         triMinY,
        float         triMaxY,
        float         triMinZ,
        float         triMaxZ,
        int           areaID,
        RcHeightfield heightfield,
        float         inverseCellSize,
        float         inverseCellHeight,
        int           flagMergeThreshold
    )
    {
        var w                    = heightfield.width;
        var h                    = heightfield.height;
        var heightfieldBoundsMin = heightfield.bmin;
        var by                   = heightfield.bmax.Y - heightfieldBoundsMin.Y;
        var cellSize             = heightfield.cs;

        var z0 = (int)MathF.Floor((triMinZ - heightfieldBoundsMin.Z) * inverseCellSize);
        var z1 = (int)MathF.Floor((triMaxZ - heightfieldBoundsMin.Z) * inverseCellSize);

        if (z0 == z1 &&
            z0 >= 0  &&
            z0 < h)
        {
            var x0 = (int)MathF.Floor((triMinX - heightfieldBoundsMin.X) * inverseCellSize);
            var x1 = (int)MathF.Floor((triMaxX - heightfieldBoundsMin.X) * inverseCellSize);

            if (x0 == x1 &&
                x0 >= 0  &&
                x0 < w)
            {
                var spanMin = triMinY - heightfieldBoundsMin.Y;
                var spanMax = triMaxY - heightfieldBoundsMin.Y;

                if (spanMax < 0.0f ||
                    spanMin > by)
                    return;

                if (spanMin < 0.0f)
                    spanMin = 0f;

                if (spanMax > by)
                    spanMax = by;

                var spanMinCellIndex = Math.Clamp((int)MathF.Floor(spanMin   * inverseCellHeight), 0,                    RC_SPAN_MAX_HEIGHT);
                var spanMaxCellIndex = Math.Clamp((int)MathF.Ceiling(spanMax * inverseCellHeight), spanMinCellIndex + 1, RC_SPAN_MAX_HEIGHT);
                AddSpan(heightfield, x0, z0, spanMinCellIndex, spanMaxCellIndex, areaID, flagMergeThreshold);
                return;
            }
        }

        z0 = Math.Clamp(z0, -1, h - 1);
        z1 = Math.Clamp(z1, 0,  h - 1);

        var useInnerPlane = false;
        var planeA        = 0f;
        var planeB        = 0f;
        var planeC        = 0f;
        var halfDeltaY    = 0f;
        var stepX         = 0f;
        var e0A           = 0f;
        var e0B           = 0f;
        var e0C           = 0f;
        var e1A           = 0f;
        var e1B           = 0f;
        var e1C           = 0f;
        var e2A           = 0f;
        var e2B           = 0f;
        var e2C           = 0f;

        if (z1 - z0 >= 2)
        {
            var d1X = v1.X        - v0.X;
            var d1Y = v1.Y        - v0.Y;
            var d1Z = v1.Z        - v0.Z;
            var d2X = v2.X        - v0.X;
            var d2Y = v2.Y        - v0.Y;
            var d2Z = v2.Z        - v0.Z;
            var ny  = (d1Z * d2X) - (d1X * d2Z);

            if (MathF.Abs(ny) > 1e-4f)
            {
                var nx    = (d1Y * d2Z) - (d1Z * d2Y);
                var nz    = (d1X * d2Y) - (d1Y * d2X);
                var invNy = 1f / ny;
                planeA        = -nx * invNy;
                planeB        = -nz * invNy;
                planeC        = v0.Y - (planeA * v0.X) - (planeB * v0.Z);
                halfDeltaY    = 0.5f   * cellSize * (MathF.Abs(planeA) + MathF.Abs(planeB));
                stepX         = planeA * cellSize;
                useInnerPlane = true;

                var sign = ny > 0f ?
                               1f :
                               -1f;
                e0A = (v1.Z - v0.Z)  * sign;
                e0B = -(v1.X - v0.X) * sign;
                e0C = -(e0A * v0.X) - (e0B * v0.Z) + MathF.Min(0f, e0A * cellSize) + MathF.Min(0f, e0B * cellSize);

                e1A = (v2.Z - v1.Z)  * sign;
                e1B = -(v2.X - v1.X) * sign;
                e1C = -(e1A * v1.X) - (e1B * v1.Z) + MathF.Min(0f, e1A * cellSize) + MathF.Min(0f, e1B * cellSize);

                e2A = (v0.Z - v2.Z)  * sign;
                e2B = -(v0.X - v2.X) * sign;
                e2C = -(e2A * v2.X) - (e2B * v2.Z) + MathF.Min(0f, e2A * cellSize) + MathF.Min(0f, e2B * cellSize);
            }
        }

        Span<Vector3> buf   = stackalloc Vector3[7 * 4];
        var           @in   = 0;
        var           inRow = 7;
        var           p1    = 14;
        var           p2    = 21;

        buf[0] = v0;
        buf[1] = v1;
        buf[2] = v2;
        var nvIn = 3;

        for (var z = z0; z <= z1; ++z)
        {
            var cellZ = heightfieldBoundsMin.Z                                   + (z * cellSize);
            DividePoly(buf, @in, nvIn, inRow, out var nvRow, p1, out nvIn, cellZ + cellSize, RcAxis.RC_AXIS_Z);
            (@in, p1) = (p1, @in);

            if (nvRow < 3)
                continue;

            if (z < 0)
                continue;

            var minX = buf[inRow].X;
            var maxX = minX;

            for (var i = 1; i < nvRow; ++i)
            {
                var v = buf[inRow + i].X;
                minX = MathF.Min(minX, v);
                maxX = MathF.Max(maxX, v);
            }

            var x0 = (int)MathF.Floor((minX - heightfieldBoundsMin.X) * inverseCellSize);
            var x1 = (int)MathF.Floor((maxX - heightfieldBoundsMin.X) * inverseCellSize);

            if (x1 < 0 ||
                x0 >= w)
                continue;

            x0 = Math.Clamp(x0, -1, w - 1);
            x1 = Math.Clamp(x1, 0,  w - 1);

            var innerX0 = 1;
            var innerX1 = 0;

            if (useInnerPlane && x1 - x0 >= 3)
            {
                var minInnerWorldX = float.NegativeInfinity;
                var maxInnerWorldX = float.PositiveInfinity;

                if (TightenInnerXBounds(e0A, e0B, e0C, cellZ, ref minInnerWorldX, ref maxInnerWorldX) &&
                    TightenInnerXBounds(e1A, e1B, e1C, cellZ, ref minInnerWorldX, ref maxInnerWorldX) &&
                    TightenInnerXBounds(e2A, e2B, e2C, cellZ, ref minInnerWorldX, ref maxInnerWorldX) &&
                    minInnerWorldX <= maxInnerWorldX)
                {
                    innerX0 = Math.Max(Math.Max(0, x0), (int)MathF.Ceiling((minInnerWorldX - heightfieldBoundsMin.X) * inverseCellSize));
                    innerX1 = Math.Min(x1, (int)MathF.Floor((maxInnerWorldX                - heightfieldBoundsMin.X) * inverseCellSize));
                }
            }

            var nv2 = nvRow;

            if (innerX1 - innerX0 >= 1)
            {
                for (var x = x0; x < innerX0; ++x)
                {
                    var cx = heightfieldBoundsMin.X                             + (x * cellSize);
                    DividePoly(buf, inRow, nv2, p1, out var nv, p2, out nv2, cx + cellSize, RcAxis.RC_AXIS_X);
                    (inRow, p2) = (p2, inRow);

                    if (nv < 3 ||
                        x  < 0)
                        continue;

                    AddClippedPolySpan(buf, p1, nv, heightfieldBoundsMin.Y, by, inverseCellHeight, areaID, heightfield, x, z, flagMergeThreshold);
                }

                var yCenter = (planeA * (heightfieldBoundsMin.X + ((innerX0 + 0.5f) * cellSize))) +
                              (planeB * (cellZ                  + (0.5f             * cellSize))) +
                              planeC;

                for (var x = innerX0; x <= innerX1; ++x)
                {
                    var spanMin = MathF.Max(triMinY, yCenter - halfDeltaY) - heightfieldBoundsMin.Y;
                    var spanMax = MathF.Min(triMaxY, yCenter + halfDeltaY) - heightfieldBoundsMin.Y;
                    yCenter += stepX;

                    if (spanMax < 0.0f ||
                        spanMin > by)
                        continue;

                    if (spanMin < 0.0f)
                        spanMin = 0f;

                    if (spanMax > by)
                        spanMax = by;

                    var spanMinCellIndex = Math.Clamp((int)MathF.Floor(spanMin   * inverseCellHeight), 0,                    RC_SPAN_MAX_HEIGHT);
                    var spanMaxCellIndex = Math.Clamp((int)MathF.Ceiling(spanMax * inverseCellHeight), spanMinCellIndex + 1, RC_SPAN_MAX_HEIGHT);
                    AddSpan(heightfield, x, z, spanMinCellIndex, spanMaxCellIndex, areaID, flagMergeThreshold);
                }

                if (innerX1 < x1 && nv2 >= 3)
                {
                    var splitX = heightfieldBoundsMin.X + ((innerX1 + 1) * cellSize);
                    DividePoly(buf, inRow, nv2, p1, out _, p2, out nv2, splitX, RcAxis.RC_AXIS_X);
                    (inRow, p2) = (p2, inRow);

                    for (var x = innerX1 + 1; x <= x1 && nv2 >= 3; ++x)
                    {
                        var cx = heightfieldBoundsMin.X                             + (x * cellSize);
                        DividePoly(buf, inRow, nv2, p1, out var nv, p2, out nv2, cx + cellSize, RcAxis.RC_AXIS_X);
                        (inRow, p2) = (p2, inRow);

                        if (nv < 3)
                            continue;

                        AddClippedPolySpan(buf, p1, nv, heightfieldBoundsMin.Y, by, inverseCellHeight, areaID, heightfield, x, z, flagMergeThreshold);
                    }
                }
            }
            else
            {
                for (var x = x0; x <= x1; ++x)
                {
                    var cx = heightfieldBoundsMin.X                             + (x * cellSize);
                    DividePoly(buf, inRow, nv2, p1, out var nv, p2, out nv2, cx + cellSize, RcAxis.RC_AXIS_X);
                    (inRow, p2) = (p2, inRow);

                    if (nv < 3 ||
                        x  < 0)
                        continue;

                    AddClippedPolySpan(buf, p1, nv, heightfieldBoundsMin.Y, by, inverseCellHeight, areaID, heightfield, x, z, flagMergeThreshold);
                }
            }
        }
    }

    private static bool TightenInnerXBounds
    (
        float     edgeA,
        float     edgeB,
        float     edgeC,
        float     cellZ,
        ref float minX,
        ref float maxX
    )
    {
        var rhs = -((edgeB * cellZ) + edgeC);

        switch (edgeA)
        {
            case > 1e-8f:
            {
                var bound = rhs / edgeA;
                if (bound > minX)
                    minX = bound;
                return true;
            }
            case < -1e-8f:
            {
                var bound = rhs / edgeA;
                if (bound < maxX)
                    maxX = bound;
                return true;
            }
            default:
                return rhs <= 0f;
        }
    }

    private static void AddClippedPolySpan
    (
        Span<Vector3> buf,
        int           polyOffset,
        int           nv,
        float         bminY,
        float         by,
        float         inverseCellHeight,
        int           areaID,
        RcHeightfield heightfield,
        int           x,
        int           z,
        int           flagMergeThreshold
    )
    {
        var spanMin = buf[polyOffset].Y;
        var spanMax = spanMin;

        for (var i = 1; i < nv; ++i)
        {
            var y = buf[polyOffset + i].Y;
            spanMin = MathF.Min(spanMin, y);
            spanMax = MathF.Max(spanMax, y);
        }

        spanMin -= bminY;
        spanMax -= bminY;

        if (spanMax < 0.0f ||
            spanMin > by)
            return;

        if (spanMin < 0.0f)
            spanMin = 0f;

        if (spanMax > by)
            spanMax = by;

        var spanMinCellIndex = Math.Clamp((int)MathF.Floor(spanMin   * inverseCellHeight), 0,                    RC_SPAN_MAX_HEIGHT);
        var spanMaxCellIndex = Math.Clamp((int)MathF.Ceiling(spanMax * inverseCellHeight), spanMinCellIndex + 1, RC_SPAN_MAX_HEIGHT);

        AddSpan(heightfield, x, z, spanMinCellIndex, spanMaxCellIndex, areaID, flagMergeThreshold);
    }

    /// Rasterizes a single triangle into the specified heightfield.
    /// 
    /// Calling this for each triangle in a mesh is less efficient than calling rcRasterizeTriangles
    /// 
    /// No spans will be added if the triangle does not overlap the heightfield grid.
    /// 
    /// @see rcHeightfield
    /// @ingroup recast
    /// @param[in,out]	context				The build context to use during the operation.
    /// @param[in]		v0					Triangle vertex 0 [(x, y, z)]
    /// @param[in]		v1					Triangle vertex 1 [(x, y, z)]
    /// @param[in]		v2					Triangle vertex 2 [(x, y, z)]
    /// @param[in]		areaID				The area id of the triangle. [Limit:
    /// <
    /// =
    /// #
    /// RC_WALKABLE_AREA
    /// ]
    /// @
    /// param
    /// [
    /// in
    /// ,
    /// out
    /// ]
    /// heightfield
    /// An
    /// initialized
    /// heightfield.
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// flagMergeThreshold
    /// The
    /// distance
    /// where
    /// the
    /// walkable
    /// flag
    /// is
    /// favored
    /// over
    /// the
    /// non-walkable
    /// flag.
    /// [
    /// Limit:
    /// >
    /// = 0] [Units: vx]
    /// @returns True if the operation completed successfully.
    public static void RasterizeTriangle
    (
        RcContext     context,
        float[]       verts,
        int           v0,
        int           v1,
        int           v2,
        int           areaID,
        RcHeightfield heightfield,
        int           flagMergeThreshold
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_RASTERIZE_TRIANGLES);

        // Rasterize the single triangle.
        var inverseCellSize   = 1.0f / heightfield.cs;
        var inverseCellHeight = 1.0f / heightfield.ch;
        RasterizeTri
        (
            verts,
            v0,
            v1,
            v2,
            areaID,
            heightfield,
            heightfield.bmin,
            heightfield.bmax,
            heightfield.cs,
            inverseCellSize,
            inverseCellHeight,
            flagMergeThreshold
        );
    }

    /// Rasterizes an indexed triangle mesh into the specified heightfield.
    /// 
    /// Spans will only be added for triangles that overlap the heightfield grid.
    ///  
    /// @see rcHeightfield
    /// @ingroup recast
    /// @param[in,out]	context				The build context to use during the operation.
    /// @param[in]		verts				The vertices. [(x, y, z) * @p nv]
    /// @param[in]		numVerts			The number of vertices. (unused) TODO (graham): Remove in next major release
    /// @param[in]		tris				The triangle indices. [(vertA, vertB, vertC) * @p nt]
    /// @param[in]		triAreaIDs			The area id's of the triangles. [Limit:
    /// <
    /// =
    /// #
    /// RC_WALKABLE_AREA
    /// ]
    /// [
    /// Size:
    /// @
    /// p
    /// nt
    /// ]
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// numTris
    /// The
    /// number
    /// of
    /// triangles.
    /// @
    /// param
    /// [
    /// in
    /// ,
    /// out
    /// ]
    /// heightfield
    /// An
    /// initialized
    /// heightfield.
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// flagMergeThreshold
    /// The
    /// distance
    /// where
    /// the
    /// walkable
    /// flag
    /// is
    /// favored
    /// over
    /// the
    /// non-walkable
    /// flag.
    /// [
    /// Limit:
    /// >
    /// = 0] [Units: vx]
    /// @returns True if the operation completed successfully.
    public static void RasterizeTriangles
    (
        RcContext     context,
        float[]       verts,
        int[]         tris,
        int[]         triAreaIDs,
        int           numTris,
        RcHeightfield heightfield,
        int           flagMergeThreshold
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_RASTERIZE_TRIANGLES);

        var inverseCellSize   = 1.0f / heightfield.cs;
        var inverseCellHeight = 1.0f / heightfield.ch;

        for (var triIndex = 0; triIndex < numTris; ++triIndex)
        {
            var v0 = tris[(triIndex * 3) + 0];
            var v1 = tris[(triIndex * 3) + 1];
            var v2 = tris[(triIndex * 3) + 2];
            RasterizeTri
            (
                verts,
                v0,
                v1,
                v2,
                triAreaIDs[triIndex],
                heightfield,
                heightfield.bmin,
                heightfield.bmax,
                heightfield.cs,
                inverseCellSize,
                inverseCellHeight,
                flagMergeThreshold
            );
        }
    }

    /// Rasterizes a triangle list into the specified heightfield.
    /// 
    /// Expects each triangle to be specified as three sequential vertices of 3 floats.
    /// 
    /// Spans will only be added for triangles that overlap the heightfield grid.
    /// 
    /// @see rcHeightfield
    /// @ingroup recast
    /// @param[in,out]	context				The build context to use during the operation.
    /// @param[in]		verts				The triangle vertices. [(ax, ay, az, bx, by, bz, cx, by, cx) * @p nt]
    /// @param[in]		triAreaIDs			The area id's of the triangles. [Limit:
    /// <
    /// =
    /// #
    /// RC_WALKABLE_AREA
    /// ]
    /// [
    /// Size:
    /// @
    /// p
    /// nt
    /// ]
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// numTris
    /// The
    /// number
    /// of
    /// triangles.
    /// @
    /// param
    /// [
    /// in
    /// ,
    /// out
    /// ]
    /// heightfield
    /// An
    /// initialized
    /// heightfield.
    /// @
    /// param
    /// [
    /// in
    /// ]
    /// flagMergeThreshold
    /// The
    /// distance
    /// where
    /// the
    /// walkable
    /// flag
    /// is
    /// favored
    /// over
    /// the
    /// non-walkable
    /// flag.
    /// [
    /// Limit:
    /// >
    /// = 0] [Units: vx]
    /// @returns True if the operation completed successfully.
    public static void RasterizeTriangles
    (
        RcContext     context,
        float[]       verts,
        int[]         triAreaIDs,
        int           numTris,
        RcHeightfield heightfield,
        int           flagMergeThreshold
    )
    {
        using var timer = context.ScopedTimer(RcTimerLabel.RC_TIMER_RASTERIZE_TRIANGLES);

        var inverseCellSize   = 1.0f / heightfield.cs;
        var inverseCellHeight = 1.0f / heightfield.ch;

        for (var triIndex = 0; triIndex < numTris; ++triIndex)
        {
            var v0 = (triIndex * 3) + 0;
            var v1 = (triIndex * 3) + 1;
            var v2 = (triIndex * 3) + 2;
            RasterizeTri
            (
                verts,
                v0,
                v1,
                v2,
                triAreaIDs[triIndex],
                heightfield,
                heightfield.bmin,
                heightfield.bmax,
                heightfield.cs,
                inverseCellSize,
                inverseCellHeight,
                flagMergeThreshold
            );
        }
    }
}

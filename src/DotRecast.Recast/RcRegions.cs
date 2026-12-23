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
using System.Collections.Generic;
using System.Runtime.InteropServices;
using DotRecast.Core;

namespace DotRecast.Recast;

using static RcRecast;

public static class RcRegions
{
    private const int RC_NULL_NEI = 0xffff;

    private const int LEVEL_STACK_COUNT = 8;

    public sealed class WatershedWorkspace
    {
        internal readonly List<RcLevelStackEntry>[] Levels  = new List<RcLevelStackEntry>[LEVEL_STACK_COUNT];
        internal readonly List<RcLevelStackEntry>   Flood   = new(256);
        internal readonly List<RcDirtyEntry>        Changes = [];

        internal int[] Regions   = [];
        internal int[] Distances = [];

        public WatershedWorkspace()
        {
            for (var i = 0; i < Levels.Length; ++i)
            {
                Levels[i] = new(256);
            }
        }
    }

    public static int CalculateDistanceField
    (
        RcCompactHeightfield chf,
        int[]                src
    )
    {
        var w = chf.width;
        var h = chf.height;

        // Init distance and points.
        for (var i = 0; i < chf.spanCount; ++i)
            src[i] = 0xffff;

        // Mark boundary cells.
        for (var y = 0; y < h; ++y)
        for (var x = 0; x < w; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                ref var s    = ref chf.spans[i];
                var     area = chf.areas[i];

                var nc = 0;

                for (var dir = 0; dir < 4; ++dir)
                    if (GetCon(s, dir) != RC_NOT_CONNECTED)
                    {
                        var ax = x                              + GetDirOffsetX(dir);
                        var ay = y                              + GetDirOffsetY(dir);
                        var ai = chf.cells[ax + (ay * w)].index + GetCon(s, dir);
                        if (area == chf.areas[ai])
                            nc++;
                    }

                if (nc != 4)
                    src[i] = 0;
            }
        }

        // Pass 1
        for (var y = 0; y < h; ++y)
        for (var x = 0; x < w; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                ref var s = ref chf.spans[i];

                if (GetCon(s, 0) != RC_NOT_CONNECTED)
                {
                    // (-1,0)
                    var     ax  = x                              + GetDirOffsetX(0);
                    var     ay  = y                              + GetDirOffsetY(0);
                    var     ai  = chf.cells[ax + (ay * w)].index + GetCon(s, 0);
                    ref var @as = ref chf.spans[ai];
                    if (src[ai] + 2 < src[i])
                        src[i] = src[ai] + 2;

                    // (-1,-1)
                    if (GetCon(@as, 3) != RC_NOT_CONNECTED)
                    {
                        var aax = ax                               + GetDirOffsetX(3);
                        var aay = ay                               + GetDirOffsetY(3);
                        var aai = chf.cells[aax + (aay * w)].index + GetCon(@as, 3);
                        if (src[aai] + 3 < src[i])
                            src[i] = src[aai] + 3;
                    }
                }

                if (GetCon(s, 3) != RC_NOT_CONNECTED)
                {
                    // (0,-1)
                    var     ax  = x                              + GetDirOffsetX(3);
                    var     ay  = y                              + GetDirOffsetY(3);
                    var     ai  = chf.cells[ax + (ay * w)].index + GetCon(s, 3);
                    ref var @as = ref chf.spans[ai];
                    if (src[ai] + 2 < src[i])
                        src[i] = src[ai] + 2;

                    // (1,-1)
                    if (GetCon(@as, 2) != RC_NOT_CONNECTED)
                    {
                        var aax = ax                               + GetDirOffsetX(2);
                        var aay = ay                               + GetDirOffsetY(2);
                        var aai = chf.cells[aax + (aay * w)].index + GetCon(@as, 2);
                        if (src[aai] + 3 < src[i])
                            src[i] = src[aai] + 3;
                    }
                }
            }
        }

        // Pass 2
        for (var y = h - 1; y >= 0; --y)
        for (var x = w - 1; x >= 0; --x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                ref var s = ref chf.spans[i];

                if (GetCon(s, 2) != RC_NOT_CONNECTED)
                {
                    // (1,0)
                    var     ax  = x                              + GetDirOffsetX(2);
                    var     ay  = y                              + GetDirOffsetY(2);
                    var     ai  = chf.cells[ax + (ay * w)].index + GetCon(s, 2);
                    ref var @as = ref chf.spans[ai];
                    if (src[ai] + 2 < src[i])
                        src[i] = src[ai] + 2;

                    // (1,1)
                    if (GetCon(@as, 1) != RC_NOT_CONNECTED)
                    {
                        var aax = ax                               + GetDirOffsetX(1);
                        var aay = ay                               + GetDirOffsetY(1);
                        var aai = chf.cells[aax + (aay * w)].index + GetCon(@as, 1);
                        if (src[aai] + 3 < src[i])
                            src[i] = src[aai] + 3;
                    }
                }

                if (GetCon(s, 1) != RC_NOT_CONNECTED)
                {
                    // (0,1)
                    var     ax  = x                              + GetDirOffsetX(1);
                    var     ay  = y                              + GetDirOffsetY(1);
                    var     ai  = chf.cells[ax + (ay * w)].index + GetCon(s, 1);
                    ref var @as = ref chf.spans[ai];
                    if (src[ai] + 2 < src[i])
                        src[i] = src[ai] + 2;

                    // (-1,1)
                    if (GetCon(@as, 0) != RC_NOT_CONNECTED)
                    {
                        var aax = ax                               + GetDirOffsetX(0);
                        var aay = ay                               + GetDirOffsetY(0);
                        var aai = chf.cells[aax + (aay * w)].index + GetCon(@as, 0);
                        if (src[aai] + 3 < src[i])
                            src[i] = src[aai] + 3;
                    }
                }
            }
        }

        var maxDist = 0;
        for (var i = 0; i < chf.spanCount; ++i)
            maxDist = Math.Max(src[i], maxDist);

        return maxDist;
    }

    private static int[] BoxBlur
    (
        RcCompactHeightfield chf,
        int                  thr,
        int[]                src
    )
    {
        var w   = chf.width;
        var h   = chf.height;
        var dst = new int[chf.spanCount];

        thr *= 2;

        for (var y = 0; y < h; ++y)
        for (var x = 0; x < w; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                ref var s  = ref chf.spans[i];
                var     cd = src[i];

                if (cd <= thr)
                {
                    dst[i] = cd;
                    continue;
                }

                var d = cd;

                for (var dir = 0; dir < 4; ++dir)
                    if (GetCon(s, dir) != RC_NOT_CONNECTED)
                    {
                        var ax = x                              + GetDirOffsetX(dir);
                        var ay = y                              + GetDirOffsetY(dir);
                        var ai = chf.cells[ax + (ay * w)].index + GetCon(s, dir);
                        d += src[ai];

                        ref var @as  = ref chf.spans[ai];
                        var     dir2 = (dir + 1) & 0x3;

                        if (GetCon(@as, dir2) != RC_NOT_CONNECTED)
                        {
                            var ax2 = ax                               + GetDirOffsetX(dir2);
                            var ay2 = ay                               + GetDirOffsetY(dir2);
                            var ai2 = chf.cells[ax2 + (ay2 * w)].index + GetCon(@as, dir2);
                            d += src[ai2];
                        }
                        else
                            d += cd;
                    }
                    else
                        d += cd * 2;

                dst[i] = (d + 5) / 9;
            }
        }

        return dst;
    }

    private static bool FloodRegion
    (
        int                     x,
        int                     y,
        int                     i,
        int                     level,
        int                     r,
        RcCompactHeightfield    chf,
        int[]                   srcReg,
        int[]                   srcDist,
        List<RcLevelStackEntry> stack
    )
    {
        var w = chf.width;

        var area = chf.areas[i];

        // Flood fill mark region.
        stack.Clear();
        stack.Add(new RcLevelStackEntry(x, y, i));
        srcReg[i]  = r;
        srcDist[i] = 0;

        var lev = level >= 2 ?
                      level - 2 :
                      0;
        var count = 0;

        while (stack.Count > 0)
        {
            var back = stack[^1];
            var cx   = back.x;
            var cy   = back.y;
            var ci   = back.index;
            stack.RemoveAt(stack.Count - 1);


            ref var cs = ref chf.spans[ci];

            // Check if any of the neighbours already have a valid region set.
            var ar = 0;

            for (var dir = 0; dir < 4; ++dir)
                // 8 connected
                if (GetCon(cs, dir) != RC_NOT_CONNECTED)
                {
                    var ax = cx                             + GetDirOffsetX(dir);
                    var ay = cy                             + GetDirOffsetY(dir);
                    var ai = chf.cells[ax + (ay * w)].index + GetCon(cs, dir);
                    if (chf.areas[ai] != area)
                        continue;

                    var nr = srcReg[ai];
                    if ((nr & RC_BORDER_REG) != 0)
                        continue;

                    if (nr != 0 && nr != r)
                    {
                        ar = nr;
                        break;
                    }

                    ref var @as = ref chf.spans[ai];

                    var dir2 = (dir + 1) & 0x3;

                    if (GetCon(@as, dir2) != RC_NOT_CONNECTED)
                    {
                        var ax2 = ax                               + GetDirOffsetX(dir2);
                        var ay2 = ay                               + GetDirOffsetY(dir2);
                        var ai2 = chf.cells[ax2 + (ay2 * w)].index + GetCon(@as, dir2);
                        if (chf.areas[ai2] != area)
                            continue;

                        var nr2 = srcReg[ai2];

                        if (nr2 != 0 && nr2 != r)
                        {
                            ar = nr2;
                            break;
                        }
                    }
                }

            if (ar != 0)
            {
                srcReg[ci] = 0;
                continue;
            }

            count++;

            // Expand neighbours.
            for (var dir = 0; dir < 4; ++dir)
                if (GetCon(cs, dir) != RC_NOT_CONNECTED)
                {
                    var ax = cx                             + GetDirOffsetX(dir);
                    var ay = cy                             + GetDirOffsetY(dir);
                    var ai = chf.cells[ax + (ay * w)].index + GetCon(cs, dir);
                    if (chf.areas[ai] != area)
                        continue;

                    if (chf.dist[ai] >= lev && srcReg[ai] == 0)
                    {
                        srcReg[ai]  = r;
                        srcDist[ai] = 0;
                        stack.Add(new RcLevelStackEntry(ax, ay, ai));
                    }
                }
        }

        return count > 0;
    }

    private static void ExpandRegions
    (
        int                     maxIter,
        int                     level,
        RcCompactHeightfield    chf,
        int[]                   srcReg,
        int[]                   srcDist,
        List<RcLevelStackEntry> stack,
        List<RcDirtyEntry>      dirtyEntries,
        bool                    fillStack
    )
    {
        var w = chf.width;
        var h = chf.height;

        if (fillStack)
        {
            // Find cells revealed by the raised level.
            stack.Clear();

            for (var y = 0; y < h; ++y)
            for (var x = 0; x < w; ++x)
            {
                ref var c = ref chf.cells[x + (y * w)];
                for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
                    if (chf.dist[i] >= level && srcReg[i] == 0 && chf.areas[i] != RC_NULL_AREA)
                        stack.Add(new RcLevelStackEntry(x, y, i));
            }
        }

        var entries   = CollectionsMarshal.AsSpan(stack);
        var remaining = entries.Length;
        var iteration = 0;

        while (remaining > 0)
        {
            var pending = 0;
            dirtyEntries.Clear();

            // 保留未分配格子的原始顺序，整轮结束后再提交区域变更。
            for (var j = 0; j < remaining; ++j)
            {
                var entry = entries[j];
                var i     = entry.index;

                if (srcReg[i] != 0)
                {
                    continue;
                }

                var              region   = 0;
                var              distance = 0xffff;
                var              area     = chf.areas[i];
                ref readonly var span     = ref chf.spans[i];

                for (var dir = 0; dir < 4; ++dir)
                {
                    var connection = GetCon(span, dir);

                    if (connection == RC_NOT_CONNECTED)
                    {
                        continue;
                    }

                    var x         = entry.x                      + GetDirOffsetX(dir);
                    var y         = entry.y                      + GetDirOffsetY(dir);
                    var neighbor  = chf.cells[x + (y * w)].index + connection;
                    var candidate = srcReg[neighbor];

                    if (candidate                   <= 0    ||
                        (candidate & RC_BORDER_REG) != 0    ||
                        chf.areas[neighbor]         != area ||
                        srcDist[neighbor] + 2       >= distance)
                    {
                        continue;
                    }

                    region   = candidate;
                    distance = srcDist[neighbor] + 2;
                }

                if (region == 0)
                {
                    entries[pending++] = entry;
                    continue;
                }

                dirtyEntries.Add(new(i, region, distance));
            }

            remaining = pending;

            if (dirtyEntries.Count == 0)
            {
                break;
            }

            foreach (ref readonly var change in CollectionsMarshal.AsSpan(dirtyEntries))
            {
                srcReg[change.index]  = change.region;
                srcDist[change.index] = change.distance2;
            }

            if (level       > 0 &&
                ++iteration >= maxIter)
            {
                break;
            }
        }

        stack.RemoveRange(remaining, stack.Count - remaining);
    }

    private static void SortCellsByLevel
    (
        int                       startLevel,
        RcCompactHeightfield      chf,
        int[]                     srcReg,
        List<RcLevelStackEntry>[] stacks
    )
    {
        var w = chf.width;
        var h = chf.height;
        startLevel >>= 1;

        foreach (var stack in stacks)
        {
            stack.Clear();
        }

        // put all cells in the level range into the appropriate stacks
        for (var y = 0; y < h; ++y)
        for (var x = 0; x < w; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                if (chf.areas[i] == RC_NULL_AREA || srcReg[i] != 0)
                    continue;

                var level = chf.dist[i] >> 1;
                var sId   = startLevel - level;
                if (sId >= stacks.Length)
                    continue;

                if (sId < 0)
                    sId = 0;

                stacks[sId].Add(new RcLevelStackEntry(x, y, i));
            }
        }
    }

    private static void AppendStacks
    (
        List<RcLevelStackEntry> srcStack,
        List<RcLevelStackEntry> dstStack,
        int[]                   srcReg
    )
    {
        foreach (var entry in srcStack)
        {
            if (srcReg[entry.index] == 0)
            {
                dstStack.Add(entry);
            }
        }
    }


    private static void RemoveAdjacentNeighbours
    (
        RcRegion reg
    )
    {
        // Remove adjacent duplicates.
        for (var i = 0; i < reg.connections.Count && reg.connections.Count > 1;)
        {
            var ni = (i + 1) % reg.connections.Count;
            if (reg.connections[i] == reg.connections[ni])
                reg.connections.RemoveAt(i);
            else
                ++i;
        }
    }

    private static void ReplaceNeighbour
    (
        RcRegion reg,
        int      oldId,
        int      newId
    )
    {
        var neiChanged = false;

        for (var i = 0; i < reg.connections.Count; ++i)
            if (reg.connections[i] == oldId)
            {
                reg.connections[i] = newId;
                neiChanged         = true;
            }

        for (var i = 0; i < reg.floors.Count; ++i)
            if (reg.floors[i] == oldId)
                reg.floors[i] = newId;

        if (neiChanged)
            RemoveAdjacentNeighbours(reg);
    }

    private static bool CanMergeWithRegion
    (
        RcRegion rega,
        RcRegion regb
    )
    {
        if (rega.areaType != regb.areaType)
            return false;

        var count = 0;

        foreach (var connection in rega.connections)
        {
            if (connection == regb.id &&
                ++count    > 1)
            {
                return false;
            }
        }

        return !rega.floors.Contains(regb.id);
    }

    private static void AddUniqueFloorRegion
    (
        RcRegion reg,
        int      n
    )
    {
        if (!reg.floors.Contains(n))
            reg.floors.Add(n);
    }

    private static bool MergeRegions
    (
        RcRegion rega,
        RcRegion regb
    )
    {
        var aid = rega.id;
        var bid = regb.id;

        // Duplicate current neighbourhood.
        var acon = new List<int>(rega.connections);
        var bcon = regb.connections;

        // Find insertion point on A.
        var insa = -1;

        for (var i = 0; i < acon.Count; ++i)
            if (acon[i] == bid)
            {
                insa = i;
                break;
            }

        if (insa == -1)
            return false;

        // Find insertion point on B.
        var insb = -1;

        for (var i = 0; i < bcon.Count; ++i)
            if (bcon[i] == aid)
            {
                insb = i;
                break;
            }

        if (insb == -1)
            return false;

        // Merge neighbours.
        rega.connections.Clear();
        for (int i = 0, ni = acon.Count; i < ni - 1; ++i)
            rega.connections.Add(acon[(insa + 1 + i) % ni]);

        for (int i = 0, ni = bcon.Count; i < ni - 1; ++i)
            rega.connections.Add(bcon[(insb + 1 + i) % ni]);

        RemoveAdjacentNeighbours(rega);

        foreach (var floor in regb.floors)
        {
            AddUniqueFloorRegion(rega, floor);
        }

        rega.spanCount += regb.spanCount;
        regb.spanCount =  0;
        regb.connections.Clear();

        return true;
    }

    private static bool IsRegionConnectedToBorder
    (
        RcRegion reg
    ) =>
        // Region is connected to border if
        // one of the neighbours is null id.
        reg.connections.Contains(0);

    private static bool IsSolidEdge
    (
        RcCompactHeightfield chf,
        int[]                srcReg,
        int                  x,
        int                  y,
        int                  i,
        int                  dir
    )
    {
        ref var s = ref chf.spans[i];
        var     r = 0;

        if (GetCon(s, dir) != RC_NOT_CONNECTED)
        {
            var ax = x                                      + GetDirOffsetX(dir);
            var ay = y                                      + GetDirOffsetY(dir);
            var ai = chf.cells[ax + (ay * chf.width)].index + GetCon(s, dir);
            r = srcReg[ai];
        }

        return r != srcReg[i];
    }

    private static void WalkContour
    (
        int                  x,
        int                  y,
        int                  i,
        int                  dir,
        RcCompactHeightfield chf,
        int[]                srcReg,
        List<int>            cont
    )
    {
        var startDir = dir;
        var starti   = i;

        ref var ss     = ref chf.spans[i];
        var     curReg = 0;

        if (GetCon(ss, dir) != RC_NOT_CONNECTED)
        {
            var ax = x                                      + GetDirOffsetX(dir);
            var ay = y                                      + GetDirOffsetY(dir);
            var ai = chf.cells[ax + (ay * chf.width)].index + GetCon(ss, dir);
            curReg = srcReg[ai];
        }

        cont.Add(curReg);

        var iter = 0;

        while (++iter < 40000)
        {
            ref var s = ref chf.spans[i];

            if (IsSolidEdge(chf, srcReg, x, y, i, dir))
            {
                // Choose the edge corner
                var r = 0;

                if (GetCon(s, dir) != RC_NOT_CONNECTED)
                {
                    var ax = x                                      + GetDirOffsetX(dir);
                    var ay = y                                      + GetDirOffsetY(dir);
                    var ai = chf.cells[ax + (ay * chf.width)].index + GetCon(s, dir);
                    r = srcReg[ai];
                }

                if (r != curReg)
                {
                    curReg = r;
                    cont.Add(curReg);
                }

                dir = (dir + 1) & 0x3; // Rotate CW
            }
            else
            {
                var ni = -1;
                var nx = x + GetDirOffsetX(dir);
                var ny = y + GetDirOffsetY(dir);

                if (GetCon(s, dir) != RC_NOT_CONNECTED)
                {
                    ref var nc = ref chf.cells[nx + (ny * chf.width)];
                    ni = nc.index + GetCon(s, dir);
                }

                if (ni == -1)
                {
                    // Should not happen.
                    return;
                }

                x   = nx;
                y   = ny;
                i   = ni;
                dir = (dir + 3) & 0x3; // Rotate CCW
            }

            if (starti == i && startDir == dir)
                break;
        }

        // Remove adjacent duplicates.
        if (cont.Count > 1)
        {
            for (var j = 0; j < cont.Count;)
            {
                var nj = (j + 1) % cont.Count;
                if (cont[j] == cont[nj])
                    cont.RemoveAt(j);
                else
                    ++j;
            }
        }
    }

    private static int MergeAndFilterRegions
    (
        int                  minRegionArea,
        int                  mergeRegionSize,
        int                  maxRegionId,
        RcCompactHeightfield chf,
        int[]                srcReg,
        List<int>            overlaps
    )
    {
        var w = chf.width;
        var h = chf.height;

        var nreg    = maxRegionId + 1;
        var regions = new RcRegion[nreg];

        // Construct regions
        for (var i = 0; i < nreg; ++i)
            regions[i] = new RcRegion(i);

        // Find edge of a region and find connections around the contour.
        for (var y = 0; y < h; ++y)
        for (var x = 0; x < w; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                var r = srcReg[i];
                if (r == 0 || r >= nreg)
                    continue;

                var reg = regions[r];
                reg.spanCount++;

                // Update floors.
                for (var j = c.index; j < ni; ++j)
                {
                    if (i == j)
                        continue;

                    var floorId = srcReg[j];
                    if (floorId == 0 || floorId >= nreg)
                        continue;

                    if (floorId == r)
                        reg.overlap = true;

                    AddUniqueFloorRegion(reg, floorId);
                }

                // Have found contour
                if (reg.connections.Count > 0)
                    continue;

                reg.areaType = chf.areas[i];

                // Check if this cell is next to a border.
                var ndir = -1;

                for (var dir = 0; dir < 4; ++dir)
                    if (IsSolidEdge(chf, srcReg, x, y, i, dir))
                    {
                        ndir = dir;
                        break;
                    }

                if (ndir != -1)
                {
                    // The cell is at border.
                    // Walk around the contour to find all the neighbours.
                    WalkContour(x, y, i, ndir, chf, srcReg, reg.connections);
                }
            }
        }

        // Remove too small regions.
        var stack = new List<int>(32);
        var trace = new List<int>(32);

        for (var i = 0; i < nreg; ++i)
        {
            var reg = regions[i];
            if (reg.id == 0 || (reg.id & RC_BORDER_REG) != 0)
                continue;

            if (reg.spanCount == 0)
                continue;

            if (reg.visited)
                continue;

            // Count the total size of all the connected regions.
            // Also keep track of the regions connects to a tile border.
            var connectsToBorder = false;
            var spanCount        = 0;
            stack.Clear();
            trace.Clear();

            reg.visited = true;
            stack.Add(i);

            while (stack.Count > 0)
            {
                // Pop
                var ri = stack[^1];
                stack.RemoveAt(stack.Count - 1);

                var creg = regions[ri];

                spanCount += creg.spanCount;
                trace.Add(ri);

                foreach (var connection in creg.connections)
                {
                    if ((connection & RC_BORDER_REG) != 0)
                    {
                        connectsToBorder = true;
                        continue;
                    }

                    var neireg = regions[connection];
                    if (neireg.visited)
                        continue;

                    if (neireg.id == 0 || (neireg.id & RC_BORDER_REG) != 0)
                        continue;

                    // Visit
                    stack.Add(neireg.id);
                    neireg.visited = true;
                }
            }

            // If the accumulated regions size is too small, remove it.
            // Do not remove areas which connect to tile borders
            // as their size cannot be estimated correctly and removing them
            // can potentially remove necessary areas.
            if (spanCount < minRegionArea && !connectsToBorder)
            {
                // Kill all visited regions.
                foreach (var index in trace)
                {
                    regions[index].spanCount = 0;
                    regions[index].id        = 0;
                }
            }
        }

        // Merge too small regions to neighbour regions.
        int mergeCount;

        do
        {
            mergeCount = 0;

            for (var i = 0; i < nreg; ++i)
            {
                var reg = regions[i];
                if (reg.id == 0 || (reg.id & RC_BORDER_REG) != 0)
                    continue;

                if (reg.overlap)
                    continue;

                if (reg.spanCount == 0)
                    continue;

                // Check to see if the region should be merged.
                if (reg.spanCount > mergeRegionSize && IsRegionConnectedToBorder(reg))
                    continue;

                // Small region with more than 1 connection.
                // Or region which is not connected to a border at all.
                // Find smallest neighbour region that connects to this one.
                var smallest = 0xfffffff;
                var mergeId  = reg.id;

                foreach (var connection in reg.connections)
                {
                    if ((connection & RC_BORDER_REG) != 0)
                    {
                        continue;
                    }

                    var mreg = regions[connection];
                    if (mreg.id == 0 || (mreg.id & RC_BORDER_REG) != 0 || mreg.overlap)
                        continue;

                    if (mreg.spanCount < smallest && CanMergeWithRegion(reg, mreg) && CanMergeWithRegion(mreg, reg))
                    {
                        smallest = mreg.spanCount;
                        mergeId  = mreg.id;
                    }
                }

                // Found new id.
                if (mergeId != reg.id)
                {
                    var oldId  = reg.id;
                    var target = regions[mergeId];

                    // Merge neighbours.
                    if (MergeRegions(target, reg))
                    {
                        // Fixup regions pointing to current region.
                        for (var j = 0; j < nreg; ++j)
                        {
                            if (regions[j].id == 0 || (regions[j].id & RC_BORDER_REG) != 0)
                                continue;

                            // If another region was already merged into current region
                            // change the nid of the previous region too.
                            if (regions[j].id == oldId)
                                regions[j].id = mergeId;

                            // Replace the current region with the new one if the
                            // current regions is neighbour.
                            ReplaceNeighbour(regions[j], oldId, mergeId);
                        }

                        mergeCount++;
                    }
                }
            }
        }
        while (mergeCount > 0);

        // Compress region Ids.
        for (var i = 0; i < nreg; ++i)
        {
            regions[i].remap = false;
            if (regions[i].id == 0)
                continue; // Skip nil regions.

            if ((regions[i].id & RC_BORDER_REG) != 0)
                continue; // Skip external regions.

            regions[i].remap = true;
        }

        var regIdGen = 0;

        for (var i = 0; i < nreg; ++i)
        {
            if (!regions[i].remap)
                continue;

            var oldId = regions[i].id;
            var newId = ++regIdGen;

            for (var j = i; j < nreg; ++j)
                if (regions[j].id == oldId)
                {
                    regions[j].id    = newId;
                    regions[j].remap = false;
                }
        }

        maxRegionId = regIdGen;

        // Remap regions.
        for (var i = 0; i < chf.spanCount; ++i)
            if ((srcReg[i] & RC_BORDER_REG) == 0)
                srcReg[i] = regions[srcReg[i]].id;

        // Return regions that we found to be overlapping.
        for (var i = 0; i < nreg; ++i)
            if (regions[i].overlap)
                overlaps.Add(regions[i].id);

        return maxRegionId;
    }

    private static void AddUniqueConnection
    (
        RcRegion reg,
        int      n
    )
    {
        if (!reg.connections.Contains(n))
            reg.connections.Add(n);
    }

    private static bool MergeAndFilterLayerRegions
    (
        int                  minRegionArea,
        ref int              maxRegionId,
        RcCompactHeightfield chf,
        int[]                srcReg
    )
    {
        var w = chf.width;
        var h = chf.height;

        var nreg    = maxRegionId + 1;
        var regions = new RcRegion[nreg];

        // Construct regions
        for (var i = 0; i < nreg; ++i)
            regions[i] = new RcRegion(i);

        // Find region neighbours and overlapping regions.
        var lregs = new List<int>(32);

        for (var y = 0; y < h; ++y)
        for (var x = 0; x < w; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];

            lregs.Clear();

            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
            {
                ref var s    = ref chf.spans[i];
                var     area = chf.areas[i];
                var     ri   = srcReg[i];
                if (ri == 0 || ri >= nreg)
                    continue;

                var reg = regions[ri];

                reg.spanCount++;
                reg.areaType = area;

                reg.ymin = Math.Min(reg.ymin, s.y);
                reg.ymax = Math.Max(reg.ymax, s.y);

                // Collect all region layers.
                lregs.Add(ri);

                // Update neighbours
                for (var dir = 0; dir < 4; ++dir)
                    if (GetCon(s, dir) != RC_NOT_CONNECTED)
                    {
                        var ax  = x                              + GetDirOffsetX(dir);
                        var ay  = y                              + GetDirOffsetY(dir);
                        var ai  = chf.cells[ax + (ay * w)].index + GetCon(s, dir);
                        var rai = srcReg[ai];
                        if (rai > 0 && rai < nreg && rai != ri)
                            AddUniqueConnection(reg, rai);

                        if ((rai & RC_BORDER_REG) != 0)
                            reg.connectsToBorder = true;
                    }
            }

            // Update overlapping regions.
            for (var i = 0; i < lregs.Count - 1; ++i)
            for (var j = i + 1; j < lregs.Count; ++j)
                if (lregs[i] != lregs[j])
                {
                    var ri = regions[lregs[i]];
                    var rj = regions[lregs[j]];
                    AddUniqueFloorRegion(ri, lregs[j]);
                    AddUniqueFloorRegion(rj, lregs[i]);
                }
        }

        // Create 2D layers from regions.
        var layerId = 1;

        for (var i = 0; i < nreg; ++i)
            regions[i].id = 0;

        // Merge montone regions to create non-overlapping areas.
        var stack = new List<int>(32);

        for (var i = 1; i < nreg; ++i)
        {
            var root = regions[i];
            // Skip already visited.
            if (root.id != 0)
                continue;

            // Start search.
            root.id = layerId;

            stack.Clear();
            stack.Add(i);

            while (stack.Count > 0)
            {
                // Pop front
                var idx = stack[0];
                stack.RemoveAt(0);
                var reg = regions[idx];

                var ncons = reg.connections.Count;

                for (var j = 0; j < ncons; ++j)
                {
                    var nei  = reg.connections[j];
                    var regn = regions[nei];
                    // Skip already visited.
                    if (regn.id != 0)
                        continue;

                    // Skip if different area type, do not connect regions with different area type.
                    if (reg.areaType != regn.areaType)
                        continue;

                    // Skip if the neighbour is overlapping root region.
                    if (root.floors.Contains(nei))
                    {
                        continue;
                    }

                    // Deepen
                    stack.Add(nei);

                    // Mark layer id
                    regn.id = layerId;

                    // Merge current layers to root.
                    foreach (var floor in regn.floors)
                    {
                        AddUniqueFloorRegion(root, floor);
                    }

                    root.ymin             =  Math.Min(root.ymin, regn.ymin);
                    root.ymax             =  Math.Max(root.ymax, regn.ymax);
                    root.spanCount        += regn.spanCount;
                    regn.spanCount        =  0;
                    root.connectsToBorder =  root.connectsToBorder || regn.connectsToBorder;
                }
            }

            layerId++;
        }

        // Remove small regions
        for (var i = 0; i < nreg; ++i)
            if (regions[i].spanCount > 0 && regions[i].spanCount < minRegionArea && !regions[i].connectsToBorder)
            {
                var reg = regions[i].id;
                for (var j = 0; j < nreg; ++j)
                    if (regions[j].id == reg)
                        regions[j].id = 0;
            }

        // Compress region Ids.
        for (var i = 0; i < nreg; ++i)
        {
            regions[i].remap = false;
            if (regions[i].id == 0)
                continue; // Skip nil regions.

            if ((regions[i].id & RC_BORDER_REG) != 0)
                continue; // Skip external regions.

            regions[i].remap = true;
        }

        var regIdGen = 0;

        for (var i = 0; i < nreg; ++i)
        {
            if (!regions[i].remap)
                continue;

            var oldId = regions[i].id;
            var newId = ++regIdGen;

            for (var j = i; j < nreg; ++j)
                if (regions[j].id == oldId)
                {
                    regions[j].id    = newId;
                    regions[j].remap = false;
                }
        }

        maxRegionId = regIdGen;

        // Remap regions.
        for (var i = 0; i < chf.spanCount; ++i)
            if ((srcReg[i] & RC_BORDER_REG) == 0)
                srcReg[i] = regions[srcReg[i]].id;

        return true;
    }

    /// @par
    /// 
    /// This is usually the second to the last step in creating a fully built
    /// compact heightfield. This step is required before regions are built
    /// using #rcBuildRegions or #rcBuildRegionsMonotone.
    /// 
    /// After this step, the distance data is available via the rcCompactHeightfield::maxDistance
    /// and rcCompactHeightfield::dist fields.
    /// 
    /// @see rcCompactHeightfield, rcBuildRegions, rcBuildRegionsMonotone
    public static void BuildDistanceField
    (
        RcContext            ctx,
        RcCompactHeightfield chf
    )
    {
        using var timer = ctx.ScopedTimer(RcTimerLabel.RC_TIMER_BUILD_DISTANCEFIELD);

        var src = new int[chf.spanCount];

        ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_DISTANCEFIELD_DIST);
        var maxDist = CalculateDistanceField(chf, src);
        chf.maxDistance = maxDist;
        ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_DISTANCEFIELD_DIST);

        ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_DISTANCEFIELD_BLUR);

        // Blur
        src = BoxBlur(chf, 1, src);

        // Store distance.
        chf.dist = src;

        ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_DISTANCEFIELD_BLUR);
    }

    private static void PaintRectRegion
    (
        int                  minx,
        int                  maxx,
        int                  miny,
        int                  maxy,
        int                  regId,
        RcCompactHeightfield chf,
        int[]                srcReg
    )
    {
        var w = chf.width;

        for (var y = miny; y < maxy; ++y)
        for (var x = minx; x < maxx; ++x)
        {
            ref var c = ref chf.cells[x + (y * w)];
            for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
                if (chf.areas[i] != RC_NULL_AREA)
                    srcReg[i] = regId;
        }
    }

    /// @par
    /// 
    /// Non-null regions will consist of connected, non-overlapping walkable spans that form a single contour.
    /// Contours will form simple polygons.
    /// 
    /// If multiple regions form an area that is smaller than @p minRegionArea, then all spans will be
    /// re-assigned to the zero (null) region.
    /// 
    /// Partitioning can result in smaller than necessary regions. @p mergeRegionArea helps
    /// reduce unnecessarily small regions.
    /// 
    /// See the #rcConfig documentation for more information on the configuration parameters.
    /// 
    /// The region data will be available via the rcCompactHeightfield::maxRegions
    /// and rcCompactSpan::reg fields.
    /// 
    /// @warning The distance field must be created using #rcBuildDistanceField before attempting to build regions.
    /// 
    /// @see rcCompactHeightfield, rcCompactSpan, rcBuildDistanceField, rcBuildRegionsMonotone, rcConfig
    public static void BuildRegionsMonotone
    (
        RcContext            ctx,
        RcCompactHeightfield chf,
        int                  minRegionArea,
        int                  mergeRegionArea
    )
    {
        using var timer = ctx.ScopedTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS);

        var w          = chf.width;
        var h          = chf.height;
        var borderSize = chf.borderSize;
        var id         = 1;

        var srcReg = new int[chf.spanCount];

        var nsweeps = Math.Max(chf.width, chf.height);
        var sweeps  = new RcSweepSpan[nsweeps];

        // Mark border regions.
        if (borderSize > 0)
        {
            // Make sure border will not overflow.
            var bw = Math.Min(w, borderSize);
            var bh = Math.Min(h, borderSize);
            // Paint regions
            PaintRectRegion(0, bw, 0, h, id | RC_BORDER_REG, chf, srcReg);
            id++;
            PaintRectRegion(w - bw, w, 0, h, id | RC_BORDER_REG, chf, srcReg);
            id++;
            PaintRectRegion(0, w, 0, bh, id | RC_BORDER_REG, chf, srcReg);
            id++;
            PaintRectRegion(0, w, h - bh, h, id | RC_BORDER_REG, chf, srcReg);
            id++;
        }

        var prev = new int[1024];

        // Sweep one line at a time.
        for (var y = borderSize; y < h - borderSize; ++y)
        {
            // Collect spans from this row.
            if (prev.Length < id * 2)
                prev = new int[id * 2];
            else
                Array.Fill(prev, 0, 0, id - 0);

            var rid = 1;

            for (var x = borderSize; x < w - borderSize; ++x)
            {
                ref var c = ref chf.cells[x + (y * w)];

                for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
                {
                    ref var s = ref chf.spans[i];
                    if (chf.areas[i] == RC_NULL_AREA)
                        continue;

                    // -x
                    var previd = 0;

                    if (GetCon(s, 0) != RC_NOT_CONNECTED)
                    {
                        var ax = x                              + GetDirOffsetX(0);
                        var ay = y                              + GetDirOffsetY(0);
                        var ai = chf.cells[ax + (ay * w)].index + GetCon(s, 0);
                        if ((srcReg[ai] & RC_BORDER_REG) == 0 && chf.areas[i] == chf.areas[ai])
                            previd = srcReg[ai];
                    }

                    if (previd == 0)
                    {
                        previd = rid++;

                        if (previd >= sweeps.Length)
                            Array.Resize(ref sweeps, Math.Max(sweeps.Length * 2, previd + 1));

                        ref var sweep = ref sweeps[previd];
                        sweep.Rid = previd;
                        sweep.Ns  = 0;
                        sweep.Nei = 0;
                    }

                    // -y
                    if (GetCon(s, 3) != RC_NOT_CONNECTED)
                    {
                        var ax = x                              + GetDirOffsetX(3);
                        var ay = y                              + GetDirOffsetY(3);
                        var ai = chf.cells[ax + (ay * w)].index + GetCon(s, 3);

                        if (srcReg[ai] != 0 && (srcReg[ai] & RC_BORDER_REG) == 0 && chf.areas[i] == chf.areas[ai])
                        {
                            var     nr    = srcReg[ai];
                            ref var sweep = ref sweeps[previd];

                            if (sweep.Nei == 0 || sweep.Nei == nr)
                            {
                                sweep.Nei = nr;
                                sweep.Ns++;
                                if (prev.Length <= nr)
                                    Array.Resize(ref prev, Math.Max(prev.Length * 2, nr + 1));

                                prev[nr]++;
                            }
                            else
                                sweep.Nei = RC_NULL_NEI;
                        }
                    }

                    srcReg[i] = previd;
                }
            }

            // Create unique ID.
            for (var i = 1; i < rid; ++i)
                if (sweeps[i].Nei != RC_NULL_NEI && sweeps[i].Nei != 0 && prev[sweeps[i].Nei] == sweeps[i].Ns)
                    sweeps[i].ID = sweeps[i].Nei;
                else
                    sweeps[i].ID = id++;

            // Remap IDs
            for (var x = borderSize; x < w - borderSize; ++x)
            {
                ref var c = ref chf.cells[x + (y * w)];

                for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
                    if (srcReg[i] > 0 && srcReg[i] < rid)
                        srcReg[i] = sweeps[srcReg[i]].ID;
            }
        }

        ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FILTER);
        // Merge regions and filter out small regions.
        var overlaps = new List<int>();
        chf.maxRegions = MergeAndFilterRegions(minRegionArea, mergeRegionArea, id, chf, srcReg, overlaps);

        // Monotone partitioning does not generate overlapping regions.
        ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FILTER);

        // Store the result out.
        for (var i = 0; i < chf.spanCount; ++i)
            chf.spans[i] = RcCompactSpanBuilder
                           .NewBuilder(ref chf.spans[i])
                           .WithReg(srcReg[i])
                           .Build();
    }

    /// @par
    /// 
    /// Non-null regions will consist of connected, non-overlapping walkable spans that form a single contour.
    /// Contours will form simple polygons.
    /// 
    /// If multiple regions form an area that is smaller than @p minRegionArea, then all spans will be
    /// re-assigned to the zero (null) region.
    /// 
    /// Watershed partitioning can result in smaller than necessary regions, especially in diagonal corridors.
    /// @p mergeRegionArea helps reduce unnecessarily small regions.
    /// 
    /// See the #rcConfig documentation for more information on the configuration parameters.
    /// 
    /// The region data will be available via the rcCompactHeightfield::maxRegions
    /// and rcCompactSpan::reg fields.
    /// 
    /// @warning The distance field must be created using #rcBuildDistanceField before attempting to build regions.
    /// 
    /// @see rcCompactHeightfield, rcCompactSpan, rcBuildDistanceField, rcBuildRegionsMonotone, rcConfig
    public static void BuildRegions
    (
        RcContext            ctx,
        RcCompactHeightfield chf,
        int                  minRegionArea,
        int                  mergeRegionArea,
        WatershedWorkspace   workspace = null
    )
    {
        using var timer = ctx.ScopedTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS);

        var w          = chf.width;
        var h          = chf.height;
        var borderSize = chf.borderSize;

        ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_WATERSHED);

        workspace ??= new();
        var lvlStacks    = workspace.Levels;
        var stack        = workspace.Flood;
        var dirtyEntries = workspace.Changes;

        if (workspace.Regions.Length < chf.spanCount)
        {
            var capacity = Math.Max(chf.spanCount, workspace.Regions.Length * 2);
            workspace.Regions   = new int[capacity];
            workspace.Distances = GC.AllocateUninitializedArray<int>(capacity);
        }
        else
        {
            Array.Clear(workspace.Regions, 0, chf.spanCount);
        }

        var srcReg   = workspace.Regions;
        var srcDist  = workspace.Distances;
        var regionId = 1;
        var level    = (chf.maxDistance + 1) & ~1;

        // TODO: Figure better formula, expandIters defines how much the
        // watershed "overflows" and simplifies the regions. Tying it to
        // agent radius was usually good indication how greedy it could be.
        // readonly int expandIters = 4 + walkableRadius * 2;
        const int EXPAND_ITERS = 8;

        if (borderSize > 0)
        {
            // Make sure border will not overflow.
            var bw = Math.Min(w, borderSize);
            var bh = Math.Min(h, borderSize);
            // Paint regions
            PaintRectRegion(0, bw, 0, h, regionId | RC_BORDER_REG, chf, srcReg);
            regionId++;
            PaintRectRegion(w - bw, w, 0, h, regionId | RC_BORDER_REG, chf, srcReg);
            regionId++;
            PaintRectRegion(0, w, 0, bh, regionId | RC_BORDER_REG, chf, srcReg);
            regionId++;
            PaintRectRegion(0, w, h - bh, h, regionId | RC_BORDER_REG, chf, srcReg);
            regionId++;
        }

        chf.borderSize = borderSize;

        var sId = -1;

        while (level > 0)
        {
            level = level >= 2 ?
                        level - 2 :
                        0;
            sId = (sId + 1) & (LEVEL_STACK_COUNT - 1);

            // ctx->StartTimer(RC_TIMER_DIVIDE_TO_LEVELS);

            if (sId == 0)
                SortCellsByLevel(level, chf, srcReg, lvlStacks);
            else
                AppendStacks(lvlStacks[sId - 1], lvlStacks[sId], srcReg); // copy left overs from last level

            // ctx->StopTimer(RC_TIMER_DIVIDE_TO_LEVELS);

            ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_EXPAND);

            // Expand current regions until no empty connected cells found.
            ExpandRegions(EXPAND_ITERS, level, chf, srcReg, srcDist, lvlStacks[sId], dirtyEntries, false);

            ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_EXPAND);

            ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FLOOD);

            // Mark new regions with IDs.
            foreach (var current in lvlStacks[sId])
            {
                if (srcReg[current.index] == 0 &&
                    FloodRegion(current.x, current.y, current.index, level, regionId, chf, srcReg, srcDist, stack))
                {
                    regionId++;
                }
            }

            ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FLOOD);
        }

        // Expand current regions until no empty connected cells found.
        ExpandRegions(EXPAND_ITERS * 8, 0, chf, srcReg, srcDist, stack, dirtyEntries, true);

        ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_WATERSHED);

        ctx.StartTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FILTER);

        // Merge regions and filter out small regions.
        var overlaps = new List<int>();
        chf.maxRegions = MergeAndFilterRegions(minRegionArea, mergeRegionArea, regionId, chf, srcReg, overlaps);

        // If overlapping regions were found during merging, split those regions.
        if (overlaps.Count > 0)
            ctx.Warn("rcBuildRegions: " + overlaps.Count + " overlapping regions.");

        ctx.StopTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FILTER);

        // Write the result out.
        for (var i = 0; i < chf.spanCount; ++i)
            chf.spans[i] = RcCompactSpanBuilder
                           .NewBuilder(ref chf.spans[i])
                           .WithReg(srcReg[i])
                           .Build();
    }

    public static bool BuildLayerRegions
    (
        RcContext            ctx,
        RcCompactHeightfield chf,
        int                  minRegionArea
    )
    {
        using var timer = ctx.ScopedTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS);

        var w          = chf.width;
        var h          = chf.height;
        var borderSize = chf.borderSize;
        var id         = 1;

        var srcReg  = new int[chf.spanCount];
        var nsweeps = Math.Max(chf.width, chf.height);
        var sweeps  = new RcSweepSpan[nsweeps];

        // Mark border regions.
        if (borderSize > 0)
        {
            // Make sure border will not overflow.
            var bw = Math.Min(w, borderSize);
            var bh = Math.Min(h, borderSize);
            // Paint regions
            PaintRectRegion(0, bw, 0, h, id | RC_BORDER_REG, chf, srcReg);
            id++;
            PaintRectRegion(w - bw, w, 0, h, id | RC_BORDER_REG, chf, srcReg);
            id++;
            PaintRectRegion(0, w, 0, bh, id | RC_BORDER_REG, chf, srcReg);
            id++;
            PaintRectRegion(0, w, h - bh, h, id | RC_BORDER_REG, chf, srcReg);
            id++;
        }

        var prev = new int[1024];

        // Sweep one line at a time.
        for (var y = borderSize; y < h - borderSize; ++y)
        {
            // Collect spans from this row.
            if (prev.Length <= id * 2)
                prev = new int[id * 2];
            else
                Array.Fill(prev, 0, 0, id - 0);

            var rid = 1;

            for (var x = borderSize; x < w - borderSize; ++x)
            {
                ref var c = ref chf.cells[x + (y * w)];

                for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
                {
                    ref var s = ref chf.spans[i];
                    if (chf.areas[i] == RC_NULL_AREA)
                        continue;

                    // -x
                    var previd = 0;

                    if (GetCon(s, 0) != RC_NOT_CONNECTED)
                    {
                        var ax = x                              + GetDirOffsetX(0);
                        var ay = y                              + GetDirOffsetY(0);
                        var ai = chf.cells[ax + (ay * w)].index + GetCon(s, 0);
                        if ((srcReg[ai] & RC_BORDER_REG) == 0 && chf.areas[i] == chf.areas[ai])
                            previd = srcReg[ai];
                    }

                    if (previd == 0)
                    {
                        previd = rid++;

                        if (previd >= sweeps.Length)
                            Array.Resize(ref sweeps, Math.Max(sweeps.Length * 2, previd + 1));

                        ref var sweep = ref sweeps[previd];
                        sweep.Rid = previd;
                        sweep.Ns  = 0;
                        sweep.Nei = 0;
                    }

                    // -y
                    if (GetCon(s, 3) != RC_NOT_CONNECTED)
                    {
                        var ax = x                              + GetDirOffsetX(3);
                        var ay = y                              + GetDirOffsetY(3);
                        var ai = chf.cells[ax + (ay * w)].index + GetCon(s, 3);

                        if (srcReg[ai] != 0 && (srcReg[ai] & RC_BORDER_REG) == 0 && chf.areas[i] == chf.areas[ai])
                        {
                            var     nr    = srcReg[ai];
                            ref var sweep = ref sweeps[previd];

                            if (sweep.Nei == 0 || sweep.Nei == nr)
                            {
                                sweep.Nei = nr;
                                sweep.Ns++;
                                if (prev.Length <= nr)
                                    Array.Resize(ref prev, Math.Max(prev.Length * 2, nr + 1));

                                prev[nr]++;
                            }
                            else
                                sweep.Nei = RC_NULL_NEI;
                        }
                    }

                    srcReg[i] = previd;
                }
            }

            // Create unique ID.
            for (var i = 1; i < rid; ++i)
                if (sweeps[i].Nei != RC_NULL_NEI && sweeps[i].Nei != 0 && prev[sweeps[i].Nei] == sweeps[i].Ns)
                    sweeps[i].ID = sweeps[i].Nei;
                else
                    sweeps[i].ID = id++;

            // Remap IDs
            for (var x = borderSize; x < w - borderSize; ++x)
            {
                ref var c = ref chf.cells[x + (y * w)];

                for (int i = c.index, ni = c.index + c.count; i < ni; ++i)
                    if (srcReg[i] > 0 && srcReg[i] < rid)
                        srcReg[i] = sweeps[srcReg[i]].ID;
            }
        }

        using (ctx.ScopedTimer(RcTimerLabel.RC_TIMER_BUILD_REGIONS_FILTER))
        {
            // Merge monotone regions to layers and remove small regions.
            chf.maxRegions = id;
            if (!MergeAndFilterLayerRegions(minRegionArea, ref chf.maxRegions, chf, srcReg))
                return false;
        }

        // Store the result out.
        for (var i = 0; i < chf.spanCount; ++i)
            chf.spans[i] = RcCompactSpanBuilder
                           .NewBuilder(ref chf.spans[i])
                           .WithReg(srcReg[i])
                           .Build();

        return true;
    }
}

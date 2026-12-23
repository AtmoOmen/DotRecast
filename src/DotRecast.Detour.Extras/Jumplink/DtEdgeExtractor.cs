using System;
using System.Collections.Generic;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

using static RcRecast;

public class DtEdgeExtractor
{
    public DtJumpEdge[] ExtractEdges
    (
        RcPolyMesh mesh
    )
    {
        var edges = new List<DtJumpEdge>();

        if (mesh != null)
        {
            var orig = mesh.bmin;
            var cs   = mesh.cs;
            var ch   = mesh.ch;
            var csSq = cs * cs;

            for (var i = 0; i < mesh.npolys; i++)
            {
                var nvp        = mesh.nvp;
                var p          = i * 2 * nvp;
                var vertCount  = 0;
                var isIsolated = true;

                for (var j = 0; j < nvp; ++j)
                {
                    if (mesh.polys[p + j] == RC_MESH_NULL_IDX)
                        break;

                    vertCount++;

                    if (mesh.polys[p + nvp + j] != RC_MESH_NULL_IDX)
                        isIsolated = false;
                }

                var polyArea = 0f;

                if (isIsolated && vertCount >= 3)
                {
                    var v0 = mesh.polys[p] * 3;
                    var x0 = mesh.verts[v0];
                    var z0 = mesh.verts[v0 + 2];

                    for (var k = 1; k < vertCount - 1; ++k)
                    {
                        var v1 = mesh.polys[p + k]     * 3;
                        var v2 = mesh.polys[p + k + 1] * 3;
                        polyArea += MathF.Abs(((mesh.verts[v1] - x0) * (mesh.verts[v2 + 2] - z0)) - ((mesh.verts[v2] - x0) * (mesh.verts[v1 + 2] - z0)));
                    }

                    polyArea *= 0.5f * csSq;
                }

                for (var j = 0; j < vertCount; ++j)
                {
                    // Skip connected edges.
                    if ((mesh.polys[p + nvp + j] & 0x8000) != 0)
                    {
                        var dir = mesh.polys[p + nvp + j] & 0xf;

                        if (dir == 0xf)
                        {
                            // Border
                            if (mesh.polys[p + nvp + j] != RC_MESH_NULL_IDX)
                                continue;

                            var nj = j + 1;
                            if (nj >= vertCount)
                                nj = 0;

                            var va = mesh.polys[p + j]  * 3;
                            var vb = mesh.polys[p + nj] * 3;
                            var e = new DtJumpEdge
                            {
                                IsIsolated = isIsolated,
                                PolyArea   = polyArea
                            };
                            e.sp.X = orig.X + (mesh.verts[vb]     * cs);
                            e.sp.Y = orig.Y + (mesh.verts[vb + 1] * ch);
                            e.sp.Z = orig.Z + (mesh.verts[vb + 2] * cs);
                            e.sq.X = orig.X + (mesh.verts[va]     * cs);
                            e.sq.Y = orig.Y + (mesh.verts[va + 1] * ch);
                            e.sq.Z = orig.Z + (mesh.verts[va + 2] * cs);
                            edges.Add(e);
                        }
                    }
                }
            }
        }

        return edges.ToArray();
    }
}

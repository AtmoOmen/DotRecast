using System;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtNavMeshGroundSampler : DtAbstractGroundSampler
{
    public override void Sample
    (
        DtJumpLinkBuilderConfig acfg,
        RcBuilderResult         result,
        DtEdgeSampler           es
    )
    {
        var navMeshQuery = CreateQuery(result, acfg.agentRadius, acfg.agentHeight, acfg.agentClimb);
        Sample(acfg, es, navMeshQuery);
    }

    public void Sample
    (
        DtJumpLinkBuilderConfig acfg,
        DtEdgeSampler           es,
        DtNavMeshQuery          navMeshQuery
    )
    {
        if (navMeshQuery == null)
        {
            return;
        }

        var query = new HeightQuery(navMeshQuery, acfg.cellSize);
        SampleGround(acfg, es, query.Sample);
    }

    public static DtNavMeshQuery CreateQuery
    (
        RcBuilderResult r,
        float           agentRadius,
        float           agentHeight,
        float           agentClimb
    )
    {
        var option = new DtNavMeshCreateParams
        {
            verts          = r.Mesh.verts,
            vertCount      = r.Mesh.nverts,
            polys          = r.Mesh.polys,
            polyAreas      = r.Mesh.areas,
            polyFlags      = r.Mesh.flags,
            polyCount      = r.Mesh.npolys,
            nvp            = r.Mesh.nvp,
            walkableRadius = agentRadius,
            walkableHeight = agentHeight,
            walkableClimb  = agentClimb,
            bmin           = r.Mesh.bmin,
            bmax           = r.Mesh.bmax,
            cs             = r.Mesh.cs,
            ch             = r.Mesh.ch,
            buildBvTree    = true
        };

        if (r.MeshDetail != null)
        {
            option.detailMeshes     = r.MeshDetail.meshes;
            option.detailVerts      = r.MeshDetail.verts;
            option.detailVertsCount = r.MeshDetail.nverts;
            option.detailTris       = r.MeshDetail.tris;
            option.detailTriCount   = r.MeshDetail.ntris;
        }

        var mesh   = new DtNavMesh();
        var status = mesh.Init(DtNavMeshBuilder.CreateNavMeshData(option), option.nvp, 0);
        return status.Failed() ?
                   null :
                   new DtNavMeshQuery(mesh);
    }

    private sealed class HeightQuery
    (
        DtNavMeshQuery navMeshQuery,
        float          cellSize
    ) : IDtPolyQuery
    {
        private RcVec3f position;
        private float   height;
        private float   ceiling;

        public bool Sample
        (
            RcVec3f   point,
            float     heightRange,
            out float result
        )
        {
            position = point;
            height   = point.Y;
            ceiling  = point.Y + heightRange;

            navMeshQuery.QueryPolygons(point, new RcVec3f(cellSize, heightRange, cellSize), DtQueryNoOpFilter.Shared, this);
            result = height;
            return height > point.Y;
        }

        public void Process
        (
            DtMeshTile         tile,
            ReadOnlySpan<int>  polys,
            ReadOnlySpan<long> polyRefs,
            int                count
        )
        {
            var navMesh   = navMeshQuery.GetAttachedNavMesh();
            var tilePolys = tile.data.polys;

            for (var i = 0; i < count; ++i)
            {
                if (navMesh.GetPolyHeight(tile, tilePolys[polys[i]], position, out var candidate) &&
                    candidate > height                                                            &&
                    candidate < ceiling)
                {
                    height = candidate;
                }
            }
        }
    }
}

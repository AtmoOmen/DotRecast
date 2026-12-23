using System;
using System.Collections.Generic;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtNavMeshGroundSampler : DtAbstractGroundSampler
{
    private readonly record struct SegmentPolyCandidate
    (
        DtMeshTile Tile,
        int        PolyIndex
    );

    private readonly SegmentPolyCollector collector = new();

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

        var cs        = acfg.cellSize;
        var dist      = MathF.Sqrt(RcVec.Dist2DSqr(es.start.p, es.start.q));
        var ngsamples = Math.Max(2, (int)MathF.Ceiling(dist / cs));
        var navMesh   = navMeshQuery.GetAttachedNavMesh();

        if (!SampleSegmentBatched(navMeshQuery, navMesh, cs, es.start, ngsamples))
        {
            foreach (var end in es.end)
                InitEmptySegment(end, ngsamples);

            return;
        }

        foreach (var end in es.end)
            SampleSegmentBatched(navMeshQuery, navMesh, cs, end, ngsamples);
    }

    private bool SampleSegmentBatched
    (
        DtNavMeshQuery  navMeshQuery,
        DtNavMesh       navMesh,
        float           cellSize,
        DtGroundSegment seg,
        int             nsamples
    )
    {
        seg.gsamples = new DtGroundSample[nsamples];

        var minX   = MathF.Min(seg.p.X, seg.q.X);
        var maxX   = MathF.Max(seg.p.X, seg.q.X);
        var minY   = MathF.Min(seg.p.Y, seg.q.Y);
        var maxY   = MathF.Max(seg.p.Y, seg.q.Y) + seg.height;
        var minZ   = MathF.Min(seg.p.Z, seg.q.Z);
        var maxZ   = MathF.Max(seg.p.Z, seg.q.Z);
        var center = new RcVec3f((minX + maxX) * 0.5f, (minY + maxY) * 0.5f, (minZ + maxZ) * 0.5f);
        var halfExtents = new RcVec3f
        (
            ((maxX - minX) * 0.5f) + cellSize,
            (maxY - minY) * 0.5f,
            ((maxZ - minZ) * 0.5f) + cellSize
        );

        collector.Clear();
        navMeshQuery.QueryPolygons(center, halfExtents, DtQueryNoOpFilter.Shared, collector);

        var candidates = collector.Candidates;
        var invSteps   = 1f / (nsamples - 1);

        if (candidates.Count == 0)
        {
            for (var i = 0; i < nsamples; ++i)
            {
                var pt = RcVec3f.Lerp(seg.p, seg.q, i * invSteps);
                seg.gsamples[i] = new()
                {
                    p = pt
                };
            }

            return false;
        }

        var anyValid = false;

        for (var i = 0; i < nsamples; ++i)
        {
            var pt      = RcVec3f.Lerp(seg.p, seg.q, i * invSteps);
            var height  = pt.Y;
            var ceiling = pt.Y + seg.height;

            foreach (var (tile, polyIndex) in candidates)
            {
                if (navMesh.GetPolyHeight(tile, tile.data.polys[polyIndex], pt, out var h) &&
                    h > height                                                             &&
                    h < ceiling)
                {
                    height = h;
                }
            }

            var valid = height > pt.Y;
            anyValid |= valid;

            seg.gsamples[i] = new()
            {
                p           = new(pt.X, height, pt.Z),
                validHeight = valid
            };
        }

        return anyValid;
    }

    private static void InitEmptySegment
    (
        DtGroundSegment seg,
        int             nsamples
    )
    {
        seg.gsamples = new DtGroundSample[nsamples];
        var invSteps = 1f / (nsamples - 1);

        for (var i = 0; i < nsamples; ++i)
        {
            seg.gsamples[i] = new()
            {
                p = RcVec3f.Lerp(seg.p, seg.q, i * invSteps)
            };
        }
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

    private sealed class SegmentPolyCollector : IDtPolyQuery
    {
        public List<SegmentPolyCandidate> Candidates { get; } = [];

        public void Clear() =>
            Candidates.Clear();

        public void Process
        (
            DtMeshTile         tile,
            ReadOnlySpan<int>  polys,
            ReadOnlySpan<long> polyRefs,
            int                count
        )
        {
            for (var i = 0; i < count; ++i)
                Candidates.Add(new(tile, polys[i]));
        }
    }
}

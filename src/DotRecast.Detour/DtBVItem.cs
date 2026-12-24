using DotRecast.Core.Numerics;

namespace DotRecast.Detour;

public struct DtBVItem
{
    public RcVec3i bmin;
    public RcVec3i bmax;
    public int     i;
}

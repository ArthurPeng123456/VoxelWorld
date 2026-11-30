// FastAtlas 5.1: depth visibility, edge adjacency and GPU union-find.
[numthreads(64,1,1)]
void atlasClearCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane);
    if(i<64)atlasWork.Store(i*4,i==6?ATLAS_EMPTY:0);
    if(i<atlasRanges[0].x)atlasWork.Store(A_MAP+i*4,ATLAS_EMPTY);
    if(i<=atlasRanges[0].z)atlasWork.Store(A_HASH+i*4,ATLAS_EMPTY);
    if(i<atlasRanges[0].y) {
        atlasWork.Store(A_ROOTCHART+i*4,ATLAS_EMPTY);
        atlasWork.Store4(A_BOUNDS+i*16,uint4(ATLAS_EMPTY,ATLAS_EMPTY,0,0));
    }
    if(i<8194)atlasWork.Store(A_BUCKET+i*4,0);
}
[numthreads(8,8,1)]
void atlasVisibilityCS(uint3 pixel:SV_DispatchThreadID) {
    if(any(pixel.xy>=atlasRanges[6].xy))return;
    uint tri=triangleIds.Load(int3(pixel.xy,0))-1;if(tri>=atlasRanges[0].x)return;
    uint old;atlasWork.InterlockedCompareExchange(A_MAP+tri*4,ATLAS_EMPTY,0xfffffffeu,old);
    if(old!=ATLAS_EMPTY)return;
    uint slot;atlasWork.InterlockedAdd(0,1,slot);
    if(slot>=atlasRanges[0].y){atlasWork.InterlockedAdd(8,1,old);return;}
    atlasWork.Store(A_VISIBLE+slot*4,tri);atlasWork.Store(A_PARENT+slot*4,slot);atlasWork.Store(A_MAP+tri*4,slot);
}
DF3 atlasPlanetPosition(AtlasVertex vertex) {
    return df3Add(df3Sub(df3(vertex.hi,vertex.lo),df3(cameraEyeHi.xyz,cameraEyeLo.xyz)),df3(planetEyeHi.xyz,planetEyeLo.xyz));
}
uint4 atlasVertexKey(DF3 position) {
    int3 cell=int3(floor(position.hi/32));
    int3 q=int3(round(((position.hi-float3(cell)*32)+position.lo)*65536));
    int3 carry=int3(floor(float3(q)/2097152));cell+=carry;q-=carry*2097152;
    uint a=atlasHash(asuint(cell.x)^atlasHash(asuint(q.x))),b=atlasHash(asuint(cell.y)^atlasHash(asuint(q.y)));
    uint c=atlasHash(asuint(cell.z)^atlasHash(asuint(q.z)));
    return uint4(atlasHash(a^b^c),atlasHash(a+0x9e3779b9u+b*17+c*113),
        atlasHash(a*31+b*773+c),atlasHash(a*127+b+c*8191));
}
bool atlasKeyLess(uint4 a,uint4 b) {return a.x!=b.x?a.x<b.x:a.y!=b.y?a.y<b.y:a.z!=b.z?a.z<b.z:a.w<b.w;}
uint4 atlasEdgeKey(uint4 a,uint4 b) {
    if(atlasKeyLess(b,a)){uint4 t=a;a=b;b=t;}
    return uint4(atlasHash(a.x^b.y),atlasHash(a.y+b.z*31),atlasHash(a.z^b.w*773),atlasHash(a.w+b.x*8191));
}
float4 atlasClipPosition(AtlasVertex vertex) {
    DF3 position=df3Sub(df3(vertex.hi,vertex.lo),df3(cameraEyeHi.xyz,cameraEyeLo.xyz));
    float3 p=position.hi+position.lo;float d=dot(p,cameraForward.xyz);
    return float4(dot(p,cameraRight.xyz)*projection.x+temporalJitter.x*d,
        dot(p,cameraUp.xyz)*projection.y+temporalJitter.y*d,projection.z,d);
}
float atlasPlaneDistance(float4 p,uint plane) {
    return plane==0?p.w-projection.z:plane==1?p.w+p.x:plane==2?p.w-p.x:plane==3?p.w+p.y:p.w-p.y;
}
uint atlasClipPolygon(float4 input[6],uint count,uint plane,out float4 output[6]) {
    uint n=0;float4 previous=input[count-1];float dp=atlasPlaneDistance(previous,plane);
    for(uint i0=0;i0<count;++i0) {
        float4 p=input[i0];float d=atlasPlaneDistance(p,plane);
        if((d>=0)!=(dp>=0))output[n++]=lerp(previous,p,dp/(dp-d));
        if(d>=0)output[n++]=p;
        previous=p;dp=d;
    }
    return n;
}
float4 atlasPolygonBounds(float4 points[6],uint count) {
    float2 lo=1,hi=-1;
    for(uint i1=0;i1<count;++i1) {
        float2 p=clamp(points[i1].xy,-points[i1].w,points[i1].w)/max(projection.z,points[i1].w);
        lo=min(lo,p);hi=max(hi,p);
    }
    return float4(lo,hi);
}
uint atlasProjectedPolygon(AtlasVertex a,AtlasVertex b,AtlasVertex c,out float2 points[6],out uint4 bounds) {
    float4 input[6],nearPoints[6],clipped[6];input[0]=atlasClipPosition(a);input[1]=atlasClipPosition(b);input[2]=atlasClipPosition(c);
    uint count=atlasClipPolygon(input,3,0,nearPoints);if(count<3){bounds=0;return 0;}
    float4 best=atlasPolygonBounds(nearPoints,count);
    float area=max(0,best.z-best.x)*max(0,best.w-best.y);uint bestPlane=0;
    [unroll] for(uint plane2=1;plane2<=4;++plane2) {
        uint n=atlasClipPolygon(nearPoints,count,plane2,clipped);if(n<3)continue;
        float4 box=atlasPolygonBounds(clipped,n);float candidate=max(0,box.z-box.x)*max(0,box.w-box.y);
        if(candidate<area){area=candidate;best=box;bestPlane=plane2;}
    }
    if(bestPlane){count=atlasClipPolygon(nearPoints,count,bestPlane,clipped);for(uint j=0;j<count;++j)nearPoints[j]=clipped[j];}
    float2 dimensions=float2(atlasRanges[6].xy);
    for(uint i4=0;i4<count;++i4) {
        float2 ndc=clamp(nearPoints[i4].xy,-nearPoints[i4].w,nearPoints[i4].w)/max(projection.z,nearPoints[i4].w);
        points[i4]=(ndc*float2(0.5,-0.5)+0.5)*dimensions;
    }
    float2 lo=(float2(best.x,-best.w)*0.5+0.5)*dimensions;
    float2 hi=(float2(best.z,-best.y)*0.5+0.5)*dimensions;
    bounds=uint4(max(0,floor(lo)-1),min(dimensions,ceil(hi)+1));return count;
}
[numthreads(64,1,1)]
void atlasEdgesCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint index=atlasThread(group,lane);if(index>=primitiveCount)return;
    uint compact=atlasWork.Load(A_MAP+(primitiveBase+index)*4);if(compact>=atlasRanges[0].y)return;
    AtlasVertex a=atlasVertices[index*3],b=atlasVertices[index*3+1],c=atlasVertices[index*3+2];
    uint4 ka=atlasVertexKey(atlasPlanetPosition(a)),kb=atlasVertexKey(atlasPlanetPosition(b)),kc=atlasVertexKey(atlasPlanetPosition(c));
    atlasWork.Store4(A_EDGES+(compact*3)*16,atlasEdgeKey(ka,kb));
    atlasWork.Store4(A_EDGES+(compact*3+1)*16,atlasEdgeKey(kb,kc));
    atlasWork.Store4(A_EDGES+(compact*3+2)*16,atlasEdgeKey(kc,ka));
    float2 polygon[6];uint4 box;atlasProjectedPolygon(a,b,c,polygon,box);atlasWork.Store4(A_BOUNDS+compact*16,box);
}
[numthreads(64,1,1)]
void atlasConnectCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint edge=atlasThread(group,lane),count=min(atlasWork.Load(0),atlasRanges[0].y)*3;if(edge>=count)return;
    uint4 key=atlasWork.Load4(A_EDGES+edge*16);uint initial=atlasHash(key.x^key.y^key.z^key.w);
    [allow_uav_condition] for(uint attempt5=0;attempt5<256;++attempt5) {
        uint slot=(initial+attempt5)&atlasRanges[0].z,old;
        atlasWork.InterlockedCompareExchange(A_HASH+slot*4,ATLAS_EMPTY,edge,old);
        if(old==ATLAS_EMPTY)return;
        if(all(atlasWork.Load4(A_EDGES+old*16)==key)){atlasUnion(edge/3,old/3);return;}
    }
    uint ignored;atlasWork.InterlockedAdd(8,1,ignored);
}
[numthreads(64,1,1)]
void atlasCompressCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane);if(i>=min(atlasWork.Load(0),atlasRanges[0].y))return;
    atlasWork.Store(A_PARENT+i*4,atlasRoot(i));
}
[numthreads(64,1,1)]
void atlasBoundsCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane);if(i>=min(atlasWork.Load(0),atlasRanges[0].y))return;
    uint root=atlasWork.Load(A_PARENT+i*4),ignored;uint4 box=atlasWork.Load4(A_BOUNDS+i*16);
    atlasWork.InterlockedMin(A_BOUNDS+root*16,box.x,ignored);atlasWork.InterlockedMin(A_BOUNDS+root*16+4,box.y,ignored);
    atlasWork.InterlockedMax(A_BOUNDS+root*16+8,box.z,ignored);atlasWork.InterlockedMax(A_BOUNDS+root*16+12,box.w,ignored);
}
[numthreads(64,1,1)]
void atlasChartsCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane);if(i>=min(atlasWork.Load(0),atlasRanges[0].y)||atlasWork.Load(A_PARENT+i*4)!=i)return;
    uint chart;atlasWork.InterlockedAdd(4,1,chart);
    if(chart>=atlasRanges[0].w){uint ignored;atlasWork.InterlockedAdd(8,1,ignored);return;}
    uint4 box=atlasWork.Load4(A_BOUNDS+i*16);uint width=max(1,box.z-box.x),height=max(1,box.w-box.y),rotated=width>height;
    atlasWork.Store(A_ROOTCHART+i*4,chart);atlasWork.Store(A_ROOTS+chart*4,i);
    atlasWork.Store4(A_CHART+chart*32,box);
    atlasWork.Store4(A_CHART+chart*32+16,uint4(min(width,height),max(width,height),rotated,atlasWork.Load(A_VISIBLE+i*4)));
    uint ignored;atlasWork.InterlockedAdd(A_BUCKET+min(8192,max(width,height))*4,1,ignored);
}

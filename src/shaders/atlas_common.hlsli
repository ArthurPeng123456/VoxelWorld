// GPU buffers for visible-triangle charting and the two published packers.
cbuffer AtlasConfiguration : register(b2) { uint4 atlasRanges[8]; };
RWByteAddressBuffer atlasWork : register(u0);
ByteAddressBuffer atlasData : register(t24);
Texture2D<uint> triangleIds : register(t25);
Texture2D<float4> atlasColor : register(t26);
Texture2D<float4> atlasNormal : register(t27);
struct AtlasVertex { float3 hi;float3 lo;float3 normal;uint color; };
StructuredBuffer<AtlasVertex> atlasVertices : register(t29);
#define ATLAS_EMPTY 0xffffffffu
#define A_MAP atlasRanges[1].x
#define A_VISIBLE atlasRanges[1].y
#define A_PARENT atlasRanges[1].z
#define A_EDGES atlasRanges[1].w
#define A_HASH atlasRanges[2].x
#define A_BOUNDS atlasRanges[2].y
#define A_ROOTCHART atlasRanges[2].z
#define A_ROOTS atlasRanges[2].w
#define A_CHART atlasRanges[3].x
#define A_PROXY atlasRanges[3].y
#define A_ORDER atlasRanges[3].z
#define A_BUCKET atlasRanges[3].w
#define A_BUCKETOFFSET atlasRanges[4].x
#define A_SLOTS atlasRanges[4].y
#define A_PLACE atlasRanges[4].z
#define A_FRONT atlasRanges[4].w
#define A_GAPS atlasRanges[5].x
#define A_OBB atlasRanges[5].y
#define A_CANDIDATE atlasRanges[5].z
#define A_AREA atlasRanges[7].z
uint atlasThread(uint3 group,uint lane) {return (group.x+group.y*1024)*64+lane;}
uint atlasHash(uint value) {value=(value^(value>>16))*0x7feb352du;value=(value^(value>>15))*0x846ca68bu;return value^(value>>16);}
uint atlasRoot(uint id) {
    [allow_uav_condition] for(uint step0=0;step0<128;++step0) {
        uint p=atlasWork.Load(A_PARENT+id*4),gp=atlasWork.Load(A_PARENT+p*4),old;
        if(p==gp)return p;
        atlasWork.InterlockedCompareExchange(A_PARENT+id*4,p,gp,old);id=gp;
    }
    uint ignored;atlasWork.InterlockedAdd(8,1,ignored);return id;
}
void atlasUnion(uint a,uint b) {
    [allow_uav_condition] for(uint step1=0;step1<128;++step1) {
        a=atlasRoot(a);b=atlasRoot(b);if(a==b)return;
        uint ta=atlasWork.Load(A_VISIBLE+a*4),tb=atlasWork.Load(A_VISIBLE+b*4);
        uint high=ta>tb?a:b,low=ta>tb?b:a,old;
        atlasWork.InterlockedCompareExchange(A_PARENT+high*4,high,low,old);
        if(old==high)return;
    }
    uint ignored;atlasWork.InterlockedAdd(8,1,ignored);
}
uint atlasOrdered(float value) {uint bits=asuint(value);return bits&0x80000000u?~bits:bits^0x80000000u;}
float atlasUnordered(uint value) {return asfloat(value&0x80000000u?value^0x80000000u:~value);}
uint atlasPlacement(uint candidate,uint chart) {return A_PLACE+(candidate*atlasRanges[0].w+chart)*32;}
uint atlasFront(uint candidate,uint variant,uint x) {return A_FRONT+((candidate*10+variant)*atlasRanges[6].z+x)*4;}
uint atlasChartCount() {return atlasWork.Load(8)>0?0:min(atlasWork.Load(4),atlasRanges[0].w);}
float atlasRate() {return asfloat(atlasRanges[7].x);}

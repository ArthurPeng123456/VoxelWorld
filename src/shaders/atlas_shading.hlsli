uint atlasPixelChart(uint triangleId) {
    if(triangleId>=atlasRanges[0].x)return ATLAS_EMPTY;
    uint compact=atlasData.Load(A_MAP+triangleId*4);if(compact>=atlasRanges[0].y)return ATLAS_EMPTY;
    uint root=atlasData.Load(A_PARENT+compact*4);
    return atlasData.Load(A_ROOTCHART+root*4);
}
float2 atlasToLocal(float2 coordinate,uint4 box,uint flags) {
    coordinate-=float2(box.xy);
    float2 size=float2(box.zw-box.xy);
    if(flags&1){coordinate=float2(coordinate.y,size.x-coordinate.x);size=size.yx;}
    if(flags&2)coordinate.x=size.x-coordinate.x;
    if(flags&4)coordinate.y=size.y-coordinate.y;
    return coordinate;
}
float4 atlasChartClip(float4 homogeneous,uint4 box,uint4 packed,uint flags,float scale,float2 sourceSize,float2 targetSize) {
    // Keep this affine map homogeneous: vertices on/behind the eye plane are
    // clipped by the rasterizer, and must never produce a divide-by-zero NaN.
    float w=homogeneous.w;
    float2 coordinate=(homogeneous.xy*float2(0.5,-0.5)+0.5*w)*sourceSize-float2(box.xy)*w;
    float2 size=float2(box.zw-box.xy);
    if(flags&1){coordinate=float2(coordinate.y,size.x*w-coordinate.x);size=size.yx;}
    if(flags&2)coordinate.x=size.x*w-coordinate.x;
    if(flags&4)coordinate.y=size.y*w-coordinate.y;
    float2 target=(float2(packed.xy)+1)*w+coordinate*scale;
    homogeneous.xy=target/targetSize*float2(2,-2)+float2(-1,1)*w;
    return homogeneous;
}
Surface atlasSurfaceVS(float3 hi:POSITION0,float3 lo:POSITION1,float3 normal:NORMAL,float4 material:COLOR,uint id:SV_VertexID) {
    Surface result=surfaceVS(hi,lo,normal,material,id);
    uint chart=atlasPixelChart(primitiveBase+id/3),candidate=atlasData.Load(24);
    if(chart>=atlasRanges[0].w || candidate==ATLAS_EMPTY || atlasData.Load(8)>0) {
        result.clip=float4(0,0,-1,1);result.chart=ATLAS_EMPTY;return result;
    }
    uint address=atlasPlacement(candidate,chart);
    uint4 packed=atlasData.Load4(address),info=atlasData.Load4(address+16),box=atlasData.Load4(A_CHART+chart*32);
    result.clip=atlasChartClip(result.clip,box,packed,info.x,asfloat(info.y),renderParams.xy,materialAtlas.xy);
    result.chart=chart;return result;
}
MaterialTargets atlasMaterialPS(Surface input) {
    float3 derivativeX=ddx(input.relative),derivativeY=ddy(input.relative);
    float d=dot(input.relative,cameraForward.xyz);
    float2 ndc=float2(dot(input.relative,cameraRight.xyz)*projection.x,dot(input.relative,cameraUp.xyz)*projection.y)/d+temporalJitter.xy;
    float2 pixel=(ndc*float2(0.5,-0.5)+0.5)*renderParams.xy;
    if(any(pixel<0)||any(pixel>=renderParams.xy))discard;
    uint chart=atlasPixelChart(triangleIds.Load(int3(int2(pixel),0))-1);
    if(chart!=input.chart)discard;
    uint code=(uint)round(input.material.a*255);
    MaterialTargets result=evaluateSurfaceGrad(input.relative,derivativeX,derivativeY,float4(normalize(input.normal),code==253?0.35:code==254?0.5:0.85),input.material,pixel);
    result.color.a=1;return result;
}
MaterialTargets atlasResolvePS(Sky input) {
    // Compute derivatives before any per-pixel cache-validity branch.
    int2 pixel=int2(input.clip.xy);
    float4 source=gAlbedo.Load(int3(pixel,0)),normalData=gNormal.Load(int3(pixel,0));
    float depth=gDepth.Load(int3(pixel,0));
    float3 relative=cameraRay(input.clip.xy/renderParams.xy)*(projection.z/max(1e-12,depth));
    float3 derivativeX=ddx(relative),derivativeY=ddy(relative);
    uint chart=atlasPixelChart(triangleIds.Load(int3(int2(input.clip.xy),0))-1),candidate=atlasData.Load(24);
    if(chart>=atlasRanges[0].w || candidate==ATLAS_EMPTY || atlasData.Load(8)>0)return evaluateSurfaceGrad(relative,derivativeX,derivativeY,normalData,source,input.clip.xy);
    uint address=atlasPlacement(candidate,chart);
    uint4 packed=atlasData.Load4(address),info=atlasData.Load4(address+16),box=atlasData.Load4(A_CHART+chart*32);
    float2 local=atlasToLocal(input.clip.xy,box,info.x);
    float2 uv=(float2(packed.xy)+1+local*asfloat(info.y))/materialAtlas.xy;
    float4 color=atlasColor.SampleLevel(historySampler,uv,0);
    // Boundary samples that would cross a hole or chart gutter are evaluated
    // directly, preserving silhouettes without leaking a neighboring chart.
    if(color.a<0.999)return evaluateSurfaceGrad(relative,derivativeX,derivativeY,normalData,source,input.clip.xy);
    MaterialTargets result;result.color=color;
    result.normal=atlasNormal.SampleLevel(historySampler,uv,0);
    if (terrainParams.x>2.5 && sunlight.w<.5 && source.a*255<251.5) {
        const float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
        result.color.a=ecologyCanopy(source.rgb,1-saturate(dot(normalData.xyz,radial)));
    }
    result.normal.xyz=normalize(result.normal.xyz);return result;
}

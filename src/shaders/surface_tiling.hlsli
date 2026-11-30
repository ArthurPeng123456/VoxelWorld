// Spatial random tiling is independent of temporal projection-axis sampling.
Texture2DArray<float4> surfaceGaussianTexture : register(t30);
Texture2DArray<float4> surfaceInverseTexture : register(t31);
struct SurfaceEdit {float4 centerRadius;float4 layerStrength;};
StructuredBuffer<SurfaceEdit> surfaceEditData : register(t32);
uint surfaceHash(uint3 p) {
    p&=0x0fffffffu;
    uint h=p.x*1597334677u^p.y*3812015801u^p.z*2798796415u;
    h=(h^(h>>16))*2246822519u;h=(h^(h>>13))*3266489917u;return h^(h>>16);
}
float surfaceRandom(int3 p) {return (surfaceHash(uint3(p))&0x00ffffffu)/16777215.0;}
float2 surfaceRotate(float2 p,uint rotation) {
    return rotation==0?p:rotation==1?float2(-p.y,p.x):rotation==2?-p:float2(p.y,-p.x);
}
MaterialDetail surfaceTap(float2 uv,float2 gx,float2 gy,uint axis,uint layer,uint rotation,bool gaussian) {
    MaterialDetail d=(MaterialDetail)0;
    float3 coord=float3(surfaceRotate(uv,rotation),layer+1);
    float2 tx=surfaceRotate(gx,rotation),ty=surfaceRotate(gy,rotation);
    d.color=terrainColor2D.SampleGrad(materialSampler,coord,tx,ty);
    float4 data=terrainGradient2D.SampleGrad(materialSampler,coord,tx,ty);
    float2 slope=surfaceRotate(data.rg*2-1,(4-rotation)%4);
    d.gradient=axis==0?float3(0,slope):axis==1?float3(slope.y,0,slope.x):float3(slope,0);
    d.height=data.b;d.moment=data.a*3;
    if(gaussian)d.color.rgb=surfaceGaussianTexture.SampleGrad(materialSampler,float3(coord.xy,layer),tx,ty).rgb;
    return d;
}
float2 surfaceSkew(float3 relative,uint axis) {
    float2 uv=planeUv(relative/materialDetail.x,axis);
    return float2(uv.x-uv.y*0.57735026919,uv.y*1.15470053838)+tilePhase[axis].xy;
}
MaterialDetail surfacePlane(float3 relative,float3 dx,float3 dy,uint axis,uint layer) {
    float2 uv=planeUv(relative/materialDetail.x,axis),gx=planeUv(dx,axis),gy=planeUv(dy,axis);
    if(surfaceMode.z<0.5)return surfaceTap(uv+tilePhase[axis].zw,gx,gy,axis,layer,0,false);
    // Skew to an equilateral triangle lattice. CPU supplies the exact integer
    // cell and fractional camera phase; only nearby deltas enter float math.
    float2 skew=surfaceSkew(relative,axis);
    int2 cell=int2(floor(skew));float2 f=frac(skew);int2 vertices[3];float3 weights;
    if(f.x+f.y<1){vertices[0]=cell;vertices[1]=cell+int2(1,0);vertices[2]=cell+int2(0,1);weights=float3(1-f.x-f.y,f);}
    else {vertices[0]=cell+1;vertices[1]=cell+int2(0,1);vertices[2]=cell+int2(1,0);weights=float3(f.x+f.y-1,1-f.x,1-f.y);}
    weights*=weights;weights/=max(dot(weights,1),1e-8);
    MaterialDetail result=(MaterialDetail)0;
    bool histogram=surfaceMode.z>1.5;
    [unroll] for(uint i=0;i<3;++i) {
        uint h=surfaceHash(uint3(vertices[i]+tileCell[axis].xy,layer*173+axis*37+uint(terrainParams.y)));
        float2 delta=skew-vertices[i];float2 local=float2(delta.x+delta.y*0.5,delta.y*0.86602540378);
        float2 offset=float2(h&65535u,h>>16)/65536.0;
        MaterialDetail sample=surfaceTap(local+offset,gx,gy,axis,layer,(h>>24)&3u,histogram);
        result.color+=sample.color*weights[i];result.gradient+=sample.gradient*weights[i];
        result.height+=sample.height*weights[i];result.moment+=sample.moment*weights[i];
    }
    if(histogram) {
        float g=saturate(0.5+(result.color.r-0.5)*rsqrt(max(dot(weights,weights),1e-5)));
        float lod=clamp(log2(max(1e-6,max(length(gx),length(gy))*128)),0,7);
        // The inverse CDF is prefiltered independently for each source mip.
        float intensity=surfaceInverseTexture.SampleLevel(historySampler,float3((g*255+0.5)/256,(lod+0.5)/8,layer),0).r;
        result.color.rgb=intensity;
    }
    return result;
}
MaterialDetail surfaceProjected(float3 relative,float3 normal,float3 dx,float3 dy,float2 pixel,uint layer) {
    uint mode=(uint)materialMode.x;
    if(mode==4) {
        // Truly spatial solid noise has no repeating texture volume or UV seams.
        float3 p=materialOrigin.xyz/materialDetail.x+relative/materialDetail.x;
        int3 cell=int3(floor(p))+detailCell.xyz;float3 f=frac(p),s=f*f*(3-2*f),ds=6*f*(1-f);
        float value=0;float3 gradient=0;
        [unroll] for(int i=0;i<8;++i) {
            int3 corner=int3(i&1,(i>>1)&1,(i>>2)&1);float3 w=lerp(1-s,s,corner);
            float r=surfaceRandom(cell+corner+int3(0,0,layer*173));value+=r*w.x*w.y*w.z;
            gradient+=r*float3((corner.x?1:-1)*ds.x*w.y*w.z,(corner.y?1:-1)*ds.y*w.x*w.z,(corner.z?1:-1)*ds.z*w.x*w.y);
        }
        MaterialDetail d=(MaterialDetail)0;d.color=float4((0.3+value*0.4).xxx,0.9-layer*0.08);
        d.gradient=gradient*0.15;d.moment=dot(d.gradient,d.gradient);d.height=value;return d;
    }
    float3 w=pow(abs(normal),4);w/=max(dot(w,1),1e-8);
    if(mode==3 && taaParams.x>0.5) {
        float random=frac(52.9829189*frac(dot(floor(pixel)+fmod(taaFilter.w,64)*5.588238,float2(0.06711056,0.00583715))));
        return surfacePlane(relative,dx,dy,random<w.x?0:random<w.x+w.y?1:2,layer);
    }
    uint major=w.x>w.y?(w.x>w.z?0:2):(w.y>w.z?1:2);
    uint minor=w.x<w.y?(w.x<w.z?0:2):(w.y<w.z?1:2);if(major==minor)minor=(major+1)%3;
    uint middle=3-major-minor;
    if(mode==2){w*=float3(minor!=0,minor!=1,minor!=2);w/=max(dot(w,1),1e-8);}
    MaterialDetail result=surfacePlane(relative,dx,dy,major,layer);
    if(w[middle]>0.001)result=materialBlend(result,surfacePlane(relative,dx,dy,middle,layer),w[middle]/max(1e-8,w[major]+w[middle]));
    if(w[minor]>0.001)result=materialBlend(result,surfacePlane(relative,dx,dy,minor,layer),w[minor]);
    return result;
}

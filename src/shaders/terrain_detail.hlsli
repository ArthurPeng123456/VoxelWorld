Texture2DArray<float4> terrainColor2D : register(t18);
Texture2DArray<float4> terrainGradient2D : register(t19);
Texture3D<float4> terrainColor3D : register(t20);
Texture3D<float4> terrainGradient3D : register(t21);
SamplerState materialSampler : register(s3);

struct MaterialDetail { float4 color; float3 gradient; float moment; float height; };
float2 planeUv(float3 p, uint axis) { return axis == 0 ? p.yz : axis == 1 ? p.zx : p.xy; }
MaterialDetail sampleMaterialPlane(float3 p, float3 dx, float3 dy, uint axis) {
    float2 uv=planeUv(p,axis), gx=planeUv(dx,axis), gy=planeUv(dy,axis);
    MaterialDetail d;
    d.color=terrainColor2D.SampleGrad(materialSampler,float3(uv,0),gx,gy);
    float4 g=terrainGradient2D.SampleGrad(materialSampler,float3(uv,0),gx,gy);
    float2 slope=g.rg*2-1;
    d.gradient=axis==0?float3(0,slope.x,slope.y):axis==1?float3(slope.y,0,slope.x):float3(slope,0);
    d.moment=g.a*3;d.height=g.b;
    return d;
}
MaterialDetail materialBlend(MaterialDetail a,MaterialDetail b,float weight) {
    a.color=lerp(a.color,b.color,weight);a.gradient=lerp(a.gradient,b.gradient,weight);
    a.moment=lerp(a.moment,b.moment,weight);a.height=lerp(a.height,b.height,weight);return a;
}
MaterialDetail readMaterialDetail(float3 relative,float3 normal,float3 derivativeX,float3 derivativeY,float2 pixel) {
    // The camera phase is reduced in CPU double. Derivatives are taken before
    // wrapping, so arbitrary user periods and negative coordinates stay stable.
    float3 local=materialOrigin.xyz+relative;
    float3 p=local/materialDetail.x;
    float3 dx=derivativeX/materialDetail.x*exp2(materialDetail.w);
    float3 dy=derivativeY/materialDetail.x*exp2(materialDetail.w);
    uint mode=(uint)materialMode.x;
    MaterialDetail result;
    if(mode==4) {
        result.color=terrainColor3D.SampleGrad(materialSampler,p,dx,dy);
        float4 g=terrainGradient3D.SampleGrad(materialSampler,p,dx,dy);
        result.gradient=g.xyz*2-1;result.moment=g.a*3;result.height=0.5;return result;
    }
    float3 w=pow(abs(normal),4);w/=max(dot(w,1),1e-8);
    if(mode==3 && taaParams.x>0.5) {
        // Correlated axis selection for every material attribute. Derivatives
        // are evaluated BEFORE the discontinuous random selection.
        float dither=frac(52.9829189*frac(dot(floor(pixel)+fmod(taaFilter.w,64)*5.588238,float2(0.06711056,0.00583715))));
        uint axis=dither<w.x?0:dither<w.x+w.y?1:2;
        return sampleMaterialPlane(p,dx,dy,axis);
    }
    if(mode==2) {
        float3 n=abs(normal);
        uint major=n.x>n.y?(n.x>n.z?0:2):(n.y>n.z?1:2);
        uint minor=n.x<n.y?(n.x<n.z?0:2):(n.y<n.z?1:2);
        if(major==minor)minor=(major+1)%3;
        uint middle=3-major-minor;
        float2 blend=pow(saturate((float2(n[major],n[middle])-0.5773)/0.4227),4);
        result=sampleMaterialPlane(p,dx,dy,major);
        if(blend.y>0)result=materialBlend(result,sampleMaterialPlane(p,dx,dy,middle),blend.y/max(1e-8,blend.x+blend.y));
        return result;
    }
    MaterialDetail a=sampleMaterialPlane(p,dx,dy,0),b=sampleMaterialPlane(p,dx,dy,1),c=sampleMaterialPlane(p,dx,dy,2);
    result.color=a.color*w.x+b.color*w.y+c.color*w.z;
    result.gradient=a.gradient*w.x+b.gradient*w.y+c.gradient*w.z;
    result.moment=a.moment*w.x+b.moment*w.y+c.moment*w.z;result.height=0.5;return result;
}

void applyLayeredSurface(float3 relative,float3 dx,float3 dy,float2 pixel,inout float3 albedo,inout float3 normal,inout float roughness);
void applyMaterialDetail(float3 relative,float3 dx,float3 dy,float2 pixel,inout float3 albedo,inout float3 normal,inout float roughness) {
    if(materialMode.x<0.5)return;
    if(surfaceMode.x>=0) {
        applyLayeredSurface(relative,dx,dy,pixel,albedo,normal,roughness);return;
    }
    MaterialDetail d=readMaterialDetail(relative,normal,dx,dy,pixel);
    albedo*=max(0.1,1+(d.color.rgb-0.5)*materialDetail.z*1.8);
    float3 gradient=d.gradient*materialDetail.y;
    float variance=max(0,d.moment-dot(d.gradient,d.gradient))*materialDetail.y*materialDetail.y;
    normal=normalize(normal-(gradient-normal*dot(normal,gradient)));
    roughness=saturate(roughness+(d.color.a-0.85)*0.35+variance*materialMode.z*0.4);
}

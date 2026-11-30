// Geological material fields and paint live in planet-local 3D space.
float surfaceNoise3(float3 relative,float scale) {
    // Scale is an integer multiple of the configurable base patch size.
    int factor=(int)scale;int3 base=int3(floor(float3(macroCell.xyz)/factor));
    float3 p=(float3(macroCell.xyz-base*factor)+macroPhase.xyz+relative/surfaceParams.z)/scale;
    int3 cell=base+int3(floor(p));float3 f=frac(p);f=f*f*(3-2*f);float result=0;
    [unroll] for(int i=0;i<8;++i){int3 c=int3(i&1,(i>>1)&1,(i>>2)&1);float3 w=lerp(1-f,f,c);result+=surfaceRandom(cell+c+int3(0,0,(int)terrainParams.y))*w.x*w.y*w.z;}
    return result;
}
float3 surfacePalette(uint layer) {
    if(terrainParams.x<0.5) {
        if(layer==0)return float3(0.31,0.26,0.18);if(layer==1)return float3(0.37,0.36,0.31);
        if(layer==2)return float3(0.34,0.38,0.42);return float3(0.15,0.17,0.19);
    }
    if(terrainParams.x<1.5) {
        if(layer==0)return float3(0.46,0.20,0.082);if(layer==1)return float3(0.30,0.13,0.058);
        if(layer==2)return float3(0.24,0.12,0.076);return float3(0.09,0.065,0.052);
    }
    if(layer==0)return float3(0.20,0.19,0.18);if(layer==1)return float3(0.23,0.16,0.12);
    if(layer==2)return float3(0.10,0.12,0.14);return float3(0.055,0.057,0.062);
}
float4 surfaceWeights(float3 relative,float3 normal,float patch,float province,float footprint) {
    float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
    float slope=saturate((1-abs(dot(normal,radial)))*4);
    float rock=smoothstep(0.38,0.72,patch+slope*0.35);
    float dark=smoothstep(0.48,0.78,province)*(terrainParams.x>1.5?0.9:0.5);
    float gravel=smoothstep(0.32,0.62,patch)*(1-rock);
    if(terrainParams.x<0.5) {
        rock=smoothstep(0.40,0.74,patch+slope*0.4);
        dark=smoothstep(0.62,0.84,province)*0.4;
        gravel=smoothstep(0.30,0.64,patch)*(1-rock);
    } else if(terrainParams.x<1.5) {
        rock=smoothstep(0.52,0.80,patch+slope*0.5);
        dark=smoothstep(0.48,0.78,province)*0.65;
        gravel=smoothstep(0.42,0.72,patch)*(1-rock);
    } else {
        rock=smoothstep(0.28,0.64,patch+slope*0.5);
        dark=smoothstep(0.20,0.60,province)*0.95;
        gravel=smoothstep(0.20,0.50,patch)*(1-rock);
    }
    float4 weights=float4((1-rock)*(1-gravel),gravel,rock*(1-dark),rock*dark);
    if(surfaceMode.x<0.5)weights=float4(1,0,0,0);
    // Edits are continuous volumes; changing topology never changes their identity.
    [loop] for(uint edit=0;edit<(uint)surfaceLod.w;++edit) {
        SurfaceEdit paint=surfaceEditData[edit];float distance=length(relative-paint.centerRadius.xyz)/paint.centerRadius.w;
        float amount=(1-smoothstep(0.55,1,distance))*paint.layerStrength.y;
        if(surfaceParams.w>0.5)amount*=1-smoothstep(paint.centerRadius.w*0.5,paint.centerRadius.w*2,footprint);
        uint layer=(uint)paint.layerStrength.x;
        weights=lerp(weights,float4(layer==0,layer==1,layer==2,layer==3),amount);
    }
    return weights/max(dot(weights,1),1e-8);
}
void applyLayeredSurface(float3 relative,float3 dx,float3 dy,float2 pixel,inout float3 albedo,inout float3 normal,inout float roughness) {
    float worldFootprint=max(length(dx),length(dy));
    float patchLod=surfaceParams.w>0.5?1-smoothstep(surfaceParams.z*0.5,surfaceParams.z*2,worldFootprint):1;
    float provinceLod=surfaceParams.w>0.5?1-smoothstep(surfaceParams.z*4,surfaceParams.z*16,worldFootprint):1;
    // A planetary pixel can cover thousands of material patches. Keep the
    // existing large-scale geology instead of evaluating aliased point noise.
    if(provinceLod<0.001 && surfaceLod.w<0.5)return;
    float patch=lerp(0.5,surfaceNoise3(relative,1),patchLod);
    float province=lerp(0.5,surfaceNoise3(relative,8),provinceLod);
    float4 weights=surfaceWeights(relative,normal,patch,province,worldFootprint);
    // Subtract the third contribution before top-two normalization. At the
    // selection boundary both competing small contributions go to zero.
    if(surfaceMode.w<2.5) {
        uint first=0;[unroll] for(uint j=1;j<4;++j)if(weights[j]>weights[first])first=j;
        uint second=(first+1)%4;[unroll] for(uint k=0;k<4;++k)if(k!=first && weights[k]>weights[second])second=k;
        float threshold=0;[unroll] for(uint l=0;l<4;++l)if(l!=first && l!=second)threshold=max(threshold,weights[l]);
        float4 firstMask=float4(first==0,first==1,first==2,first==3);
        float4 secondMask=float4(second==0,second==1,second==2,second==3);
        float4 pruned=max(0,weights-threshold)*(firstMask+(surfaceMode.w>1.5?secondMask:0))+firstMask*1e-5;
        weights=pruned/max(dot(pruned,1),1e-8);
    }
    float footprint=worldFootprint/materialDetail.x;
    float fade=surfaceParams.w>0.5?1-smoothstep(surfaceLod.x,surfaceLod.y,footprint):1;
    dx=dx/materialDetail.x*exp2(materialDetail.w);dy=dy/materialDetail.x*exp2(materialDetail.w);
    MaterialDetail samples[4];float4 blended=weights;
    float maximum=-1;
    [unroll] for(uint layer=0;layer<4;++layer) {
        samples[layer]=(MaterialDetail)0;samples[layer].color=float4(0.5,0.5,0.5,0.9-layer*0.08);samples[layer].height=0.5;
        [branch] if(weights[layer]>0.001 && fade>0.001)samples[layer]=surfaceProjected(relative,normal,dx,dy,pixel,layer);
        maximum=max(maximum,weights[layer]+samples[layer].height*fade);
    }
    if(surfaceMode.y>0.5 && fade>0.001) {
        [unroll] for(uint h=0;h<4;++h)blended[h]=weights[h]*max(0.001,weights[h]+samples[h].height*fade-maximum+surfaceParams.x);
        blended/=max(dot(blended,1),1e-8);
    }
    float3 color=0,gradient=0;float moment=0,r=0;
    [unroll] for(uint m=0;m<4;++m) {
        float3 modulation=max(0.12,1+(samples[m].color.rgb-0.5)*materialDetail.z*1.8*fade);
        color+=surfacePalette(m)*modulation*blended[m];gradient+=samples[m].gradient*blended[m];
        moment+=samples[m].moment*blended[m];r+=samples[m].color.a*blended[m];
    }
    // Retain a small amount of the existing large-scale elevation/geology tint.
    float luminance=dot(albedo,float3(0.2126,0.7152,0.0722));
    color*=lerp(0.85,1.15,saturate(luminance*2));
    if(surfaceLod.z>0.5)color*=max(0.2,1+surfaceParams.y*((patch-0.5)*1.3+(province-0.5)*0.7));
    albedo=lerp(albedo,color,provinceLod);
    float variance=max(0,moment-dot(gradient,gradient))*materialDetail.y*materialDetail.y*fade*fade;
    gradient*=materialDetail.y*fade;
    normal=normalize(normal-(gradient-normal*dot(normal,gradient)));
    roughness=lerp(roughness,saturate(r+variance*materialMode.z*0.4),provinceLod);
}

Texture2D<float4> gAlbedo : register(t0);

float ecologyContactOcclusion(float3 relative,float3 radial,float depth) {
    const float3 origin=relative+radial*.026;
    const float3 slopes=float3(dot(sunlight.xyz,cameraRight.xyz)*projection.x,
                                dot(sunlight.xyz,cameraUp.xyz)*projection.y, dot(sunlight.xyz,cameraForward.xyz));
    const float3 start=float3(dot(origin,cameraRight.xyz)*projection.x,
                              dot(origin,cameraUp.xyz)*projection.y, depth+.026*dot(radial,cameraForward.xyz));
    const float offsets[6]={.08,.19,.36,.62,.93,1.34};
    float shade=0;
    [unroll] for (uint i=0;i<6;++i) {
        const float3 p=start+slopes*offsets[i];
        const float2 uv=(p.xy/max(projection.z,p.z)+temporalJitter.xy)*float2(.5,-.5)+.5;
        if (p.z<=projection.z || any(uv<=0) || any(uv>=1)) continue;
        const int2 pixel=int2(uv*renderParams.xy);
        const float sampledDepth=gDepth.Load(int3(pixel,0));
        const float gap=p.z-projection.z/max(1e-9,sampledDepth);
        const float thickness=.082+.13*offsets[i];
        if (gap>.012 && gap<thickness && abs(gAlbedo.Load(int3(pixel,0)).a*255-252)<.5) {
            const float2 border=min(uv,1-uv);
            const float edge=smoothstep(.002,.024,min(border.x,border.y));
            const float hit=smoothstep(.012,.037,gap)*(1-smoothstep(thickness*.54,thickness,gap));
            shade=max(shade,edge*hit/(1+.57*offsets[i]));
        }
    }
    return shade;
}

float ecologyGroundVisibility(float3 relative,float depth,float distance,float coverage) {
    if (shadowSettings.x<.5 || ecologyParams.z<.5) return 1;
    const float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
    const float sunHeight=dot(radial,sunlight.xyz);
    const float day=smoothstep(.023,.17,sunHeight);
    // Average canopy extinction survives the grass geometry and contact LODs.
    // The sample offsets toward the sun so the long-range pattern has a light direction.
    float shadow=1;
    if (coverage>.001) {
        const float pixelMeters=distance/max(1,.5*renderParams.y*projection.y);
        const float3 upwind=relative+sunlight.xyz*(.52/max(.15,sunHeight));
        const float patch=.5+.5*meadowPlantDrift(upwind,radial)*(1-smoothstep(.85,12,pixelMeters));
        shadow=1-coverage*day*(.135+.14*patch)*(.79+.21*(1-saturate(sunHeight)));
    }
    const float footprint=distance/max(1,.5*renderParams.y*projection.y);
    const float detailWeight=(1-smoothstep(11,56,distance))*(1-smoothstep(.058,.18,footprint))*day;
    if (ecologyWind.w<.5 || detailWeight<=.001) return shadow;
    const float sample=1-.48*ecologyContactOcclusion(relative,radial,depth);
    return lerp(shadow,sample,detailWeight*lerp(1,.67,saturate(coverage)));
}

// Rest of the cloud module: ground shadows and the composite/entry points.
// Split from clouds.hlsl because MSVC caps one string literal at 16,380 bytes.

float3 compositeClouds(float3 background, float2 uv, float opaqueDistance) {
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return background;
    float2 p = uv * cloudRender.zw - 0.5;
    int2 first = int2(floor(p));
    float2 fraction = frac(p);
    float4 total = 0;
    float totalWeight = 0;
    const float local=localCloudWeight(opaqueDistance)*(1-smoothstep(1000,27000,opaqueDistance));
    const float depthSigma=lerp(max(100,opaqueDistance*.015),max(2,opaqueDistance*.008),local);
    const float occlusionSlack=lerp(max(100,opaqueDistance*.01),max(2,opaqueDistance*.004),local);
    [unroll] for (int y = 0; y < 2; ++y) [unroll] for (int x = 0; x < 2; ++x) {
        int2 pixel = clamp(first + int2(x, y), int2(0, 0), int2(cloudRender.zw) - 1);
        float2 distances = cloudDistances.Load(int3(pixel, 0)).xy;
        float w = (x ? fraction.x : 1 - fraction.x) * (y ? fraction.y : 1 - fraction.y);
        // Reject low-resolution samples across foreground/sky discontinuities.
        w *= exp(-abs(distances.y-opaqueDistance)/depthSigma);
        if (distances.x>opaqueDistance+occlusionSlack) w=0;
        total += cloudLighting.Load(int3(pixel, 0)) * w;
        totalWeight += w;
    }
    if (totalWeight < 0.0001) return background;
    total /= totalWeight;
    return total.rgb + total.a * background;
}

// Broad weather shadows: deliberately use the global mask so unresolved cloud
// billows do not become a flickering carpet of shadow dots in orbital views.
float cloudGroundShadow(float3 position) {
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return 1;
    float radius = 0.5 * (cloudLayer.x + cloudLayer.y);
    float b = dot(position, sunlight.xyz);
    float c = dot(position, position) - radius * radius;
    float root = sqrt(max(0, b * b - c));
    float t = b < 0 ? root - b : -c / max(1, root + b);
    float3 p = position + sunlight.xyz * t;
    const float3 advected=p+cloudRotationOffset(p,cloudWind.xy);
    float cover=max(orographicCloud(p),max(cloudWeather(advected,5000).x,largeCloudWeather(advected,5000).x));
    float optical = cover * (cloudLayer.y - cloudLayer.x) * cloudLayer.w * 0.45;
    const float3 relative=(position-planetEyeHi.xyz)-planetEyeLo.xyz;
    return (.25+.75*exp(-optical))*stormGroundShadow(relative);
}

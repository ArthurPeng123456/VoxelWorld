Texture2D<float4> gNormal : register(t1);
Texture2DArray<float> shadowMaps : register(t3);
Texture2D<float4> hdrScene : register(t4);
SamplerComparisonState shadowSampler : register(s0);
Texture2D<float4> resolvedMaterialColor : register(t22);
Texture2D<float4> resolvedMaterialNormal : register(t23);

struct GBuffer { float4 albedo : SV_Target0; float4 normal : SV_Target1; float4 motion : SV_Target2; uint primitiveRecord : SV_Target3; };
static const uint ecologyPixelTag = 0x80000000u;
GBuffer surfacePS(Surface input,uint primitive:SV_PrimitiveID) {
    GBuffer result;
    result.albedo = input.material;
    int code = int(round(input.material.a * 255));
    result.normal = float4(normalize(input.normal), code == 253 ? 0.35 : code == 254 ? 0.5 : 0.85);
    result.motion = float4(clipUv(input.previous), input.previous.z > 0.5 ? input.previous.w : -1, code);
    result.primitiveRecord=primitiveBase+primitive+1;
    return result;
}
GBuffer surfaceTransitionPS(Surface input,uint primitive:SV_PrimitiveID) {
    clipTerrainTransition(input.clip.xy);
    return surfacePS(input,primitive);
}

float3 terrainAlbedo(int lod, float2 profile, float detail) {
    if (sunlight.w > 0.5) {
        if (lod == 0) return float3(0.19, 0.72, 0.83);
        if (lod == 1) return float3(0.28, 0.63, 0.38);
        if (lod == 2) return float3(0.81, 0.63, 0.29);
        if (lod == 3) return float3(0.53, 0.43, 0.64);
        return lerp(float3(0.95, 0.35, 0.22), float3(0.12, 0.22, 0.46), saturate((lod - 4) / 8.0));
    }
    float height = lerp(660.0 / 850.0, profile.x, detail);
    return float3(0.35, 0.41, 0.47) + float3(0.31, 0.18, 0.06) * height +
           float3(0.09, 0.04, 0.03) * (profile.y * detail);
}

struct MaterialTargets { float4 color : SV_Target0; float4 normal : SV_Target1; };
MaterialTargets evaluateSurfaceGrad(float3 relative,float3 derivativeX,float3 derivativeY,float4 normalData,float4 source,float2 screenPixel) {
    MaterialTargets result;
    result.color=source;result.normal=normalData;
    uint code=(uint)round(source.a*255);
    if(code>=252 || normalData.w<=0)return result;
    float distance=length(relative),metersPerPixel=distance/max(1,0.5*renderParams.y*projection.y);
    float detail=1-smoothstep(32,256,metersPerPixel);
    float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
    float3 normal=normalize(lerp(radial,normalData.xyz,detail));
    float roughness=normalData.w,footprint=metersPerPixel/max(0.24,dot(normal,-normalize(relative)));
    float3 albedo;
    if(terrainParams.x>2.5 && sunlight.w<0.5) {
        const float lengths=max(length(derivativeX),length(derivativeY));
        footprint=max(footprint,min(lengths,footprint*3));
        const float gradientLimit=min(1,footprint*1.8/max(lengths,1e-6));
        float meadow;
        const float stoneExposure=code==251?saturate(normalData.w-1):0;
        albedo=ecologyTerrainMaterial(relative,radial,derivativeX*gradientLimit,derivativeY*gradientLimit,
                                     screenPixel,source.rgb,footprint,stoneExposure,normal,roughness,meadow);
        source.a=meadow;
    } else if(terrainParams.x>0.5 && sunlight.w<0.5)
        albedo=geologyMaterial(radial,relative,source.rgb,footprint,detail,normal,roughness);
    else albedo=terrainAlbedo(code,source.rg,detail);
    if(sunlight.w<0.5 && terrainParams.x<2.5)applyMaterialDetail(relative,derivativeX,derivativeY,screenPixel,albedo,normal,roughness);
    result.color=float4(albedo,source.a);result.normal=float4(normal,roughness);return result;
}
MaterialTargets evaluateMaterial(float2 screenPixel) {
    int2 pixel=int2(screenPixel);
    float4 source=gAlbedo.Load(int3(pixel,0)),normalData=gNormal.Load(int3(pixel,0));
    float depth=gDepth.Load(int3(pixel,0));
    float3 relative=cameraRay(screenPixel/renderParams.xy)*(projection.z/max(1e-12,depth));
    return evaluateSurfaceGrad(relative,ddx(relative),ddy(relative),normalData,source,screenPixel);
}
MaterialTargets materialPS(Sky input) { return evaluateMaterial(input.clip.xy); }

float4 shadowVS(float3 hi : POSITION0, float3 lo : POSITION1) : SV_Position {
    DF3 translated = df3Sub(df3(hi, lo), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    float4 relative = float4(translated.hi + translated.lo, 1);
    uint first = cascadeIndex * 3;
    return float4(dot(shadowRows[first], relative), dot(shadowRows[first + 1], relative),
                  dot(shadowRows[first + 2], relative), 1);
}
float shadowAt(uint index, float3 relative, float3 normal) {
    float normalBias = shadowTexels[index] * shadowSettings.z * (0.35 + 0.65 * (1 - saturate(dot(normal, sunlight.xyz))));
    float4 p = float4(relative + normal * normalBias, 1);
    uint first = index * 3;
    float3 shadow = float3(dot(shadowRows[first], p), dot(shadowRows[first + 1], p), dot(shadowRows[first + 2], p));
    float2 uv = shadow.xy * float2(0.5, -0.5) + 0.5;
    if (any(uv < 0) || any(uv > 1) || shadow.z < 0 || shadow.z > 1) return 1;
    float sum = 0;
    [unroll] for (int y = -1; y <= 1; ++y) [unroll] for (int x = -1; x <= 1; ++x)
        sum += shadowMaps.SampleCmpLevelZero(shadowSampler,
            float3(uv + float2(x, y) * shadowSettings.y, index), shadow.z - shadowBiases[index]);
    return sum / 9;
}
float visibility(float3 relative, float3 normal, float depth) {
    [branch] if (shadowSettings.x < 0.5 || depth > shadowSplits.w) return 1;
    uint index = depth <= shadowSplits.x ? 0 : depth <= shadowSplits.y ? 1 : depth <= shadowSplits.z ? 2 : 3;
    float value = shadowAt(index, relative, normal);
    float previous = index ? shadowSplits[index - 1] : projection.z;
    float blend = smoothstep(0.9, 1, (depth - previous) / max(1, shadowSplits[index] - previous));
    [branch] if (blend <= 0) return value;
    float next = index < 3 ? shadowAt(min(index + 1, 3u), relative, normal) : 1;
    return lerp(value, next, blend);
}

struct EcologyProxyShadow {
    float3 center; float radius;
    float transition, fromVisibility, toVisibility, opacity;
};
StructuredBuffer<EcologyProxyShadow> ecologyShadowProxies : register(t40);
StructuredBuffer<uint2> ecologyShadowBins : register(t41);
StructuredBuffer<uint> ecologyShadowReferences : register(t42);

float ecologyDistanceVisibility(float3 relative, float distance) {
    if (ecologyField.x <= 0 || distance < ecologyField.z || distance >= ecologyField.w) return 1;
    const float4 receiver = float4(relative,1);
    const float3 q=float3(dot(ecologyFieldRows[0],receiver),dot(ecologyFieldRows[1],receiver),dot(ecologyFieldRows[2],receiver));
    const int edge=(int)ecologyField.x;
    const int2 bin=int2(floor(q.xy/ecologyField.y))+edge/2;
    if(any(bin<0)||any(bin>=edge))return 1;
    const uint2 span=ecologyShadowBins[bin.y*edge+bin.x];
    float visibility=1;
    [loop] for(uint j=0;j<span.y;++j) {
        const EcologyProxyShadow proxy=ecologyShadowProxies[ecologyShadowReferences[span.x+j]];
        const float3 delta=proxy.center-q;
        // Minimum signed distance to the caster along the receiver-to-sun ray.
        // The bin bounds cover the largest penumbra used here.
        if(delta.z<.25)continue;
        const float d2=dot(delta.xy,delta.xy);
        const float maxDistance=proxy.radius+2.65;
        if(d2>maxDistance*maxDistance)continue;
        const float sd=sqrt(d2)-proxy.radius;
        const float penumbra=clamp(.18+(delta.z-proxy.radius)*.026,.18,2.65);
        const float fade=smoothstep(0,ecologyParams.y,ecologyParams.x-proxy.transition);
        const float opacity=proxy.opacity*lerp(proxy.fromVisibility,proxy.toVisibility,fade);
        visibility=min(visibility,1-opacity*(1-smoothstep(-penumbra*.55,penumbra,sd)));
        if(visibility<.07)break;
    }
    const float weight=smoothstep(ecologyField.z,ecologyField.z+75,distance)*
        (1-smoothstep(ecologyField.w*.81,ecologyField.w,distance));
    return lerp(1,visibility,weight);
}

float3 skyRadiance(float3 ray) {
    float2 ground;
    bool hit = dfRaySphere(planetEye(), ray, float2(atmosphere.x + terrainParams.z, 0), ground) && ground.x > 0;
    float3 transmittance;
    float3 inscatter = scatter(planetEye(), ray, hit ? ground.x : projection.w, transmittance);
    float3 background = hit ? 0 : float3(0.0008, 0.0012, 0.002);
    if (!hit) background += 20 * smoothstep(cos(0.0048), cos(0.0044), dot(ray, sunlight.xyz));
    return background * transmittance + inscatter;
}
float4 deferredPS(Sky input) : SV_Target {
    int2 pixel = int2(input.clip.xy);
    float depth = gDepth.Load(int3(pixel, 0));
    float3 ray = cameraRay(input.clip.xy / renderParams.xy);
    float4 normalData = gNormal.Load(int3(pixel, 0));
    float2 uv = input.clip.xy / renderParams.xy;
    if (depth <= 0 || normalData.w <= 0)
        return float4(compositeLandscapeAir(skyRadiance(normalize(ray)), uv, normalize(ray),
            depth > 0 ? (projection.z / depth) * length(ray) : projection.w), 1);
    float4 material = gAlbedo.Load(int3(pixel, 0));
    int code = int(round(material.a * 255));
    float viewDepth = projection.z / depth;
    float3 relative = ray * viewDepth;
    float distance = length(relative);
    if (code == 255) return float4(compositeLandscapeAir(material.rgb * 4, uv, ray/max(length(ray),1e-6), distance), 1);
    float3 viewDirection = relative / max(distance, 1e-6);
    float airDistance = distance;
    float3 normal = normalize(normalData.xyz);
    float3 shadowNormal = normal;
    float roughness = normalData.w;
    float3 albedo = material.rgb;
    [branch] if (code < 252) {
        float metersPerPixel = distance / max(1, 0.5 * renderParams.y * projection.y);
        float detail = 1 - smoothstep(32, 256, metersPerPixel);
        float3 radial = normalize(planetEyeHi.xyz + (planetEyeLo.xyz + relative));
        [branch] if (detail < 1) {
            normal = normalize(lerp(radial, normal, detail));
            // Planetary mesh chords dip below the reference sphere. Use its continuous
            // air path at a distance, fading back to mesh depth near the silhouette.
            [branch] if (cameraRight.w > 0.5) {
                float2 ground;
                if (dfRaySphere(planetEye(), viewDirection, float2(atmosphere.x, 0), ground) && ground.x > 0) {
                    float interior = smoothstep(0.02, 0.1, (ground.y - ground.x) / (2 * atmosphere.x));
                    airDistance = lerp(distance, ground.x, (1 - detail) * interior);
                }
            }
        }
        shadowNormal = normal;
    }
    float4 shadedNormal=resolvedMaterialNormal.Load(int3(pixel,0));
    normal=normalize(shadedNormal.xyz);roughness=shadedNormal.w;
    const float4 resolved=resolvedMaterialColor.Load(int3(pixel,0));
    albedo=resolved.rgb;
    float diffuse = max(0, dot(normal, sunlight.xyz));
    float shadow = visibility(relative, shadowNormal, viewDepth);
    if (terrainParams.x > 2.5) {
        shadow=min(shadow,ecologyDistanceVisibility(relative,distance));
        float canopy=0;
        if (code<252 && sunlight.w<.5) canopy=resolved.a;
        else if (code==252 && gMotion.Load(int3(pixel,0)).w>256.5) canopy=1;
        shadow=min(shadow,ecologyGroundVisibility(relative,viewDepth,distance,canopy));
    }
    if (code < 252) shadow *= cloudGroundShadow(planetEyeHi.xyz + (planetEyeLo.xyz + relative));
    if (code == 252) diffuse += .23 * max(0, -dot(normal,sunlight.xyz));
    float3 eyeDirection = -viewDirection;
    float3 halfVector = normalize(sunlight.xyz + eyeDirection);
    float specular = pow(saturate(dot(normal, halfVector)), lerp(96, 8, roughness)) * 0.08;
    float3 radiance = albedo * (0.12 + 1.8 * diffuse * shadow) + specular * shadow;
    [branch] if (terrainParams.x>2.5 && code<252 && roughness<.61) {
        const float ice=(1-smoothstep(.39,.61,roughness))*smoothstep(.024,.085,albedo.b-albedo.r);
        const float grazing=1-saturate(dot(normal,eyeDirection));
        const float fresnel=.021+.43*grazing*grazing*grazing*grazing*grazing;
        const float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
        const float sky=smoothstep(-.24,.78,dot(reflect(viewDirection,normal),radial));
        const float daylight=smoothstep(-.12,.23,dot(radial,sunlight.xyz));
        radiance+=ice*fresnel*sky*daylight*float3(.19,.32,.46);
    }
    if (code == 253) {
        float facing = saturate(dot(normal, eyeDirection));
        float rim = 1 - facing;
        radiance += material.rgb * (0.22 * facing + 0.09 * rim * rim);
    }
    float3 transmittance;
    float3 inscatter = scatter(planetEye(), viewDirection, airDistance, transmittance);
    return float4(compositeLandscapeAir(radiance * transmittance + inscatter, uv, viewDirection, distance), 1);
}
float4 linePS(Surface input) : SV_Target { return float4(input.material.rgb * 2, 0); } // Reactive debug overlay.

float4 modelStudioPS(Sky input) : SV_Target {
    const int3 pixel=int3(int2(input.clip.xy),0);
    const float4 normal=resolvedMaterialNormal.Load(pixel);
    if (gDepth.Load(pixel)<=0 || normal.w<=0)
        return float4(lerp(float3(.017,.023,.033),float3(.046,.058,.074),1-input.clip.y/renderParams.y),1);
    const float3 albedo=resolvedMaterialColor.Load(pixel).rgb;
    const float3 n=normalize(normal.xyz);
    const float nl=dot(n,sunlight.xyz);
    const float leaf=round(gAlbedo.Load(pixel).a*255)==252?.16:0;
    const float3 eye=-normalize(cameraRay(input.clip.xy/renderParams.xy));
    const float specular=.048*pow(saturate(dot(n,normalize(eye+sunlight.xyz))),lerp(64,6,saturate(normal.w)));
    return float4(albedo*(.36+1.24*saturate(nl)+leaf*saturate(-nl))+specular,1);
}

// ACES filmic fit (Narkowicz), then linear -> sRGB. Applied exactly once.
float toSrgb(float x) { return x <= 0.0031308 ? 12.92 * x : 1.055 * pow(x, 1.0 / 2.4) - 0.055; }
float3 acesToneMap(float3 radiance, float exposure) {
    float3 x = max(radiance, 0) * exposure;
    float3 mapped = saturate((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14));
    return float3(toSrgb(mapped.x), toSrgb(mapped.y), toSrgb(mapped.z));
}
float4 toneMapPS(Sky input) : SV_Target {
    int2 pixel = int2(input.clip.xy);
    [branch] if (ecologySelection.x != 0 && triangleIds.Load(int3(pixel, 0)) == ecologySelection.x) {
        const int2 last = int2(renderParams.xy) - 1;
        const int2 edgeOffsets[4] = {int2(-2,0), int2(2,0), int2(0,-2), int2(0,2)};
        [unroll] for (int edge = 0; edge < 4; ++edge) {
            const int2 p = clamp(pixel + edgeOffsets[edge], int2(0,0), last);
            if (triangleIds.Load(int3(p, 0)) != ecologySelection.x) return float4(1, .67, .2, 1);
        }
    }
    float3 radiance = taaResolved.Load(int3(pixel, 0)).rgb;
    [branch] if (taaParams.x > 0.5 && taaFilter.z > 0) {
        float3 mean = 0, lower = radiance, upper = radiance;
        const int2 offsets[4] = {int2(-1,0), int2(1,0), int2(0,-1), int2(0,1)};
        [unroll] for (int i = 0; i < 4; ++i) {
            int2 p = clamp(pixel + offsets[i], int2(0,0), int2(renderParams.xy) - 1);
            float3 c = taaResolved.Load(int3(p, 0)).rgb;
            mean += c * 0.25; lower = min(lower, c); upper = max(upper, c);
        }
        const float sharpen=terrainParams.x>2.5 && gMotion.Load(int3(pixel,0)).w>255.5 ? .28*taaFilter.z : taaFilter.z;
        radiance = clamp(radiance + (radiance - mean) * sharpen, lower, upper);
    }
    if (renderParams.w < 0.5) return float4(acesToneMap(radiance, renderParams.z), 1);
    float3 x = max(radiance, 0) * renderParams.z;
    float3 mapped = renderParams.w < 1.5 ? x / (1 + x) : saturate(x);
    return float4(toSrgb(mapped.x), toSrgb(mapped.y), toSrgb(mapped.z), 1);
}

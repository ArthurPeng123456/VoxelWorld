// Planetary cloud prototype. Global weather controls where clouds exist;
// local 3D noise only shapes those regions. Each scale is filtered separately.
Texture2D<float> gDepth : register(t2);
Texture3D<float4> cloudNoise : register(t6);
Texture2D<float4> cloudLighting : register(t7);
Texture2D<float4> cloudDistances : register(t8);
TextureCube<float4> seaWeatherCube : register(t38);
SamplerState cloudSampler : register(s1);

float cloudLod(float footprint, float period) {
    return clamp(log2(max(1, footprint * 64 / period)), 0, 6);
}

// Subtract the inner sphere from the outer sphere, preserving BOTH intervals
// for rays that cross the hollow layer. This also handles cameras inside it.
float4 cloudIntervals(DF3 eye, float3 ray, float limit) {
    float2 outer, inner;
    if (!dfRaySphere(eye, ray, float2(cloudLayer.y, 0), outer)) return 0;
    float a = max(0, outer.x), b = min(limit, outer.y);
    if (b <= a) return 0;
    if (!dfRaySphere(eye, ray, float2(cloudLayer.x, 0), inner) || inner.y <= a || inner.x >= b)
        return float4(a, b, 0, 0);
    float2 first = float2(a, min(b, inner.x)), second = float2(max(a, inner.y), b);
    if (first.y <= first.x) return second.y > second.x ? float4(second, 0, 0) : 0;
    return float4(first, second.y > second.x ? second : float2(0, 0));
}

float2 cloudWeather(float3 position, float footprint) {
    float3 direction = normalize(position);
    float3 seed = terrainParams.y * float3(0.137, 0.273, 0.197);
    float3 q = direction * (atmosphere.x / (4 * cloudShape.x)) + seed;
    float lod = cloudLod(footprint, 4 * cloudShape.x);
    float4 a = cloudNoise.SampleLevel(cloudSampler, q, lod);
    float3 warp = float3(a.a - 0.5, a.r - 0.5, a.a - a.r) * 0.24;
    float4 b = cloudNoise.SampleLevel(cloudSampler, q * 2.03 + warp + float3(0.31, 0.67, 0.19), lod + 1);
    float4 c = cloudNoise.SampleLevel(cloudSampler, q * 5.17 + warp * 1.7 + float3(0.73, 0.11, 0.43), lod + 2.4);
    float front = 0.5 + 0.5 * sin(dot(direction, float3(8, 13, 3)) + a.a * 4);
    float weather = a.r * 0.55 + b.r * 0.23 + c.a * 0.15 + front * 0.07;
    float threshold = 1.035 - cloudLayer.z;
    float coverage = smoothstep(threshold - 0.11, threshold + 0.11, weather);
    return float2(coverage, a.a);
}

float4 largeCloudWeather(float3 position,float footprint) {
    [branch] if (cloudSea.x<=0) return 0;
    // The cube supplies the same spherical systems to view rays and shadow
    // rays. Footprint is in meters along the reference sphere.
    const float mip=clamp(log2(max(1,footprint*256/(atmosphere.x*1.5707963))),0,8);
    float4 weather=seaWeatherCube.SampleLevel(cloudSampler,position,mip);
    weather.x=smoothstep(.13,.84,weather.x)*cloudSea.x*smoothstep(.02,.42,cloudLayer.z);
    return weather;
}

float cloudDetailBand(float3 position, float footprint, float period, float3 phase) {
    // The Worley channel has 16 feature cells across the periodic volume.
    // Fade this band across its sampling limit, independently of the others.
    float feature = period / 16;
    float visible = 1 - smoothstep(feature * 0.25, feature * 0.67, footprint);
    [branch] if (visible <= 0) return 0;
    float value = cloudNoise.SampleLevel(cloudSampler, position / period + phase, cloudLod(footprint, period)).b;
    float mean = cloudNoise.SampleLevel(cloudSampler, 0.5, 6).b;
    return (value - mean) * visible * visible;
}

float localCloudWeight(float distance) {
    return (1-smoothstep(45000,145000,distance))*saturate(cloudShape.z);
}

float cloudFastMotion(float distance,float travel) {
    return (1-smoothstep(140000,180000,distance))*smoothstep(100,660,travel);
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint, float localWeight) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    float h = (height - bottom) / thickness;
    if (h <= 0 || h >= 1) return 0;
    const float bank=orographicCloud(position);
    position += cloudRotationOffset(position, cloudWind.xy);
    const float4 sea=largeCloudWeather(position,footprint);
    float2 weather = cloudWeather(position, footprint);
    const float ordinaryCover=max(weather.x,bank);
    weather.x=max(ordinaryCover,sea.x);
    if (weather.x <= 0.001) return 0;
    float period = cloudShape.y * 8;
    // Convection height: a mid-scale field decides how tall this column grows.
    // Without it every cell tops out at the same altitude and the deck reads as
    // one flat sheet instead of a field of towers with different heights.
    float tower = cloudNoise.SampleLevel(cloudSampler, position / period, cloudLod(footprint, period)).r;
    float top = lerp(0.38, 1.0, saturate(lerp(weather.y, tower, 0.65)));
    top=lerp(top,.48+.42*sea.y+.11*tower,sea.x);
    float profile = smoothstep(0, 0.10, h) * (1 - smoothstep(top * 0.72, top, h));
    if (profile <= 0 && localWeight <= .001) return 0;
    float verticalStretch = clamp(cloudShape.y / (thickness * 0.6), 1, 24);
    float3 shapedPosition = position + normalize(position) * (height - bottom) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    // Remove unresolved billows rather than inventing thousands of tiny clouds
    // at orbital distances. The global weather mask remains unchanged.
    float detail = 1 - smoothstep(3000, 35000, footprint);
    shape = lerp(0.5, shape, detail);
    float amount = saturate((shape - 0.60 + weather.x * 0.22) * 5);
    // Preserve large holes in oceanic decks, even when the ray footprint
    // has filtered away the individual billows.
    const float sheet=sea.x*smoothstep(.23,.68,.54*shape+.32*sea.z+.28*sea.w);
    amount=max(amount,sheet);
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1 && detailFootprint < cloudShape.y * (0.5 * 0.67 / 16)) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.13, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.055, float3(0.83, 0.37, 0.17));
        // The zero-mean bands affect the partially occupied boundary. The
        // amount*(1-amount) envelope preserves clear air and opaque cores.
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * (0.62 * edge + 0.57 * curl + 0.43 * wisps));
    }
    const float globalDensity=amount*profile;
    [branch] if (localWeight<=.001) return globalDensity;

    // Periodic, wind-advected 3D billow volumes. The weather envelope places
    // the cloud, while these bands give it rounded cores and broken edges.
    const float3 up=normalize(position);
    const float form=clamp(cloudShape.y*.78,14000,47000);
    const float3 horizontal=position-up*(height-bottom);
    const float4 convection=cloudNoise.SampleLevel(cloudSampler,horizontal/form+float3(.17,.51,.72),cloudLod(footprint,form));
    const float3 bend=(convection.rgb-.5)*min(3600,form*.11);
    const float3 volume=position+bend;
    const float4 lobe=cloudNoise.SampleLevel(cloudSampler,volume/(form*.68),cloudLod(footprint,form*.68));
    const float4 billow=cloudNoise.SampleLevel(cloudSampler,volume.zxy/(form*.275)+float3(.43,.79,.21),cloudLod(detailFootprint,form*.275));
    const float rim=cloudDetailBand(volume.yzx,detailFootprint,form*.17,float3(.31,.67,.12));
    const float localTop=lerp(.42,1,smoothstep(.19,.72,.76*convection.g+.24*weather.y));
    const float localProfile=smoothstep(.005,.14,h)*(1-smoothstep(localTop*.69,localTop,h));
    const float boundary=(lobe.g-.50)*.82+(billow.g-.50)*.63+rim*.27+.24*ordinaryCover-.135;
    const float edgeWidth=lerp(.046,.105,smoothstep(28,490,detailFootprint));
    float density=smoothstep(-edgeWidth,.20+edgeWidth,boundary)*localProfile;
    [branch] if (sea.x>.001) {
        // A low deck connects the system. Higher billows grow in partly
        // separate groups, so the full macro cover does not fill every gap.
        const float broad=smoothstep(.26,.76,.64*convection.g+.36*lobe.g);
        const float roof=.39+.18*sea.y+.45*broad;
        const float baseRoof=.28+.17*sea.y+.08*(sea.z-.5);
        const float bed=smoothstep(.015,.12,h)*(1-smoothstep(baseRoof*.64,baseRoof,h));
        const float column=smoothstep(.11,.29,h)*(1-smoothstep(roof-.19,roof,h));
        const float curls=(lobe.g-.49)*1.22+(billow.g-.48)*.82+rim*.24;
        const float gaps=(convection.r-.51)*.39+(sea.z-.5)*.10;
        const float puff=smoothstep(-edgeWidth,.16+edgeWidth,curls+gaps+.035)*column;
        const float shelf=bed*(.36+.51*smoothstep(.22,.74,lobe.g+rim*.08));
        density=lerp(density,max(shelf,puff),sea.x);
    }
    return lerp(globalDensity,density,localWeight);
}

float cloudPhase(float cosine, float g) {
    return (1 - g * g) / (12.5663706 * pow(max(0.001, 1 + g * g - 2 * g * cosine), 1.5));
}

float4 cloudSolarIntervals(float height, float radial) {
    float topHeight = cloudLayer.y - atmosphere.x;
    float c = (height - topHeight) * (2 * atmosphere.x + height + topHeight);
    float root = sqrt(max(0, radial * radial - c));
    float span = radial < 0 ? root - radial : -c / max(1, root + radial);
    float bottom = cloudLayer.x - atmosphere.x;
    float innerC = (height - bottom) * (2 * atmosphere.x + height + bottom);
    float gap = radial * radial - innerC;
    [branch] if (radial < 0 && gap > 0) {
        float exitGap = -radial + sqrt(gap);
        return float4(0, innerC / exitGap, exitGap, span);
    }
    return float4(0, max(0, span), 0, 0);
}

float3 cloudSun(float3 position, float height, float footprint,float localWeight) {
    float radial = dot(position, sunlight.xyz);
    float groundDelta = height * (2 * atmosphere.x + height);
    if (radial < 0 && radial * radial > groundDelta) return 0;
    [branch] if (cloudShape.w <= 0) return 1;
    float4 intervals = cloudSolarIntervals(height, radial);
    float extinction = cloudLayer.w * cloudShape.w;
    float optical = 0;
    int farSteps = cloudRender.y <= 32 ? 3 : cloudRender.y >= 96 ? 6 : 4;
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[2 * segment], end = intervals[2 * segment + 1];
        if (end <= start) continue;
        float nearSpan = segment == 0 ? min(end - start, 1600) : 0;
        float farSpan = end - start - nearSpan;
        float previous = start;
        [loop] for (int i = nearSpan > 0 ? 0 : 2; i < farSteps + 2; ++i) {
            float u = max(0, i - 1) / float(farSteps);
            float next = start + (i == 0 ? nearSpan * 0.13 : nearSpan + u * u * farSpan);
            float step = next - previous;
            float t = 0.5 * (next + previous);
            previous = next;
            if (step <= 0) continue;
            float delta = groundDelta + t * (2 * radial + t);
            float h = delta / (sqrt(max(0, atmosphere.x * atmosphere.x + delta)) + atmosphere.x);
            float filter = max(footprint, max(step * 0.65, t * 0.0047));
            const float localLight=localWeight*(1-smoothstep(1400,14500,t));
            optical += cloudSample(position + sunlight.xyz * t,h,filter,filter,localLight)*step*extinction;
            if (optical >= 8) break;
        }
    }
    // Three octaves of progressively weaker extinction stand in for light that
    // has scattered several times inside the cloud. A single exp() left thick
    // cores with only the ambient term, which read as grey cotton instead of
    // the luminous interiors the reference captures show.
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}

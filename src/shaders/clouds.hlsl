// Planetary cloud prototype. Global weather controls where clouds exist;
// local 3D noise only shapes those regions. Each scale is filtered separately.
Texture2D<float> gDepth : register(t2);
Texture3D<float4> cloudNoise : register(t6);
Texture2D<float4> cloudLighting : register(t7);
Texture2D<float4> cloudDistances : register(t8);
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

float cloudSample(float3 position, float height, float footprint, float detailFootprint) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    float h = (height - bottom) / thickness;
    if (h <= 0 || h >= 1) return 0;
    position += cloudRotationOffset(position, cloudWind.xy);
    float2 weather = cloudWeather(position, footprint);
    if (weather.x <= 0.001) return 0;
    float period = cloudShape.y * 8;
    // Convection height: a mid-scale field decides how tall this column grows.
    // Without it every cell tops out at the same altitude and the deck reads as
    // one flat sheet instead of a field of towers with different heights.
    float tower = cloudNoise.SampleLevel(cloudSampler, position / period, cloudLod(footprint, period)).r;
    float top = lerp(0.38, 1.0, saturate(lerp(weather.y, tower, 0.65)));
    float profile = smoothstep(0, 0.10, h) * (1 - smoothstep(top * 0.72, top, h));
    if (profile <= 0) return 0;
    float verticalStretch = clamp(cloudShape.y / (thickness * 0.6), 1, 24);
    float3 shapedPosition = position + normalize(position) * (height - bottom) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    // Remove unresolved billows rather than inventing thousands of tiny clouds
    // at orbital distances. The global weather mask remains unchanged.
    float detail = 1 - smoothstep(3000, 35000, footprint);
    shape = lerp(0.5, shape, detail);
    float amount = saturate((shape - 0.60 + weather.x * 0.22) * 5);
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1 && detailFootprint < cloudShape.y * (0.5 * 0.67 / 16)) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.13, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.055, float3(0.83, 0.37, 0.17));
        // The zero-mean bands affect the partially occupied boundary. The
        // amount*(1-amount) envelope preserves clear air and opaque cores.
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * (0.62 * edge + 0.57 * curl + 0.43 * wisps));
    }
    return amount * profile;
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

float3 cloudSun(float3 position, float height, float footprint) {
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
            optical += cloudSample(position + sunlight.xyz * t, h, filter, filter) * step * extinction;
            if (optical >= 8) break;
        }
    }
    // Three octaves of progressively weaker extinction stand in for light that
    // has scattered several times inside the cloud. A single exp() left thick
    // cores with only the ambient term, which read as grey cotton instead of
    // the luminous interiors the reference captures show.
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}

struct CloudRay { float3 ray; float opaqueDistance; float4 intervals; float referenceDistance; };
CloudRay makeCloudRay(float2 uv) {
    CloudRay camera;
    camera.intervals = 0; camera.referenceDistance = 0;
    int2 pixel = min(int2(uv * renderParams.xy), int2(renderParams.xy) - 1);
    float depth = gDepth.Load(int3(pixel, 0));
    float3 view = cameraRay(uv);
    float viewLength = length(view);
    float3 ray = view / viewLength;
    float opaqueDistance = depth > 0 ? (projection.z / depth) * viewLength : projection.w;
    camera.ray = ray; camera.opaqueDistance = opaqueDistance;
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return camera;
    float limit = opaqueDistance;
    // Only limit cloud integration at the planet: this never draws ground or
    // writes scene depth, which remains entirely supplied by actual meshes.
    float2 ground;
    if (dfRaySphere(planetEye(), ray, float2(atmosphere.x + terrainParams.z, 0), ground) && ground.x > 0)
        limit = min(limit, ground.x);
    camera.intervals = cloudIntervals(planetEye(), ray, limit);
    camera.referenceDistance = 0.5 * (camera.intervals.x + camera.intervals.y);
    return camera;
}
struct CloudOutput { float4 light : SV_Target0; float4 distances : SV_Target1; };
CloudOutput traceCloud(CloudRay camera, int2 pixel) {
    CloudOutput result;
    result.light = float4(0, 0, 0, 1);
    result.distances = float4(camera.referenceDistance, camera.opaqueDistance, 0, 0);
    float4 intervals = camera.intervals;
    if (intervals.y <= intervals.x) return result;
    result.distances.z = 1;
    float3 ray = camera.ray;
    uint hash = uint(pixel.x) * 1597334677u ^ uint(pixel.y) * 3812015801u ^ uint(taaFilter.w) * 747796405u;
    hash = (hash ^ (hash >> 16)) * 2246822519u;
    float sampleOffset = 0.5 + (float(hash & 65535u) / 65535 - 0.5) * cloudTemporalFilter.y;
    float transmittance = 1, weightedDistance = 0, weight = 0;
    float3 radiance = 0;
    float mu = dot(ray, sunlight.xyz);
    float phase = 0.8 * cloudPhase(mu, 0.65) + 0.2 * cloudPhase(mu, -0.2);
    float pixelAngle = 2 / max(1, cloudRender.w * projection.y);
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[segment * 2], end = intervals[segment * 2 + 1];
        if (end <= start || transmittance < 0.005) continue;
        int steps = int(cloudRender.y);
        float span = end - start;
        float curve = 1 - smoothstep(30000, 150000, start);
        DF3 anchor = df3Add(planetEye(), df3Scale(ray, start));
        float altitude = dfAltitude(anchor, float2(atmosphere.x, 0));
        float delta = altitude * (2 * atmosphere.x + altitude);
        float radial = dot(anchor.hi, ray) + dot(anchor.lo, ray);
        float sunRadial = dot(anchor.hi, sunlight.xyz) + dot(anchor.lo, sunlight.xyz);
        // Sun colour and sky ambient come from the same atmosphere model the
        // surface uses: the beam is tinted by the air it crossed before reaching
        // the cloud, and the sky term is the fraction of it scattered into the
        // column above. Both only vary slowly across a single ray, so they are
        // evaluated once per segment instead of once per sample.
        float topDelta = (atmosphere.y - atmosphere.x) * (atmosphere.y + atmosphere.x);
        float sunLength = dot(sunlight.xyz, sunlight.xyz);
        float3 sunTint = pow(exp(-extinction(sunlightDepth(delta, sunRadial, sunLength, topDelta))), 0.45);
        float2 column = density(delta) * atmosphere.zw;
        float3 skyT = exp(-extinction(column));
        float3 skyAmbient = 1 - skyT;
        // Multiple scattering dominates inside the cloud, so the ambient term
        // is pulled toward neutral: straight skylight keeps the dusty red of a
        // thick Martian atmosphere and turns cloud interiors into brown smudge.
        float skyLum = dot(skyAmbient, float3(0.2126, 0.7152, 0.0722));
        float3 ambient = lerp(skyAmbient, skyLum * float3(0.85, 0.93, 1.06), 0.55) * 2.4;
        float raySquared = dot(ray, ray);
        [loop] for (int i = 0; i < steps; ++i) {
            float a = float(i) / steps, b = float(i + 1) / steps;
            float s0 = lerp(a, a * a, curve), s1 = lerp(b, b * b, curve);
            float step = span * (s1 - s0);
            float middle = start + span * (0.5 * (s0 + s1));
            // Keep the near strata close to their midpoints so newly resolved
            // curls do not crawl with the frame jitter. Distant strata still
            // use the full offset to hide long-step integration bands.
            float offset = lerp(0.5, sampleOffset, lerp(0.20, 1, smoothstep(6000, 75000, middle)));
            float t = span * lerp(s0, s1, offset), distance = start + t;
            result.distances.w += 1;
            float localDelta = delta + t * (2 * radial + t * raySquared);
            float height = localDelta / (sqrt(max(0, atmosphere.x * atmosphere.x + localDelta)) + atmosphere.x);
            float3 position = anchor.hi + (anchor.lo + ray * t);
            float footprint = max(distance * pixelAngle, step * 0.5);
            float detailFootprint = max(footprint, step * 0.85);
            float sampleDensity = cloudSample(position, height, footprint, detailFootprint);
            if (sampleDensity <= 0.0001) continue;
            float alpha = 1 - exp(-sampleDensity * cloudLayer.w * step);
            float3 sun = cloudSun(position, height, footprint);
            float h = saturate((height - (cloudLayer.x - atmosphere.x)) / (cloudLayer.y - cloudLayer.x));
            float day = smoothstep(-0.12, 0.08, dot(normalize(position), sunlight.xyz));
            float3 sunRadiance = sunTint * (sun.x * 0.72 + sun.y * 0.44 + sun.z * 0.22);
            float powder = 1 - exp(-sampleDensity * 2.0);
            // Light entering from the top decays as it penetrates the layer.
            // Without this term the whole deck is lit uniformly and every puff
            // reads as a flat paper cut-out, which is the main reason the field
            // never looked like cumulus no matter how the phase was tuned.
            float shade = exp(-(1 - h) * cloudLayer.w * (cloudLayer.y - cloudLayer.x) * 0.38);
            float3 light = (ambient * (0.35 + 0.65 * h) +
                            20 * phase * sunRadiance * (0.30 + 0.70 * powder)) * day * shade + 0.002;
            float w = transmittance * alpha;
            radiance += w * light;
            weightedDistance += w * distance;
            weight += w;
            transmittance *= 1 - alpha;
            if (transmittance < 0.005) break;
        }
    }
    if (weight > 0.00001) {
        float meanDistance = weightedDistance / weight;
        float3 airTransmittance;
        float3 air = scatter(planetEye(), ray, meanDistance, airTransmittance);
        // Approximate the atmospheric segment in front of the cloud layer.
        // Premultiplied radiance + remaining transmittance compose into HDR.
        result.light = float4(radiance * airTransmittance + air * (1 - transmittance), transmittance);
        result.distances.x = meanDistance;
    }
    return result;
}

CloudOutput cloudPS(Sky input) {
    int2 pixel = int2(input.clip.xy);
    CloudRay camera = makeCloudRay(input.clip.xy / cloudRender.zw);
    uint phase = uint(taaFilter.w);
    // Rotate the phase between cycles so a pixel is not permanently paired
    // with one subset of the Halton jitter sequence (especially its base-2 X).
    uint checkerPhase = phase + (phase >> 1u), quarterPhase = phase + (phase >> 2u);
    bool active = cloudTemporal.w < 0.5 || (cloudTemporal.w < 1.5
        ? ((uint(pixel.x + pixel.y) + checkerPhase) & 1u) == 0
        : ((uint(pixel.x) & 1u) | ((uint(pixel.y) & 1u) << 1u)) == (quarterPhase & 3u));
    if (cloudTemporal.x > 0.5 && cloudTemporal.y > 0.5 && !active && camera.intervals.y > camera.intervals.x) {
        CloudOutput skipped;
        skipped.light = float4(0, 0, 0, -1); // Never composed directly; temporal resolve fills this pixel.
        skipped.distances = float4(camera.referenceDistance, camera.opaqueDistance, -1, 0);
        return skipped;
    }
    return traceCloud(camera, pixel);
}

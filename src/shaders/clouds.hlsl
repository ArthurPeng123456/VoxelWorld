struct CloudRay {
    float3 ray;
    float opaqueDistance;
    float4 intervals;
    float referenceDistance;
    float2 stormSpan,backStormSpan;
    uint storm,backStorm;
};
CloudRay makeCloudRay(float2 uv) {
    CloudRay camera;
    camera.intervals=0; camera.referenceDistance=0; camera.stormSpan=0; camera.storm=0;
    camera.backStormSpan=0; camera.backStorm=0;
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
    [unroll] for (uint i=0;i<3;++i) {
        [branch] if (stormState[i].x>0) {
            const float2 span=stormRaySpan(stormFrame(i),ray,limit);
            if (span.y<=span.x) continue;
            if (camera.stormSpan.y<=camera.stormSpan.x || span.x<camera.stormSpan.x) {
                camera.backStormSpan=camera.stormSpan;
                camera.backStorm=camera.storm;
                camera.stormSpan=span;
                camera.storm=i;
            } else if (camera.backStormSpan.y<=camera.backStormSpan.x || span.x<camera.backStormSpan.x) {
                camera.backStormSpan=span;
                camera.backStorm=i;
            }
        }
    }
    return camera;
}
struct CloudOutput { float4 light : SV_Target0; float4 distances : SV_Target1; };
CloudOutput traceCloudDeck(CloudRay camera, int2 pixel) {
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
    const float travel=length(eyeDeltaHi.xyz+eyeDeltaLo.xyz);
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[segment * 2], end = intervals[segment * 2 + 1];
        if (end <= start || transmittance < 0.005) continue;
        int steps = int(cloudRender.y);
        float span = end - start;
        float curve = 1 - smoothstep(30000, 150000, start);
        const float localStrata=localCloudWeight(start)*saturate(span/5500);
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
            float s0=lerp(a,a*a,curve), s1=lerp(b,b*b,curve);
            s0=lerp(s0,s0*(.68+.32*a),localStrata);
            s1=lerp(s1,s1*(.68+.32*b),localStrata);
            float step = span * (s1 - s0);
            float middle = start + span * (0.5 * (s0 + s1));
            // Keep the near strata close to their midpoints so newly resolved
            // curls do not crawl with the frame jitter. Distant strata still
            // use the full offset to hide long-step integration bands.
            const float localWeight=localCloudWeight(middle);
            const float stable=1-cloudFastMotion(middle,travel);
            float offset=lerp(.5,sampleOffset,stable*lerp(.20,1,smoothstep(6000,75000,middle)));
            float t = span * lerp(s0, s1, offset), distance = start + t;
            result.distances.w += 1;
            float localDelta = delta + t * (2 * radial + t * raySquared);
            float height = localDelta / (sqrt(max(0, atmosphere.x * atmosphere.x + localDelta)) + atmosphere.x);
            float3 position = anchor.hi + (anchor.lo + ray * t);
            float footprint = max(distance * pixelAngle, step * 0.5);
            float detailFootprint = max(footprint, step * 0.85);
            float sampleDensity=cloudSample(position,height,footprint,detailFootprint,localWeight);
            const float refinement=localWeight*(1-smoothstep(7000,8900,distance))*smoothstep(60,125,step)*
                                   smoothstep(.012,.052,sampleDensity)*(1-smoothstep(.39,.56,sampleDensity));
            [branch] if (refinement>.001) {
                // Split a partially filled near interval across its two halves.
                // Light is evaluated once, from the integrated density.
                const float shift=step*.24;
                const float radialSlope=dot(normalize(position),ray);
                const float filter=max(distance*pixelAngle,detailFootprint*.57);
                const float left=cloudSample(position-ray*shift,height-radialSlope*shift,footprint,filter,localWeight);
                const float right=cloudSample(position+ray*shift,height+radialSlope*shift,footprint,filter,localWeight);
                sampleDensity=lerp(sampleDensity,.5*(left+right),refinement);
                result.distances.w+=2;
            }
            if (sampleDensity <= 0.0001) continue;
            float alpha = 1 - exp(-sampleDensity * cloudLayer.w * step);
            float3 sun=cloudSun(position,height,footprint,localWeight);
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

CloudOutput traceCloud(CloudRay camera,int2 pixel) {
    CloudOutput result=traceCloudDeck(camera,pixel);
    // Integrate at most two local cells, then composite against the deck.
    // Retaining the second span avoids replacing a visible bank with clear
    // air when a foreground lobe slides past it.
    [loop] for (uint layer=0;layer<2;++layer) {
        const float2 span=layer==0?camera.backStormSpan:camera.stormSpan;
        if (span.y<=span.x) continue;
        const uint slot=layer==0?camera.backStorm:camera.storm;
        const StormLighting storm=traceStorm(camera.ray,span,slot,.5);
        result.distances.w+=storm.steps;
        if (storm.distance>0) {
            const bool inFront=result.light.a>=.99998 || storm.distance<result.distances.x;
            const float cloudWeight=(1-result.light.a)*(inFront?storm.light.a:1);
            const float stormWeight=(1-storm.light.a)*(inFront?1:result.light.a);
            result.distances.x=(result.distances.x*cloudWeight+storm.distance*stormWeight)/max(1e-5,cloudWeight+stormWeight);
            result.distances.z=1;
            result.light=float4(inFront?storm.light.rgb+storm.light.a*result.light.rgb:
                                        result.light.rgb+result.light.a*storm.light.rgb,result.light.a*storm.light.a);
        }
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
    if (!active && cloudTemporal.w<1.5) {
        // Fill the missing checker phase near visible cloud surfaces. Over
        // the transition band, a stable spatial mask spreads the extra rays.
        const float travel=length(eyeDeltaHi.xyz+eyeDeltaLo.xyz);
        const float extra=max(1-smoothstep(32000,56000,camera.intervals.x),cloudFastMotion(camera.intervals.x,travel));
        const uint index=uint(pixel.x)*1597334677u^uint(pixel.y)*3812015801u;
        const uint random=(index^(index>>16))*2246822519u;
        active=extra>=1 || float(random&65535u)/65535<extra;
    }
    if (cloudTemporal.x>.5 && cloudTemporal.y>.5 && !active && camera.intervals.y>camera.intervals.x &&
        camera.stormSpan.y<=camera.stormSpan.x) {
        CloudOutput skipped;
        skipped.light = float4(0, 0, 0, -1); // Never composed directly; temporal resolve fills this pixel.
        skipped.distances = float4(camera.referenceDistance, camera.opaqueDistance, -1, 0);
        return skipped;
    }
    return traceCloud(camera, pixel);
}

struct StormFrame { float3 base, up, east, north; float radius, rise, phase, strength; };
Texture3D<float> stormOpticalDepth : register(t33);
RWTexture3D<float> stormOpticalOutput : register(u3);
static const uint3 stormLightGrid=uint3(48,32,32);
static const uint stormLightSlots=3;
StormFrame stormFrame(uint index) {
    StormFrame cell;
    cell.base=stormCenter[index].xyz;
    cell.up=stormAxis[index].xyz;
    const float3 wind=float3(.62,.31,.72);
    cell.east=normalize(wind-cell.up*dot(cell.up,wind)+cross(cell.up,float3(0,0,.08)));
    cell.north=cross(cell.up,cell.east);
    cell.radius=stormCenter[index].w;
    cell.rise=stormAxis[index].w;
    cell.phase=stormState[index].y;
    cell.strength=stormState[index].x;
    return cell;
}

float3 stormVector(float3 direction,StormFrame cell) {
    return float3(dot(direction,cell.east),dot(direction,cell.north),dot(direction,cell.up));
}

float3 stormLocal(float3 relative,StormFrame cell) {
    return stormVector(relative-cell.base,cell);
}

float2 stormRaySpan(StormFrame cell,float3 ray,float limit) {
    const float3 eye=stormLocal(0,cell);
    const float3 sizes=float3(cell.radius*3.32,cell.radius*1.74,cell.rise*.62);
    const float3 p=(eye-float3(cell.radius*.71,0,cell.rise*.50))/sizes;
    const float3 d=stormVector(ray,cell)/sizes;
    const float a=dot(d,d), b=dot(p,d), c=dot(p,p)-1;
    const float discriminant=b*b-a*c;
    if (discriminant<=0) return 0;
    const float root=sqrt(discriminant);
    return float2(max(0,(-b-root)/a),min(limit,(-b+root)/a));
}

float stormDensity(float3 p,StormFrame cell,float footprint) {
    const float h=p.z/cell.rise;
    [branch] if (h<=0 || h>=1.02) return 0;
    const float2 horizontal=p.xy/cell.radius;
    const float2 lean=float2(.42*h+.20*h*h,.13*h);
    const float3 shape=float3(horizontal-lean,h);
    const float lower=1-length((shape-float3(-.13,.03,.21))/float3(1.06,.90,.27));
    const float column=1-length((shape-float3(.04,-.10,.54))/float3(.84,.76,.45));
    const float shoulder=1-length((shape-float3(-.58,.21,.36))/float3(.55,.57,.34));
    const float upper=1-length((shape-float3(.39,.17,.73))/float3(.60,.60,.28));
    const float tower=max(max(lower,column),max(shoulder,upper));
    const float3 cap=float3((horizontal.x-1.06)/2.24,(horizontal.y-.12)/1.04,(h-.873)/.128);
    const float anvil=1-length(cap);
    const float envelope=max(tower,anvil);
    [branch] if (envelope<-.22) return 0;
    const float3 seed=float3(cell.phase,.37+cell.phase*.61,.79-cell.phase*.43);
    const float period=cell.radius*2.8;
    const float coarse=cloudNoise.SampleLevel(cloudSampler,p/period+seed,cloudLod(footprint,period)).g;
    const float pockets=cloudNoise.SampleLevel(cloudSampler,p.zxy/(period*.43)+seed.zxy,cloudLod(footprint,period*.43)).g;
    const float edge=cloudDetailBand(p.yzx,footprint,period*.28,seed.yzx);
    const float variation=(coarse-.49)*1.17+(pockets-.50)*.44+edge*.40;
    const float towerProfile=smoothstep(.012,.11,h)*(1-smoothstep(.92,1.01,h));
    const float density=smoothstep(.025,.40,tower+variation)*towerProfile*(.58+.42*smoothstep(.18,.69,pockets));
    const float ice=smoothstep(.09,.61,anvil+variation*.69)*smoothstep(.70,.85,h);
    return max(density,ice*.56);
}

float3 stormLightOrigin(StormFrame cell) { return float3(-1.8*cell.radius,-1.4*cell.radius,0); }
float3 stormLightExtent(StormFrame cell) { return float3(5.45*cell.radius,2.95*cell.radius,1.02*cell.rise); }

// Reuse long sun probes across all view rays. Their wider footprints already
// filter out fine billows. Store the integral before extinction and visibility
// so changing a camera, fade, or density slider leaves the cached field valid.
[numthreads(8,4,4)]
void stormOpticalCS(uint3 texel : SV_DispatchThreadID) {
    const uint slot=cascadeIndex;
    const StormFrame cell=stormFrame(slot);
    const float3 local=stormLightOrigin(cell)+(float3(texel)+.5)*(stormLightExtent(cell)/stormLightGrid);
    const float3 sun=stormVector(sunlight.xyz,cell);
    const float broad=1460*stormDensity(local+sun*1480,cell,518)+2680*stormDensity(local+sun*3600,cell,1260);
    stormOpticalOutput[texel+uint3(0,0,slot*stormLightGrid.z)]=broad;
}

float stormFarOptical(float3 local,StormFrame cell,uint slot) {
    const float3 uv=saturate((local-stormLightOrigin(cell))/stormLightExtent(cell));
    const float z=clamp(uv.z*stormLightGrid.z,.5,stormLightGrid.z-.5);
    return stormOpticalDepth.SampleLevel(historySampler,float3(uv.xy,(slot*stormLightGrid.z+z)/(stormLightSlots*stormLightGrid.z)),0);
}

struct StormLighting { float4 light; float distance, steps; };
StormLighting traceStorm(float3 ray,float2 interval,uint index,float jitter) {
    const StormFrame cell=stormFrame(index);
    StormLighting result;
    result.light=float4(0,0,0,1); result.distance=0; result.steps=0;
    const float span=interval.y-interval.x;
    const int budget=clamp(int(cloudRender.y*.80),26,76);
    // A short chord grazing the cloud does not need the whole ray budget.
    const float targetStep=lerp(125,320,smoothstep(3000,34000,interval.x));
    const int steps=clamp(int(ceil(span/targetStep)),8,budget);
    const float step=span/steps;
    const float3 start=stormLocal(ray*interval.x,cell);
    const float3 stride=stormVector(ray,cell)*step;
    const float3 sun=stormVector(sunlight.xyz,cell);
    const float day=smoothstep(-.09,.13,sun.z);
    const float phase=.90*cloudPhase(dot(ray,sunlight.xyz),.58)+.10*cloudPhase(dot(ray,sunlight.xyz),-.18);
    const float extinction=cloudLayer.w*1.48;
    const float pixelAngle=2/max(1,cloudRender.w*projection.y);
    const float3 sunlightTint=lerp(float3(1,.80,.61),float3(1,.98,.94),saturate(2.5*sun.z));
    float3 radiance=0;
    float transmittance=1, distanceSum=0;
    [loop] for (int i=0;i<steps;++i) {
        const float distance=interval.x+(i+jitter)*step;
        const float3 location=start+(i+jitter)*stride;
        const float footprint=max(distance*pixelAngle,step*.57);
        const float cloud=stormDensity(location,cell,footprint)*cell.strength;
        result.steps+=1;
        if (cloud<.0005) continue;
        const float h=saturate(location.z/cell.rise);
        float direct=1;
        [branch] if (day>.001 && cloudShape.w>0) {
            const float nearProbe=580*stormDensity(location+sun*400,cell,max(footprint,140));
            const float optical=(nearProbe+stormFarOptical(location,cell,index))*extinction*cloudShape.w*cell.strength;
            direct=.74*exp(-optical)+.26*exp(-optical*.32);
        }
        const float lift=smoothstep(.05,.84,h);
        const float3 ambient=lerp(float3(.10,.14,.19),float3(.33,.40,.47),lift);
        const float powder=.55+.45*(1-exp(-cloud*3));
        const float3 light=day*(ambient+sunlightTint*direct*phase*(6+7*lift)*powder)+.002;
        const float alpha=1-exp(-cloud*extinction*step);
        const float weight=transmittance*alpha;
        radiance+=weight*light;
        distanceSum+=weight*distance;
        transmittance*=1-alpha;
        if (transmittance<.006) break;
    }
    if (transmittance<.99998) {
        result.distance=distanceSum/(1-transmittance);
        float3 airT;
        const float3 air=scatter(planetEye(),ray,result.distance,airT);
        result.light=float4(radiance*airT+air*(1-transmittance),transmittance);
    }
    return result;
}

float stormGroundShadow(float3 relative) {
    float optical=0;
    [unroll] for (uint i=0;i<3;++i) {
        [branch] if (stormState[i].x>0) {
            const StormFrame cell=stormFrame(i);
            const float sunHeight=dot(cell.up,sunlight.xyz);
            const float altitude=dot(relative-cell.base,cell.up);
            const float t=max(0,(.54*cell.rise-altitude)/max(.13,sunHeight));
            const float3 probe=stormLocal(relative+sunlight.xyz*t,cell);
            const float factor=1-smoothstep(.20,1.62,length(probe.xy/cell.radius-float2(.37,0)));
            optical+=cell.strength*factor*smoothstep(.035,.17,sunHeight)*smoothstep(0,1100,.90*cell.rise-altitude);
        }
    }
    return .29+.71*exp(-2.6*optical);
}

struct StormFrame { float3 base, up, east, north; float radius, rise, phase, strength; uint form; };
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
    cell.form=uint(stormState[index].z);
    return cell;
}

float3 stormVector(float3 direction,StormFrame cell) {
    return float3(dot(direction,cell.east),dot(direction,cell.north),dot(direction,cell.up));
}

float3 stormLocal(float3 relative,StormFrame cell) {
    return stormVector(relative-cell.base,cell);
}

float3 stormLightOrigin(StormFrame cell) {
    if (cell.form==2) return float3(-1.65*cell.radius,-2.50*cell.radius,0);
    if (cell.form==3) return float3(-2.38*cell.radius,-1.62*cell.radius,0);
    return float3(-1.8*cell.radius,-1.4*cell.radius,0);
}

float3 stormLightExtent(StormFrame cell) {
    if (cell.form==1) return float3(4.04*cell.radius,3.22*cell.radius,1.02*cell.rise);
    if (cell.form==2) return float3(4.08*cell.radius,5.22*cell.radius,1.02*cell.rise);
    if (cell.form==3) return float3(5.68*cell.radius,3.26*cell.radius,1.02*cell.rise);
    return float3(5.45*cell.radius,2.95*cell.radius,1.02*cell.rise);
}

float2 stormRaySpan(StormFrame cell,float3 ray,float limit) {
    const float3 eye=stormLocal(0,cell);
    if (cell.form!=0) {
        const float3 direction=stormVector(ray,cell);
        const float3 inverse=lerp(-1,1,step(0,direction))/max(abs(direction),1e-6);
        const float3 origin=stormLightOrigin(cell);
        const float3 a=(origin-eye)*inverse,b=(origin+stormLightExtent(cell)-eye)*inverse;
        const float3 lo=min(a,b),hi=max(a,b);
        return float2(max(0,max(lo.x,max(lo.y,lo.z))),min(limit,min(hi.x,min(hi.y,hi.z))));
    }
    const float3 sizes=float3(cell.radius*3.32,cell.radius*1.74,cell.rise*.62);
    const float3 p=(eye-float3(cell.radius*.71,0,cell.rise*.50))/sizes;
    const float3 d=stormVector(ray,cell)/sizes;
    const float a=dot(d,d), b=dot(p,d), c=dot(p,p)-1;
    const float discriminant=b*b-a*c;
    if (discriminant<=0) return 0;
    const float root=sqrt(discriminant);
    return float2(max(0,(-b-root)/a),min(limit,(-b+root)/a));
}

float stormLobe(float3 p,float3 center,float3 radii) {
    return 1-length((p-center)/radii);
}

float2 stormProfile(float3 p,float2 horizontal,StormFrame cell) {
    const float h=p.z;
    [branch] if (cell.form==1) {
        // A shared base feeds two updrafts with a visible gap beneath the crowns.
        const float shift=.23*(cell.phase-.5);
        const float base=stormLobe(p,float3(-.14,.04,.19),float3(1.10,.94,.25));
        const float left=stormLobe(p,float3(-.23,-.47,.64+shift),float3(.64,.40,.40));
        const float right=stormLobe(p,float3(.37,.62,.54-shift),float3(.69,.45,.38));
        const float shelf=stormLobe(float3(horizontal,h),float3(.73,-.37,.87+shift*.54),float3(1.20,.57,.139));
        return float2(max(base,max(left,right)),shelf);
    }
    [branch] if (cell.form==2) {
        // A curved storm front has three scallops and a wind-sheared upper shelf.
        const float front=p.x-.19*p.y*p.y;
        const float3 q=float3(front,p.y,h);
        const float bank=stormLobe(q,float3(-.30,.06,.27),float3(.79,1.79,.33));
        const float left=stormLobe(q,float3(-.30,-1.02,.54),float3(.70,.72,.39));
        const float core=stormLobe(q,float3(.09,.16,.69),float3(.76,.63,.31));
        const float right=stormLobe(q,float3(-.08,1.25,.58-.17*cell.phase),float3(.61,.74,.35));
        const float shelf=stormLobe(float3(horizontal,h),float3(.83,.21,.79),float3(1.17,1.30,.16));
        return float2(max(max(bank,left),max(core,right)),shelf);
    }
    [branch] if (cell.form==3) {
        // A shallow field of detached domes and low intermediate mounds.
        const float3 q=float3(horizontal,h);
        const float core=stormLobe(q,float3(.04,.05,.49),float3(.81,.72,.48));
        const float left=stormLobe(q,float3(-1.18,-.44,.36),float3(.69,.62,.36));
        const float right=stormLobe(q,float3(1.43,-.25,.44-.21*cell.phase),float3(.82,.56,.41));
        const float tail=stormLobe(q,float3(.76,.76,.25),float3(.83,.53,.28));
        return float2(max(max(core,left),max(right,tail)),-1);
    }
    const float lower=stormLobe(p,float3(-.13,.03,.21),float3(1.06,.90,.27));
    const float column=stormLobe(p,float3(.04,-.10,.54),float3(.84,.76,.45));
    const float shoulder=stormLobe(p,float3(-.58,.21,.36),float3(.55,.57,.34));
    const float upper=stormLobe(p,float3(.39,.17,.73),float3(.60,.60,.28));
    const float anvil=stormLobe(float3(horizontal,h),float3(1.06,.12,.873),float3(2.24,1.04,.128));
    return float2(max(max(lower,column),max(shoulder,upper)),anvil);
}

float stormDensity(float3 p,StormFrame cell,float footprint) {
    const float h=p.z/cell.rise;
    [branch] if (h<=0 || h>=1.02) return 0;
    const float2 horizontal=p.xy/cell.radius;
    const float2 lean=float2(.42*h+.20*h*h,.13*h);
    const float3 shape=float3(horizontal-lean,h);
    const float2 profile=stormProfile(shape,horizontal,cell);
    const float tower=profile.x,anvil=profile.y;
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
    const float targetStep=lerp(96,320,smoothstep(2400,34000,interval.x));
    const int steps=clamp(int(ceil(span/targetStep)),8,budget);
    const float3 start=stormLocal(ray*interval.x,cell);
    const float3 localRay=stormVector(ray,cell);
    const float nearBias=1-smoothstep(2600,15000,interval.x);
    const float3 sun=stormVector(sunlight.xyz,cell);
    const float day=smoothstep(-.09,.13,sun.z);
    const float phase=.90*cloudPhase(dot(ray,sunlight.xyz),.58)+.10*cloudPhase(dot(ray,sunlight.xyz),-.18);
    const float extinction=cloudLayer.w*1.48;
    const float pixelAngle=2/max(1,cloudRender.w*projection.y);
    const float3 sunlightTint=lerp(float3(1,.80,.61),float3(1,.98,.94),saturate(2.5*sun.z));
    float3 radiance=0;
    float transmittance=1, distanceSum=0;
    [loop] for (int i=0;i<steps;++i) {
        const float a=float(i)/steps,b=float(i+1)/steps;
        const float t0=span*lerp(a,a*(.45+.55*a),nearBias),t1=span*lerp(b,b*(.45+.55*b),nearBias);
        const float step=t1-t0,t=lerp(t0,t1,jitter);
        const float distance=interval.x+t;
        const float3 location=start+localRay*t;
        const float angularFootprint=distance*pixelAngle;
        const float footprint=max(angularFootprint,step*.65);
        float density=stormDensity(location,cell,footprint);
        result.steps+=1;
        const float refine=(1-smoothstep(3800,10000,distance))*smoothstep(42,104,step)*
                           smoothstep(.004,.044,density)*(1-smoothstep(.42,.71,density));
        [branch] if (refine>.001) {
            const float offset=step*.25;
            const float filter=max(angularFootprint,step*.37);
            const float before=stormDensity(location-localRay*offset,cell,filter);
            const float after=stormDensity(location+localRay*offset,cell,filter);
            density=lerp(density,.5*(before+after),refine);
            result.steps+=2;
        }
        const float cloud=density*cell.strength;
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
            const float2 p=probe.xy/cell.radius-float2(.37,0);
            const float2 width=cell.form==2?float2(1,1.70):cell.form==3?float2(1.56,.88):float2(1,1);
            const float factor=1-smoothstep(.20,1.62,length(p/width));
            optical+=cell.strength*factor*smoothstep(.035,.17,sunHeight)*smoothstep(0,1100,.90*cell.rise-altitude);
        }
    }
    return .29+.71*exp(-2.6*optical);
}

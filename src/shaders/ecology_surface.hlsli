float ecologyCanopy(float3 climate,float slope) {
    const float warm=climate.r*55-25;
    return smoothstep(.24,.40,climate.g)*smoothstep(-4,7,warm)*(1-smoothstep(.18,.43,slope));
}

float ecologyCoverageNoise(float3 relative,float scale,float footprint) {
    const float period=surfaceParams.z*scale;
    const float resolved=1-smoothstep(period*.21,period*.92,footprint);
    [branch] if (resolved<=0) return .5;
    return lerp(.5,surfaceNoise3(relative,scale),resolved);
}

float rockFaultNoise(float3 relative,float scale) {
    const int divisor=(int)scale;
    const int3 base=int3(floor(float3(detailCell.xyz)/scale));
    const float3 p=(float3(detailCell.xyz-base*divisor)+(materialOrigin.xyz+relative)/materialDetail.x)/scale;
    const int3 cell=base+int3(floor(p));
    float3 f=frac(p);
    f=f*f*(3-2*f);
    float result=0;
    [unroll] for(uint j=0;j<8;++j) {
        const int3 k=int3(j&1,(j>>1)&1,(j>>2)&1);
        const float3 weight=lerp(1-f,f,k);
        result+=weight.x*weight.y*weight.z*surfaceRandom(cell+k+int3(113,37,(int)terrainParams.y));
    }
    return result;
}

float2 rockBedding(float phase,int salt) {
    const int layer=(int)floor(phase);
    const float t=frac(phase);
    const float a=surfaceRandom(int3(layer,salt,(int)terrainParams.y));
    const float b=surfaceRandom(int3(layer+1,salt,(int)terrainParams.y));
    const float slope=b-a;
    return float2(a+slope*t*t*(3-2*t),slope*6*t*(1-t));
}

// Four exposed surfaces share continuous climate and topographic weights.
// Small texture heights perturb those weights without creating a hard contour.
float3 ecologyTerrainMaterial(float3 relative,float3 radial,float3 dx,float3 dy,float2 pixel,
                              float3 climate,float footprint,float stoneExposure,inout float3 normal,inout float roughness,out float canopy) {
    const float3 position=planetEyeHi.xyz+(planetEyeLo.xyz+relative);
    const float altitude=length(position)-atmosphere.x;
    const float slope=1-saturate(dot(normal,radial));
    const float warm=climate.r*55-25, wet=climate.g;
    const float province=ecologyCoverageNoise(relative,9,footprint);
    const float bench=ecologyCoverageNoise(relative,3,footprint);
    const float patch=ecologyCoverageNoise(relative,1,footprint);
    const float depth=altitude+184*(province-.5)+64*(bench-.5)+32*(patch-.5);
    const float2 strata=rockBedding(depth*.009,113);
    const float2 laminations=rockBedding(depth*.031,187);
    const float beddingDetail=1-smoothstep(3,37,footprint);
    const float bedding=lerp(.52,.20+.53*strata.x+.19*laminations.x,beddingDetail);
    const float escarpment=smoothstep(.115,.48,slope+(bench-.5)*.12+(patch-.5)*.071);
    const float mountain=smoothstep(325,2600,altitude);
    const float latitude=asin(saturate(abs(radial.z)))*.636619772;
    const float snowline=max(1180,5050-4780*pow(latitude,1.22)-300*(wet-.5));
    const float shadedFace=saturate(.5-.5*dot(normal,normalize(float3(.42,.24,.87)-radial*.38)));
    const float driftHeight=201*(bench-.5)+84*(patch-.5)+54*(shadedFace-.5);
    const float snowEntry=smoothstep(snowline-120,snowline+440,altitude+driftHeight);
    const float snow=snowEntry*(1-escarpment*(.69+.24*patch));
    const float exposed=saturate(escarpment*(.55+.43*mountain)+smoothstep(.56,.91,climate.b+.35*(bench-.5))*.34);
    const float turf=saturate(ecologyCanopy(climate,slope)*(.92+.39*(patch-.5)+.18*(province-.5)))*
                     (1-exposed*.89)*(1-snowEntry);
    const float cover=saturate((1-.75*escarpment)*smoothstep(.31,.71,climate.b+.35*(patch-.5))+.14*mountain);
    float4 weights=float4(turf,(1-turf)*(1-exposed*.78)*cover,
                          (1-turf)*(.21+.77*exposed),snow*(.7+.3*shadedFace));
    weights.xyz*=1-snow;
    weights/=max(dot(weights,1),1e-6);
    const float stoneBlend=stoneExposure*.91;
    const float stoneSnow=snow*.80;
    weights=lerp(weights,float4(0,.23*(1-stoneSnow),.77*(1-stoneSnow),stoneSnow),stoneBlend);
    canopy=turf*(1-stoneBlend);

    const float wind=.5+(meadowGust(relative,ecologyWind.x)-.5)*ecologyWind.z*(1-smoothstep(3.5,13,footprint));
    const float drift=meadowPlantDrift(relative,radial);
    const float trees=smoothstep(.50,.70,wet)*smoothstep(0,12,warm);
    const float silver=smoothstep(.15,.56,drift)*smoothstep(.32,.40,wet)*(1-smoothstep(.57,.67,wet));
    const float flowers=smoothstep(.12,.49,-drift)*smoothstep(.36,.43,wet);
    float feather=1;
    [branch] if (turf>.12 && footprint<4.4) {
        const float tufts=rockFaultNoise(relative,1);
        feather=1+(tufts-.5)*.38*(1-smoothstep(.19,4.4,footprint));
    }
    const float3 meadow=lerp(float3(.113,.213,.041),float3(.261,.345,.079),
                             saturate(.13+.33*province+.22*patch+.38*wind))*feather;
    const float3 growth=lerp(lerp(meadow,float3(.29,.268,.127),.21*silver)+flowers*float3(.019,-.023,.033),
                             float3(.091,.181,.058)*(.73+.52*bench),trees);
    const float arid=1-smoothstep(.20,.46,wet);
    const float3 rubble=lerp(lerp(float3(.174,.162,.130),float3(.307,.280,.218),patch),
                             float3(.405,.274,.142)*(.89+.25*bench),arid*(1-mountain*.72));
    const float3 basalt=lerp(float3(.078,.092,.111),float3(.223,.198,.169),smoothstep(.17,.78,province));
    float3 stone=basalt*(.61+.48*bedding+.20*patch)+float3(.074,.040,.016)*smoothstep(.48,.83,bench)*(.41+.59*bedding);
    [branch] if (weights.z>.10 && footprint<4) {
        const float joint=rockFaultNoise(relative,7);
        const float crevice=(1-smoothstep(.021,.112,abs(joint-.47)))*(1-smoothstep(.26,4,footprint));
        stone*=.87+.36*joint-.25*crevice;
    }
    const float3 ice=lerp(float3(.302,.436,.562),float3(.685,.777,.839),.36+.58*patch);
    const float3 snowTint=lerp(ice,float3(.825,.865,.882),saturate(.55+.47*shadedFace-escarpment*.46));
    const float3 palette[4]={growth,rubble,stone,snowTint};

    float3 gradient=0;
    float variance=0;
    const float detail=1-smoothstep(materialDetail.x*.095,materialDetail.x*.74,footprint);
    // The losing texture weights converge to zero when the top two swap.
    uint a=0;
    [unroll] for(uint i=1;i<4;++i) if(weights[i]>weights[a]) a=i;
    uint b=(a+1)%4;
    [unroll] for(uint j=0;j<4;++j) if(j!=a && weights[j]>weights[b]) b=j;
    float third=0;
    [unroll] for(uint k=0;k<4;++k) if(k!=a && k!=b) third=max(third,weights[k]);
    float4 refinedWeights=weights, modulation=1;
    const float4 bump=float4(.29,.76,1,.24);
    roughness=dot(weights,float4(.94,.86,.72,.87));
    [branch] if (materialMode.x>=.5 && detail>.012) {
        const float mipScale=exp2(materialDetail.w)/materialDetail.x;
        [unroll] for (uint choice=0;choice<2;++choice) {
            const uint layer=choice==0?a:b;
            const float resolved=saturate((weights[layer]-third)*2.7)*detail;
            [branch] if (resolved>.012) {
                // Snow reuses fine powder from the shared texture array.
                const uint textureLayer=layer==3?0:layer;
                const MaterialDetail tex=surfaceProjected(relative,normal,dx*mipScale,dy*mipScale,pixel,textureLayer);
                const float microHeight=(tex.height-.46)*resolved;
                const float4 mask=float4(layer==0,layer==1,layer==2,layer==3);
                const float refined=weights[layer]*(1+microHeight*.89*(1-weights[layer]));
                refinedWeights+=(refined-weights[layer])*mask;
                modulation+=(clamp(1+((tex.color.r-.48)*resolved+microHeight*.51)*materialDetail.z*1.22,.60,1.45)-1)*mask;
                const float normalWeight=resolved*bump[layer]*refined*materialDetail.y;
                gradient+=tex.gradient*normalWeight;
                variance+=max(0,tex.moment-dot(tex.gradient,tex.gradient))*normalWeight*normalWeight;
            }
        }
    }
    float3 color=0;
    [unroll] for(uint layer=0;layer<4;++layer) color+=palette[layer]*refinedWeights[layer]*modulation[layer];
    gradient+=radial*((.063*strata.y+.035*laminations.y)*weights.z*beddingDetail);
    normal=normalize(normal-(gradient-normal*dot(gradient,normal)));
    roughness=saturate(roughness+.37*variance*materialMode.z);
    return color/max(dot(refinedWeights,1),1e-6);
}

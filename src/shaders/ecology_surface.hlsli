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

float alpineFracture(float3 relative,int band,uint salt,out float3 gradient) {
    // Rebase before scaling to keep large seams stable at planetary coordinates.
    const int3 cell=int3(floor(float3(detailCell.xyz)/band));
    const float3 within=(float3(detailCell.xyz-cell*band)+(materialOrigin.xyz+relative)/materialDetail.x)/band;
    return terrainNoise(within+float3(cell&4095),4095,(uint)terrainParams.y+salt,gradient);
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
    const float3 prevailing=float3(.69,-.16,.68);
    const float3 tangentialWind=prevailing-radial*dot(radial,prevailing);
    const float lee=saturate(.5-.65*dot(normal,tangentialWind));
    const float driftHeight=263*(bench-.5)+94*(patch-.5)+183*(lee-.5)+88*(shadedFace-.5);
    const float snowEntry=smoothstep(snowline-150,snowline+310,altitude+driftHeight);
    // Exposed crests lose cover early. Leeward shoulders and sheltered
    // chutes retain a continuous apron below the perennial upper field.
    const float glacial=smoothstep(snowline-380,snowline+680,altitude)*smoothstep(1190,2210,altitude);
    const float windScour=smoothstep(.13,.49,slope+.21*(1-lee)+.18*(bench-.5)+.09*(patch-.5));
    const float chute=smoothstep(.29,.72,lee+.37*(patch-.5))*(1-smoothstep(.43,.65,slope));
    const float glacialSnow=saturate((1-windScour)*(.84+.17*patch)+.23*chute*(.5+.5*shadedFace));
    const float snow=snowEntry*lerp(1-escarpment*(.69+.24*patch),glacialSnow,glacial);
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
    const float3 glacialRock=lerp(float3(.043,.060,.084),float3(.152,.151,.145),smoothstep(.19,.82,province+.15*(bench-.5)));
    float3 stone=lerp(basalt,glacialRock,glacial)*(.55+.52*bedding+.24*patch)+
                 float3(.074,.040,.016)*smoothstep(.48,.83,bench)*(.41+.59*bedding)*(1-.75*glacial);
    [branch] if (weights.z>.10 && footprint<4) {
        const float joint=rockFaultNoise(relative,7);
        const float crevice=(1-smoothstep(.021,.112,abs(joint-.47)))*(1-smoothstep(.26,4,footprint));
        stone*=.87+.36*joint-.25*crevice*(1-.82*glacial);
    }
    float3 cliffNormal=0;
    [branch] if (glacial*weights.z>.035 && footprint<100) {
        float3 majorGrad,minorGrad;
        const float major=alpineFracture(relative,91,811,majorGrad);
        const float minor=alpineFracture(relative,26,1627,minorGrad);
        const float wide=1-smoothstep(21,100,footprint);
        const float narrow=1-smoothstep(6,35,footprint);
        const float slab=smoothstep(.28,.72,major+.31*(minor-.5)*narrow);
        const float seam=1-smoothstep(.022,.105,abs(major+.12*(minor-.5)*narrow-.42));
        const float exposure=glacial*smoothstep(.035,.09,glacial*weights.z)*
                             smoothstep(.12,.55,weights.z)*(.54+.46*escarpment);
        stone*=1+exposure*wide*(.50*(slab-.48)-.22*seam);
        cliffNormal=exposure*(majorGrad*(.20*wide)+minorGrad*(.16*narrow));
    }
    const float blueIce=glacial*chute*smoothstep(.13,.35,slope)*(.65+.35*bench);
    const float crust=smoothstep(snowline-190,snowline+370,altitude+driftHeight)*
                      smoothstep(.19,.46,slope)*saturate(weights.z+weights.w)*(.60+.40*shadedFace);
    const float closeFace=smoothstep(snowline-340,snowline+190,altitude)*
                          smoothstep(.13,.39,slope)*(1-smoothstep(.74,4.2,footprint));
    // Compact ice fills protected fractures and streaks. Scoured shoulders
    // still expose the darker bedrock between those deposits.
    const float iceShelter=.58*lee+.30*patch+.23*bench;
    const float iceCover=crust*smoothstep(.49-.10*closeFace,.75,iceShelter)*lerp(.69+.31*blueIce,1,closeFace);
    const float3 ice=lerp(float3(.156,.304,.391),float3(.499,.663,.716),.21+.65*patch);
    const float3 powder=lerp(float3(.705,.759,.805),float3(.887,.913,.916),.29+.58*patch);
    const float3 snowTint=lerp(powder,ice,saturate(.19+.47*blueIce+.22*escarpment));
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
    roughness=dot(weights,float4(.94,.86,.79,lerp(.89,.62,blueIce)));
    [branch] if (materialMode.x>=.5 && detail>.012) {
        const float mipScale=exp2(materialDetail.w)/materialDetail.x;
        [unroll] for (uint choice=0;choice<2;++choice) {
            const uint layer=choice==0?a:b;
            const float resolved=saturate((weights[layer]-third)*2.7)*detail*(1-.96*closeFace);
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
                const float grainWeight=normalWeight*(1-iceCover*.92)*(1-.48*glacial);
                gradient+=tex.gradient*grainWeight;
                variance+=max(0,tex.moment-dot(tex.gradient,tex.gradient))*grainWeight*grainWeight;
            }
        }
    }
    float3 color=0;
    [unroll] for(uint layer=0;layer<4;++layer) color+=palette[layer]*refinedWeights[layer]*modulation[layer];
    color/=max(dot(refinedWeights,1),1e-6);
    [branch] if (closeFace>.016) {
        // Trace thin mineral seams through the face, then break them up with
        // grain. The shared soil atlas does not supply the alpine relief here.
        float3 veinGradient,grainGradient;
        const float vein=alpineFracture(relative,4,4651,veinGradient);
        const float grain=alpineFracture(relative,1,7789,grainGradient);
        const float sediment=smoothstep(.32,.77,vein+.23*(grain-.5));
        const float inclusion=smoothstep(.67,.85,grain+.25*(vein-.5));
        const float bareFace=closeFace*weights.z*(1-iceCover);
        color=lerp(color,color*(.60+.58*sediment)+.044*inclusion*float3(.89,.94,1),bareFace);
        gradient+=bareFace*(veinGradient*.15+grainGradient*.063);
    }
    [branch] if (iceCover>.016) {
        float trappedAir=.5, crack=0, fractured=0;
        [branch] if (footprint<14) {
            float3 sheetGradient,crackGradient;
            const float sheet=alpineFracture(relative,9,2411,sheetGradient);
            const float hair=alpineFracture(relative,3,2731,crackGradient);
            const float resolved=1-smoothstep(1.2,14,footprint);
            const float fine=1-smoothstep(.32,4,footprint);
            trappedAir=lerp(.5,smoothstep(.35,.68,sheet+.22*(hair-.5)*fine),resolved);
            crack=(1-smoothstep(.012,.078,abs(sheet+.14*(hair-.5)*fine-.48)))*
                  smoothstep(.54,.72,hair)*resolved;
            fractured=saturate(.65*crack+.58*trappedAir);
            gradient+=iceCover*(sheetGradient*.154*resolved+crackGradient*(.048+.16*crack)*fine);
        }
        const float3 clearIce=float3(.031,.132,.184);
        const float3 frostedIce=float3(.320,.542,.609);
        const float3 compactIce=lerp(clearIce,frostedIce,.17+.72*trappedAir)*(1-.57*crack);
        color=lerp(color,compactIce,iceCover);
        roughness=lerp(roughness,.265+.29*fractured,iceCover);
    }
    gradient+=(1-iceCover*.78)*(cliffNormal+radial*((.063*strata.y+.035*laminations.y)*weights.z*beddingDetail));
    normal=normalize(normal-(gradient-normal*dot(gradient,normal)));
    roughness=saturate(roughness+.37*variance*materialMode.z);
    return color;
}

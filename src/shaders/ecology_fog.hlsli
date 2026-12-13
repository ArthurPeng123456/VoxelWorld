// Canyon-local meters match AlpineRegion::canyonCenter and canyonFloor.
float canyonExtinction(float3 p) {
    const float phase=alpineFog.y;
    const float center=alpineProfile.z*sin(p.y/4760+phase)+390*sin(p.y/1490-phase);
    const float floorHeight=alpineProfile.y+.012*p.y+96*sin(p.y/4100+phase);
    const float height=p.z+alpineProfile.x*dot(p.xy,p.xy)/(2*atmosphere.x)-floorHeight;
    const float banks=1-smoothstep(270,1390,abs(p.x-center));
    const float pools=smoothstep(-83,28,height)*exp2(-max(0,height)/113)*(1-smoothstep(170,460,height));
    const float time=alpineFog.z;
    const float wisps=.71+.20*sin(p.y*.0061+p.x*.008-time*.32)*sin(p.z*.017-p.y*.005+time*.14)+
                      .095*sin(p.y*.016-p.x*.011+time*.36);
    return .00094*alpineFog.x*banks*pools*wisps*(1-smoothstep(14100,20100,abs(p.y)));
}

float3 blendCanyonFog(float3 background,float3 ray,float limit) {
    const float3 origin=float3(alpineRows[0].w,alpineRows[1].w,alpineRows[2].w);
    const float3 v=float3(dot(ray,alpineRows[0].xyz),dot(ray,alpineRows[1].xyz),dot(ray,alpineRows[2].xyz));
    const float3 inverse=float3(v.x<0?-1:1,v.y<0?-1:1,v.z<0?-1:1)/max(abs(v),1e-6);
    const float3 a=(float3(-3550,-20100,alpineProfile.y-520)-origin)*inverse;
    const float3 b=(float3( 3550, 20100,alpineProfile.y+955)-origin)*inverse;
    const float3 lo=min(a,b), hi=max(a,b);
    const float start=max(0,max(lo.x,max(lo.y,lo.z)));
    const float end=min(limit,min(hi.x,min(hi.y,hi.z)));
    if (end<=start) return background;

    float density=0;
    const float span=end-start;
    [loop] for (int i=0;i<18;++i) {
        // Bias the integration toward nearby fog without a screen-space grid.
        const float u0=float(i)/18, u1=float(i+1)/18;
        const float t0=u0*(.45+.55*u0), t1=u1*(.45+.55*u1);
        const float3 p=origin+v*(start+span*(t0+t1)*.5);
        density+=canyonExtinction(p)*(t1-t0)*span;
        if (density>5.5) break;
    }
    const float3 ambient=float3(.245,.326,.435);
    const float3 solar=float3(.41,.40,.37)*pow(saturate(.5+.5*dot(ray,sunlight.xyz)),6);
    const float daylight=smoothstep(-.12,.21,dot(sunlight.xyz,alpineRows[2].xyz));
    return lerp((ambient+solar)*lerp(.17,1,daylight),background,exp(-density));
}

float3 blendAlpineVeil(float3 background,float3 ray,float limit) {
    const float3 origin=float3(alpineRows[0].w,alpineRows[1].w,alpineRows[2].w);
    const float3 v=float3(dot(ray,alpineRows[0].xyz),dot(ray,alpineRows[1].xyz),dot(ray,alpineRows[2].xyz));
    const float3 inverse=lerp(-1,1,step(0,v))/max(abs(v),1e-6);
    const float lower=alpineProfile.y+760,upper=alpineProfile.y+2090;
    const float3 a=(float3(-18800,-14500,lower)-origin)*inverse;
    const float3 b=(float3(18800,21600,upper)-origin)*inverse;
    const float3 lo=min(a,b),hi=max(a,b);
    const float start=max(0,max(lo.x,max(lo.y,lo.z)));
    const float end=min(limit,min(hi.x,min(hi.y,hi.z)));
    if (end<=start) return background;
    const float stepLength=(end-start)/8;
    const float phase=alpineFog.y,time=alpineFog.z;
    float column=0;
    [loop] for (int i=0;i<8;++i) {
        const float3 p=origin+v*(start+(i+.5)*stepLength);
        const float envelope=(1-smoothstep(9400,18700,abs(p.x)))*
                             smoothstep(-14500,-5100,p.y)*(1-smoothstep(13100,21500,p.y));
        const float h=p.z+alpineProfile.x*dot(p.xy,p.xy)/(2*atmosphere.x)-alpineProfile.y;
        const float ripple=175*sin(p.x*.00034+p.y*.00043+phase-time*.23)+
                           73*sin(p.y*.0018-p.x*.00093+phase+time*.37);
        const float shelf=1-smoothstep(65,335,abs(h-1390-ripple));
        const float wisp=.24+.76*smoothstep(-.66,.75,sin(p.x*.00052-p.y*.00027+phase-time*.16));
        column+=envelope*shelf*wisp;
    }
    const float facing=saturate(.52+.48*dot(ray,sunlight.xyz));
    const float daylight=smoothstep(-.14,.28,dot(sunlight.xyz,alpineRows[2].xyz));
    const float3 air=lerp(float3(.136,.203,.30),float3(.52,.59,.66),facing*facing*facing)*lerp(.18,1,daylight);
    return lerp(air,background,exp(-.00012*alpineFog.x*column*stepLength));
}

float3 compositeLandscapeAir(float3 base,float2 uv,float3 ray,float distance) {
    [branch] if (alpineFog.x<=0) return compositeClouds(base,uv,distance);
    // Fog is below the cloud layer. From above that layer, integrate it
    // against the opaque slope before compositing the nearer clouds.
    if (terrainParams.w>cloudLayer.x-atmosphere.x)
        return compositeClouds(blendAlpineVeil(blendCanyonFog(base,ray,distance),ray,distance),uv,distance);
    return blendCanyonFog(blendAlpineVeil(compositeClouds(base,uv,distance),ray,distance),ray,distance);
}

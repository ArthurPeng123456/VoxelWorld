// TABI (Gu, Vining, Sheffer 2026), sections 4.1--4.4.
// A workgroup owns one scale; rows are sequential, texels/charts are parallel.
groupshared uint tabiCount,tabiStart,tabiEnd,tabiHeight,tabiChanged;
groupshared uint tabiEnds[8],tabiScores[8],tabiKneeScores[8];
groupshared uint tabiChosen,tabiKneeLeft,tabiKneeRight,tabiKneeDirection;
groupshared uint tabiRowKnee,tabiRowKneeDrop,tabiRegionLeft,tabiRegionRight;
groupshared float tabiScale;
groupshared uint tabiUseHybrid,tabiFeatures;

// Conservative vertical extent of the intersection of the two proxy types.
// Include the complete texel footprint and a one-texel dilation for filtering.
float2 tabiBoundary(uint chart,uint column,float scale,uint flags) {
    uint2 size=atlasWork.Load2(A_CHART+chart*32+16);
    uint width=uint(ceil(size.x*scale))+2;
    if(flags&2)column=width-1-column; // whole-row reflection, proxies already individually oriented
    float x0=clamp((float(column)-2)/scale,0,float(size.x));
    float x1=clamp((float(column)+1)/scale,0,float(size.x));
    float lo=3.402823e38,hi=-3.402823e38;
    uint begin=min(15,uint(x0*16/max(1,size.x))),end=min(15,uint(x1*16/max(1,size.x)));
    for(uint bin0=begin;bin0<=end;++bin0) {
        float2 edge=asfloat(atlasWork.Load2(A_PROXY+chart*512+bin0*8));
        if(edge.x<=edge.y){lo=min(lo,edge.x);hi=max(hi,edge.y);}
    }
    float4 a=asfloat(atlasWork.Load4(A_OBB+chart*32));
    float4 b=asfloat(atlasWork.Load4(A_OBB+chart*32+16));
    float2 corners[4];
    corners[0]=a.xy-a.zw*b.x-b.zw*b.y;corners[1]=a.xy+a.zw*b.x-b.zw*b.y;
    corners[2]=a.xy+a.zw*b.x+b.zw*b.y;corners[3]=a.xy-a.zw*b.x+b.zw*b.y;
    float obbLo=3.402823e38,obbHi=-3.402823e38;
    [unroll] for(uint side1=0;side1<4;++side1) {
        float2 p=corners[side1],q=corners[(side1+1)%4];
        if(p.x>=x0 && p.x<=x1){obbLo=min(obbLo,p.y);obbHi=max(obbHi,p.y);}
        if(abs(q.x-p.x)>1e-7) {
            float2 t=float2(x0-p.x,x1-p.x)/(q.x-p.x);
            [unroll] for(uint endpoint=0;endpoint<2;++endpoint)if(t[endpoint]>=0 && t[endpoint]<=1) {
                float y=lerp(p.y,q.y,t[endpoint]);obbLo=min(obbLo,y);obbHi=max(obbHi,y);
            }
        }
    }
    lo=max(lo,obbLo);hi=min(hi,obbHi);
    if(lo>hi)return float2(1,-1);
    return float2(max(0,floor(lo*scale)),ceil(hi*scale)+2);
}
uint tabiGap(uint order,float scale) {
    return uint(max(0,floor(asfloat(atlasWork.Load(A_GAPS+order*16))*scale-2)));
}
void tabiFold(uint candidate,uint variant,uint n) {
    bool knee=variant>=4,compact=(variant&1)!=0,rtl=(variant&2)!=0;
    uint left=knee?tabiRegionLeft:0,right=knee?tabiRegionRight:n,cursor=0,end=tabiStart;
    for(uint order3=tabiStart;order3<tabiCount;++order3) {
        uint chart=atlasWork.Load(A_ORDER+order3*4),address=atlasPlacement(candidate,chart);
        uint2 dimensions=atlasWork.Load2(A_CHART+chart*32+16);
        uint2 size=uint2(ceil(float2(dimensions)*tabiScale))+2;
        if(cursor+size.x>right-left)break;
        uint x=rtl?right-cursor-size.x:left+cursor;
        atlasWork.Store4(address,uint4(x,0,size));
        atlasWork.Store4(address+16,uint4(atlasWork.Load(A_CHART+chart*32+24)^(rtl?2:0),asuint(tabiScale),0,1));
        cursor+=size.x-(compact?min(size.x-1,tabiGap(order3,tabiScale)):0);end=order3+1;
    }
    tabiEnd=end;
}
// Evaluate one of the paper's 4/8 row configurations. The uncommitted charts
// share temporary placement memory; the winning configuration is re-evaluated.
void tabiEvaluate(uint candidate,uint variant,uint lane,uint n) {
    if(lane==0)tabiFold(candidate,variant,n);
    DeviceMemoryBarrierWithGroupSync();
    for(uint column=lane;column<n;column+=64)
        atlasWork.Store(atlasFront(candidate,variant+1,column),atlasWork.Load(atlasFront(candidate,0,column)));
    DeviceMemoryBarrierWithGroupSync();
    for(uint batch5=0;batch5<(atlasRanges[0].w+63)/64;++batch5) {
        uint order=tabiStart+batch5*64+lane;
        if(order<tabiEnd) {
            uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
            uint4 p=atlasWork.Load4(address);uint y=0;
            for(uint column6=0;column6<p.z;++column6) {
                float2 edge=tabiBoundary(chart,column6,tabiScale,(variant&2));
                if(edge.x<=edge.y)y=max(y,uint(max(0,float(atlasWork.Load(atlasFront(candidate,0,p.x+column6)))-edge.x)));
            }
            atlasWork.Store(address+4,y);
        }
    }
    DeviceMemoryBarrierWithGroupSync();
    // Algorithm 1: monotonic atomic relaxation, never discard an interlock.
    if(variant&1) {
        [loop] for(uint iteration7=0;iteration7<atlasRanges[0].w;++iteration7) {
            if(lane==0)tabiChanged=0;
            GroupMemoryBarrierWithGroupSync();
            for(uint batch8=0;batch8<(atlasRanges[0].w+63)/64;++batch8) {
                uint order=tabiStart+batch8*64+lane;
                if(order+1<tabiEnd) {
                    uint a=atlasPlacement(candidate,atlasWork.Load(A_ORDER+order*4));
                    uint b=atlasPlacement(candidate,atlasWork.Load(A_ORDER+(order+1)*4));
                    uint unsafe=atlasWork.Load(A_GAPS+order*16+4),ya=atlasWork.Load(a+4),yb=atlasWork.Load(b+4),ignored;
                    if((unsafe&1) && ya<yb){atlasWork.InterlockedMax(a+4,yb,ignored);InterlockedOr(tabiChanged,1);}
                    if((unsafe&2) && yb<ya){atlasWork.InterlockedMax(b+4,ya,ignored);InterlockedOr(tabiChanged,1);}
                }
            }
            DeviceMemoryBarrierWithGroupSync();
            uint changed=tabiChanged;GroupMemoryBarrierWithGroupSync();
            if(changed==0)break;
        }
    }
    for(uint batch9=0;batch9<(atlasRanges[0].w+63)/64;++batch9) {
        uint order=tabiStart+batch9*64+lane;
        if(order<tabiEnd) {
            uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
            uint4 p=atlasWork.Load4(address);
            for(uint column10=0;column10<p.z;++column10) {
                float2 edge=tabiBoundary(chart,column10,tabiScale,(variant&2));uint ignored;
                if(edge.x<=edge.y)atlasWork.InterlockedMax(atlasFront(candidate,variant+1,p.x+column10),p.y+uint(edge.y),ignored);
            }
        }
    }
    DeviceMemoryBarrierWithGroupSync();
    if(lane==0){tabiScores[variant]=0;tabiKneeScores[variant]=0;tabiEnds[variant]=tabiEnd;}
    GroupMemoryBarrierWithGroupSync();
    for(uint column11=lane;column11<n;column11+=64) {
        uint value=atlasWork.Load(atlasFront(candidate,variant+1,column11));
        InterlockedMax(tabiScores[variant],value);
        if(column11>=tabiRegionLeft && column11<tabiRegionRight)InterlockedMax(tabiKneeScores[variant],value);
    }
    GroupMemoryBarrierWithGroupSync();
    if(lane==0 && tabiEnd==tabiStart){tabiScores[variant]=0xffffffffu;tabiKneeScores[variant]=0xffffffffu;}
    GroupMemoryBarrierWithGroupSync();
}
void tabiRefineKnee(uint candidate,uint lane,uint n) {
    if(lane==0) {
        tabiRegionLeft=0;tabiRegionRight=n;
        if(tabiKneeLeft<tabiKneeRight) {
            if(tabiKneeDirection==0 && tabiKneeRight<n) {
                uint height=atlasWork.Load(atlasFront(candidate,0,tabiKneeRight)),edge=tabiKneeLeft;
                for(uint x=tabiKneeLeft;x<tabiKneeRight;++x)if(atlasWork.Load(atlasFront(candidate,0,x))>=height)edge=x+1;
                tabiKneeRight=edge;tabiRegionLeft=edge;
            }else if(tabiKneeDirection==1 && tabiKneeLeft>0) {
                uint height=atlasWork.Load(atlasFront(candidate,0,tabiKneeLeft-1)),edge=tabiKneeRight;
                for(uint x=tabiKneeLeft;x<tabiKneeRight;++x)if(atlasWork.Load(atlasFront(candidate,0,x))>=height){edge=x;break;}
                tabiKneeLeft=edge;tabiRegionRight=edge;
            }else{tabiKneeLeft=tabiKneeRight=0;}
        }
    }
    GroupMemoryBarrierWithGroupSync();
}

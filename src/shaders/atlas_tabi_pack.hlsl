[numthreads(64,1,1)]
void atlasTabiPackCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint candidate=group.x,n=atlasRanges[6].z;
    if(lane==0) {
        tabiCount=atlasChartCount();tabiFeatures=0;tabiStart=0;tabiHeight=0;tabiKneeLeft=tabiKneeRight=0;
        float largest=tabiCount?float(atlasWork.Load(A_CHART+atlasWork.Load(A_ORDER)*32+20)):1;
        tabiScale=min(atlasRate(),float(max(1,n-2))/max(1,largest))*float(candidate+1)/64;
    }
    GroupMemoryBarrierWithGroupSync();
    for(uint x=lane;x<n;x+=64)atlasWork.Store(atlasFront(candidate,0,x),0);
    DeviceMemoryBarrierWithGroupSync();
    [loop] for(uint row1=0;row1<atlasRanges[0].w;++row1) {
        if(tabiStart>=tabiCount || tabiHeight>n)break;
        tabiRefineKnee(candidate,lane,n);
        if(lane==0) {
            uint chart=atlasWork.Load(A_ORDER+tabiStart*4);
            tabiUseHybrid=(tabiKneeLeft>=tabiKneeRight && atlasWork.Load(A_CHART+chart*32+20)*100<n)?1:0;
        }
        GroupMemoryBarrierWithGroupSync();
        if(tabiUseHybrid){if(lane==0)tabiFeatures|=4;tabiHybrid(candidate,lane,n);break;}
        uint variants=tabiKneeLeft<tabiKneeRight?8:4;
        [loop] for(uint variant=0;variant<variants;++variant)tabiEvaluate(candidate,variant,lane,n);
        if(lane==0) {
            uint a=tabiEnds[1]>tabiEnds[0]?1:0,b=tabiEnds[3]>tabiEnds[2]?3:2;
            uint best=tabiScores[a]<=tabiScores[b]?a:b;
            if(variants==8) {
                a=tabiEnds[5]>tabiEnds[4]?5:4;b=tabiEnds[7]>tabiEnds[6]?7:6;
                uint knee=tabiKneeScores[a]<=tabiKneeScores[b]?a:b;
                if(tabiScores[knee]<tabiScores[best])best=knee;
            }
            tabiChosen=best;if(best&1)tabiFeatures|=2;tabiRowKnee=0xffffffffu;tabiRowKneeDrop=0;
        }
        GroupMemoryBarrierWithGroupSync();
        tabiEvaluate(candidate,tabiChosen,lane,n);
        for(uint x=lane;x<n;x+=64)atlasWork.Store(atlasFront(candidate,0,x),atlasWork.Load(atlasFront(candidate,tabiChosen+1,x)));
        DeviceMemoryBarrierWithGroupSync();
        if(lane==0) {
            if(tabiChosen<4) {
                tabiKneeLeft=tabiKneeRight=0;
                for(uint order4=tabiStart;order4+1<tabiEnd;++order4) {
                    uint chart=atlasWork.Load(A_ORDER+order4*4),next=atlasWork.Load(A_ORDER+(order4+1)*4);
                    uint h=atlasWork.Load(A_CHART+chart*32+20),nh=atlasWork.Load(A_CHART+next*32+20),drop=h-nh;
                    if(drop>tabiRowKneeDrop && drop*10>=n && drop*5>=h){tabiRowKneeDrop=drop;tabiRowKnee=chart;}
                }
                if(tabiRowKnee!=0xffffffffu) {
                    tabiFeatures|=1;
                    uint4 p=atlasWork.Load4(atlasPlacement(candidate,tabiRowKnee));
                    tabiKneeLeft=p.x;tabiKneeRight=p.x+p.z;tabiKneeDirection=(tabiChosen&2)?1:0;
                }
            }
            tabiHeight=tabiScores[tabiChosen];
            if(tabiEnd<=tabiStart)tabiHeight=n+1;
            tabiStart=tabiEnd;
        }
        GroupMemoryBarrierWithGroupSync();
    }
    if(lane==0) {
        float weighted=0,total=0;
        for(uint order5=0;order5<tabiCount;++order5) {
            uint chart=atlasWork.Load(A_ORDER+order5*4),address=atlasPlacement(candidate,chart);
            uint2 areaBits=atlasWork.Load2(A_AREA+chart*8);
            float area=max(1,float(areaBits.x)+float(areaBits.y)*4294967296.0);
            weighted+=asfloat(atlasWork.Load(address+20))*area;total+=area;
        }
        float average=total>0?weighted/total:0;
        atlasWork.Store4(A_CANDIDATE+candidate*32,uint4(tabiCount>0 && tabiStart==tabiCount && tabiHeight<=n,asuint(average),tabiHeight,tabiFeatures));
    }
}

// Uniform cells are a deliberately simple reference for on-demand shading.
[numthreads(64,1,1)]
void atlasGridPackCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint count=atlasChartCount(),n=atlasRanges[6].z;
    uint columns=max(1,uint(ceil(sqrt(float(count))))),rows=max(1,(count+columns-1)/columns);
    uint2 cell=uint2(n/columns,n/rows);
    float largest=count?float(atlasWork.Load(A_CHART+atlasWork.Load(A_ORDER)*32+20)):1;
    float scale=count?min(atlasRate(),float(min(cell.x,cell.y)>2?min(cell.x,cell.y)-2:0)/max(1,largest)):0;
    uint order=atlasThread(group,lane);
    if(order<count) {
        uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(0,chart);
        uint2 dimensions=atlasWork.Load2(A_CHART+chart*32+16);
        atlasWork.Store4(address,uint4(uint2(order%columns,order/columns)*cell,uint2(ceil(float2(dimensions)*scale))+2));
        atlasWork.Store4(address+16,uint4(atlasWork.Load(A_CHART+chart*32+24),asuint(scale),0,scale>0));
    }
    if(order==0){atlasWork.Store(24,scale>0?0:ATLAS_EMPTY);atlasWork.Store(20,asuint(scale));atlasWork.Store(16,rows*cell.y);}
}

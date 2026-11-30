// FastAtlas 2025, sections 4.1--4.3. All ordering and candidate packing stays on GPU.
groupshared uint atlasSortScan[256];
[numthreads(256,1,1)]
void atlasBucketOffsetsCS(uint lane:SV_GroupIndex) {
    uint sum=0;
    for(uint k0=0;k0<33;++k0){int height=8192-int(lane*33+k0);if(height>=0)sum+=atlasWork.Load(A_BUCKET+height*4);}
    atlasSortScan[lane]=sum;GroupMemoryBarrierWithGroupSync();
    for(uint offset1=1;offset1<256;offset1*=2) {
        uint value=lane>=offset1?atlasSortScan[lane-offset1]:0;GroupMemoryBarrierWithGroupSync();
        atlasSortScan[lane]+=value;GroupMemoryBarrierWithGroupSync();
    }
    uint prefix=(lane?atlasSortScan[lane-1]:0)*4;
    for(uint k2=0;k2<33;++k2) {
        int height=8192-int(lane*33+k2);if(height<0)break;
        atlasWork.Store(A_BUCKETOFFSET+height*4,prefix);prefix+=atlasWork.Load(A_BUCKET+height*4)*4;
    }
}
[numthreads(64,1,1)]
void atlasSlotClearCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane);if(i<atlasRanges[0].w*4)atlasWork.Store(A_SLOTS+i*4,ATLAS_EMPTY);
}
[numthreads(64,1,1)]
void atlasCuckooCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint chart=atlasThread(group,lane);if(chart>=atlasChartCount())return;
    uint4 meta=atlasWork.Load4(A_CHART+chart*32+16);
    uint height=min(8192,meta.y),capacity=atlasWork.Load(A_BUCKET+height*4)*4;
    uint start=atlasWork.Load(A_BUCKETOFFSET+height*4),slot=(meta.w*4)%capacity;
    // Lower triangle IDs win a slot; eviction continues into the next slot.
    // This priority makes the final cuckoo bucket independent of scheduling.
    [allow_uav_condition] for(uint attempt3=0;attempt3<capacity*4;++attempt3) {
        uint address=A_SLOTS+(start+slot)*4,old=atlasWork.Load(address),seen;
        if(old==ATLAS_EMPTY) {
            atlasWork.InterlockedCompareExchange(address,ATLAS_EMPTY,chart,seen);if(seen==ATLAS_EMPTY)return;
            old=seen;
        }
        if(atlasWork.Load(A_CHART+old*32+28)>atlasWork.Load(A_CHART+chart*32+28)) {
            atlasWork.InterlockedCompareExchange(address,old,chart,seen);if(seen==old)chart=old;
            else continue;
        }
        slot=(slot+1)%capacity;
    }
    uint ignored;atlasWork.InterlockedAdd(8,1,ignored);
}
[numthreads(256,1,1)]
void atlasOrderCS(uint lane:SV_GroupIndex) {
    uint slots=atlasChartCount()*4,chunk=(slots+255)/256,start=lane*chunk,sum=0;
    for(uint k=0;k<chunk && start+k<slots;++k)sum+=atlasWork.Load(A_SLOTS+(start+k)*4)!=ATLAS_EMPTY;
    atlasSortScan[lane]=sum;GroupMemoryBarrierWithGroupSync();
    for(uint offset5=1;offset5<256;offset5*=2) {
        uint v=lane>=offset5?atlasSortScan[lane-offset5]:0;GroupMemoryBarrierWithGroupSync();
        atlasSortScan[lane]+=v;GroupMemoryBarrierWithGroupSync();
    }
    uint prefix=lane?atlasSortScan[lane-1]:0;
    for(uint k6=0;k6<chunk && start+k6<slots;++k6) {
        uint chart=atlasWork.Load(A_SLOTS+(start+k6)*4);
        if(chart!=ATLAS_EMPTY)atlasWork.Store(A_ORDER+(prefix++)*4,chart);
    }
}
groupshared uint fastOverflow,fastMaxRow,fastHeight,fastCount;
groupshared float fastScale;
[numthreads(64,1,1)]
void atlasFastPackCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint candidate=group.x,n=atlasRanges[6].z;
    if(lane==0){fastOverflow=0;fastMaxRow=0;fastHeight=0;fastCount=atlasChartCount();}
    GroupMemoryBarrierWithGroupSync();
    uint count=fastCount;GroupMemoryBarrierWithGroupSync();
    if(count==0){if(lane==0)atlasWork.Store4(A_CANDIDATE+candidate*32,0);return;}
    float maxDimension=count?float(atlasWork.Load(A_CHART+atlasWork.Load(A_ORDER)*32+20)):1;
    float scale=min(atlasRate(),float(max(1,n-8))/max(1,maxDimension))*float(candidate+1)/64;
    for(uint batchchartIndex07=0;batchchartIndex07<(atlasRanges[0].w+63)/64;++batchchartIndex07) {
        uint chartIndex0=batchchartIndex07*64+lane;if(chartIndex0<count){
        uint chart=atlasWork.Load(A_ORDER+chartIndex0*4),address=atlasPlacement(candidate,chart);
        uint2 size=atlasWork.Load2(A_CHART+chart*32+16);
        uint width=uint(ceil(size.x*scale))+8;
        atlasWork.Store(address,width);
    }}
    DeviceMemoryBarrierWithGroupSync();
    // Inclusive prefix sum in two fields of the candidate buffer.
    uint source=0,target=4;
    [loop] for(uint offset8=1;offset8<atlasRanges[0].w;offset8*=2) {
        for(uint batchchartIndex19=0;batchchartIndex19<(atlasRanges[0].w+63)/64;++batchchartIndex19) {
        uint chartIndex1=batchchartIndex19*64+lane;if(chartIndex1<count){
            uint chart=atlasWork.Load(A_ORDER+chartIndex1*4),address=atlasPlacement(candidate,chart);
            uint value=atlasWork.Load(address+source);
            if(chartIndex1>=offset8)value+=atlasWork.Load(atlasPlacement(candidate,atlasWork.Load(A_ORDER+(chartIndex1-offset8)*4))+source);
            atlasWork.Store(address+target,value);
        }}
        DeviceMemoryBarrierWithGroupSync();uint swap=source;source=target;target=swap;
    }
    for(uint batchchartIndex210=0;batchchartIndex210<(atlasRanges[0].w+63)/64;++batchchartIndex210) {
        uint chartIndex2=batchchartIndex210*64+lane;if(chartIndex2<count){
        uint chart=atlasWork.Load(A_ORDER+chartIndex2*4),address=atlasPlacement(candidate,chart);
        uint2 size=atlasWork.Load2(A_CHART+chart*32+16);
        uint width=uint(ceil(size.x*scale))+8,prefix=atlasWork.Load(address+source)-width;
        uint row=prefix/n,x=prefix%n;
        InterlockedMax(fastOverflow,x+width>n?x+width-n:0);InterlockedMax(fastMaxRow,row);
        atlasWork.Store2(address,uint2(x,row));
    }}
    DeviceMemoryBarrierWithGroupSync();
    if(lane==0)fastScale=scale*float(n)/float(n+fastOverflow);
    GroupMemoryBarrierWithGroupSync();
    float shrink=float(n)/float(n+fastOverflow);
    for(uint x=lane;x<n;x+=64)atlasWork.Store(atlasFront(candidate,0,x),0);
    DeviceMemoryBarrierWithGroupSync();
    for(uint batchchartIndex312=0;batchchartIndex312<(atlasRanges[0].w+63)/64;++batchchartIndex312) {
        uint chartIndex3=batchchartIndex312*64+lane;if(chartIndex3<count){
        uint chart=atlasWork.Load(A_ORDER+chartIndex3*4),address=atlasPlacement(candidate,chart);
        uint2 start=atlasWork.Load2(address),size=atlasWork.Load2(A_CHART+chart*32+16);
        uint span=uint(ceil(size.x*scale))+8;
        uint x=start.x;uint width=uint(ceil(size.x*fastScale))+2,height=uint(ceil(size.y*fastScale))+2;
        uint begin=uint(round(x*shrink)),end=uint(round((x+span)*shrink));
        uint placedX=start.y%3==0?begin:n-end;
        atlasWork.Store4(address,uint4(placedX,start.y,width,height));
        atlasWork.Store4(address+16,uint4(atlasWork.Load(A_CHART+chart*32+24),asuint(fastScale),0,1));
    }}
    DeviceMemoryBarrierWithGroupSync();
    for(uint row13=0;row13<=fastMaxRow;++row13) {
        for(uint batchchartIndex414=0;batchchartIndex414<(atlasRanges[0].w+63)/64;++batchchartIndex414) {
        uint chartIndex4=batchchartIndex414*64+lane;if(chartIndex4<count){
            uint chart=atlasWork.Load(A_ORDER+chartIndex4*4),address=atlasPlacement(candidate,chart);uint4 p=atlasWork.Load4(address);
            if(p.y!=row13)continue;
            uint y=0;for(uint x=p.x;x<min(n,p.x+p.z);++x)y=max(y,atlasWork.Load(atlasFront(candidate,0,x)));
            atlasWork.Store(address+24,y);InterlockedMax(fastHeight,y+p.w);
        }}
        DeviceMemoryBarrierWithGroupSync();
        for(uint batchchartIndex516=0;batchchartIndex516<(atlasRanges[0].w+63)/64;++batchchartIndex516) {
        uint chartIndex5=batchchartIndex516*64+lane;if(chartIndex5<count){
            uint chart=atlasWork.Load(A_ORDER+chartIndex5*4),address=atlasPlacement(candidate,chart);uint4 p=atlasWork.Load4(address);
            if(p.y!=row13)continue;
            uint bottom=atlasWork.Load(address+24)+p.w,ignored;
            for(uint x=p.x;x<min(n,p.x+p.z);++x)atlasWork.InterlockedMax(atlasFront(candidate,0,x),bottom,ignored);
        }}
        DeviceMemoryBarrierWithGroupSync();
    }
    for(uint batchchartIndex618=0;batchchartIndex618<(atlasRanges[0].w+63)/64;++batchchartIndex618) {
        uint chartIndex6=batchchartIndex618*64+lane;if(chartIndex6<count){
        uint chart=atlasWork.Load(A_ORDER+chartIndex6*4),address=atlasPlacement(candidate,chart);
        atlasWork.Store(address+4,atlasWork.Load(address+24));atlasWork.Store(address+24,0);
    }}
    if(lane==0)atlasWork.Store4(A_CANDIDATE+candidate*32,uint4(fastHeight<=n && count>0,asuint(fastScale),fastHeight,0));
}
[numthreads(64,1,1)]
void atlasChooseCS(uint lane:SV_GroupIndex) {
    if(lane)return;
    uint best=ATLAS_EMPTY,height=0;float scale=0;
    for(uint chartIndex719=0;chartIndex719<64;++chartIndex719) {
        uint4 candidate=atlasWork.Load4(A_CANDIDATE+chartIndex719*32);
        if(candidate.x && asfloat(candidate.y)>scale){scale=asfloat(candidate.y);best=chartIndex719;height=candidate.z;}
    }
    atlasWork.Store(36,best==ATLAS_EMPTY?0:atlasWork.Load(A_CANDIDATE+best*32+12));
    atlasWork.Store(24,best);atlasWork.Store(20,asuint(scale));atlasWork.Store(16,height);
    if(best==ATLAS_EMPTY && atlasChartCount()>0){uint ignored;atlasWork.InterlockedAdd(12,1,ignored);}
}

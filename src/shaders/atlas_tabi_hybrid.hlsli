// TABI 4.4: fold the small-chart tail in parallel; retain the already committed
// frontline and the scale of the larger, sequentially folded charts.
groupshared uint hybridOverflow,hybridLastRow;
groupshared float hybridScale;
void tabiHybrid(uint candidate,uint lane,uint n) {
    if(lane==0){hybridOverflow=hybridLastRow=0;}
    GroupMemoryBarrierWithGroupSync();
    for(uint batch0=0;batch0<(atlasRanges[0].w+63)/64;++batch0) {
        uint order=tabiStart+batch0*64+lane;
        if(order<tabiCount) {
            uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
            uint width=uint(ceil(atlasWork.Load(A_CHART+chart*32+16)*tabiScale))+8;
            uint gap=uint(max(0,floor(asfloat(atlasWork.Load(A_GAPS+order*16))*tabiScale-8)));
            atlasWork.Store(address+24,width-min(width-1,gap));
        }
    }
    DeviceMemoryBarrierWithGroupSync();
    uint source=24,target=28;
    [loop] for(uint offset1=1;offset1<atlasRanges[0].w;offset1*=2) {
        for(uint batch2=0;batch2<(atlasRanges[0].w+63)/64;++batch2) {
            uint order=tabiStart+batch2*64+lane;
            if(order<tabiCount) {
                uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
                uint sum=atlasWork.Load(address+source);
                if(order>=tabiStart+offset1)sum+=atlasWork.Load(atlasPlacement(candidate,atlasWork.Load(A_ORDER+(order-offset1)*4))+source);
                atlasWork.Store(address+target,sum);
            }
        }
        DeviceMemoryBarrierWithGroupSync();uint swap=source;source=target;target=swap;
    }
    for(uint batch3=0;batch3<(atlasRanges[0].w+63)/64;++batch3) {
        uint order=tabiStart+batch3*64+lane;
        if(order<tabiCount) {
            uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
            uint width=uint(ceil(atlasWork.Load(A_CHART+chart*32+16)*tabiScale))+8;
            uint gap=uint(max(0,floor(asfloat(atlasWork.Load(A_GAPS+order*16))*tabiScale-8)));
            uint prefix=atlasWork.Load(address+source)-(width-min(width-1,gap));
            uint x=prefix%n,row=prefix/n;
            atlasWork.Store2(address,uint2(x,row));
            InterlockedMax(hybridOverflow,x+width>n?x+width-n:0);InterlockedMax(hybridLastRow,row);
        }
    }
    DeviceMemoryBarrierWithGroupSync();
    if(lane==0)hybridScale=tabiScale*float(n)/float(n+hybridOverflow);
    GroupMemoryBarrierWithGroupSync();
    float shrink=float(n)/float(n+hybridOverflow);
    for(uint batch4=0;batch4<(atlasRanges[0].w+63)/64;++batch4) {
        uint order=tabiStart+batch4*64+lane;
        if(order<tabiCount) {
            uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
            uint2 start=atlasWork.Load2(address),size=atlasWork.Load2(A_CHART+chart*32+16);
            uint span=uint(ceil(size.x*tabiScale))+8;
            uint begin=uint(round(start.x*shrink)),end=uint(round((start.x+span)*shrink));
            bool rtl=start.y%3!=0;uint x=rtl?n-end:begin;
            atlasWork.Store4(address,uint4(x,0,uint2(ceil(float2(size)*hybridScale))+2));
            atlasWork.Store4(address+16,uint4(atlasWork.Load(A_CHART+chart*32+24)^(rtl?2:0),asuint(hybridScale),start.y,1));
        }
    }
    DeviceMemoryBarrierWithGroupSync();
    [loop] for(uint row5=0;row5<=hybridLastRow;++row5) {
        for(uint batch6=0;batch6<(atlasRanges[0].w+63)/64;++batch6) {
            uint order=tabiStart+batch6*64+lane;
            if(order<tabiCount) {
                uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
                uint4 p=atlasWork.Load4(address),info=atlasWork.Load4(address+16);
                if(info.z==row5) {
                    uint y=0;
                    for(uint column7=0;column7<p.z;++column7) {
                        float2 edge=tabiBoundary(chart,column7,hybridScale,row5%3!=0?2:0);
                        if(edge.x<=edge.y)y=max(y,uint(max(0,float(atlasWork.Load(atlasFront(candidate,0,p.x+column7)))-edge.x)));
                    }
                    atlasWork.Store(address+4,y);
                }
            }
        }
        DeviceMemoryBarrierWithGroupSync();
        [loop] for(uint iteration8=0;iteration8<atlasRanges[0].w;++iteration8) {
            if(lane==0)tabiChanged=0;GroupMemoryBarrierWithGroupSync();
            for(uint batch9=0;batch9<(atlasRanges[0].w+63)/64;++batch9) {
                uint order=tabiStart+batch9*64+lane;
                if(order+1<tabiCount) {
                    uint a=atlasPlacement(candidate,atlasWork.Load(A_ORDER+order*4));
                    uint b=atlasPlacement(candidate,atlasWork.Load(A_ORDER+(order+1)*4));
                    if(atlasWork.Load(a+24)==row5 && atlasWork.Load(b+24)==row5) {
                        uint unsafe=atlasWork.Load(A_GAPS+order*16+4),ya=atlasWork.Load(a+4),yb=atlasWork.Load(b+4),ignored;
                        if((unsafe&1)&&ya<yb){atlasWork.InterlockedMax(a+4,yb,ignored);InterlockedOr(tabiChanged,1);}
                        if((unsafe&2)&&yb<ya){atlasWork.InterlockedMax(b+4,ya,ignored);InterlockedOr(tabiChanged,1);}
                    }
                }
            }
            DeviceMemoryBarrierWithGroupSync();uint changed=tabiChanged;GroupMemoryBarrierWithGroupSync();
            if(changed==0)break;
        }
        for(uint batch10=0;batch10<(atlasRanges[0].w+63)/64;++batch10) {
            uint order=tabiStart+batch10*64+lane;
            if(order<tabiCount) {
                uint chart=atlasWork.Load(A_ORDER+order*4),address=atlasPlacement(candidate,chart);
                uint4 p=atlasWork.Load4(address);uint chartRow=atlasWork.Load(address+24);
                if(chartRow==row5)for(uint column11=0;column11<p.z;++column11) {
                    float2 edge=tabiBoundary(chart,column11,hybridScale,row5%3!=0?2:0);uint ignored;
                    if(edge.x<=edge.y)atlasWork.InterlockedMax(atlasFront(candidate,0,p.x+column11),p.y+uint(edge.y),ignored);
                }
            }
        }
        DeviceMemoryBarrierWithGroupSync();
    }
    if(lane==0) {
        tabiHeight=0;for(uint x=0;x<n;++x)tabiHeight=max(tabiHeight,atlasWork.Load(atlasFront(candidate,0,x)));
        tabiStart=tabiCount;
    }
    GroupMemoryBarrierWithGroupSync();
}

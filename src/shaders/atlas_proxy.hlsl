// TABI 4.1: two orthogonal sets of local AABBs and sampled oriented boxes.
[numthreads(64,1,1)]
void atlasProxyClearCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane),count=atlasChartCount();if(i>=count*128)return;
    uint chart=i/128,word=i%128;
    if(word<2)atlasWork.Store(A_AREA+chart*8+word*4,0);
    uint value=word<64?(word%2?0:asuint(3.402823e38)):
        atlasOrdered(word%4<2?3.402823e38:-3.402823e38);
    atlasWork.Store(A_PROXY+chart*512+word*4,value);
}
// FastAtlas's clamped polygon is conservative for AABBs, but not for shape
// proxies: a triangle covering the viewport may clamp to only half its area.
// TABI therefore clips every side plane before constructing its proxies.
uint atlasProxyPolygon(AtlasVertex a,AtlasVertex b,AtlasVertex c,out float2 points[16]) {
    float4 polygon[12],clipped[12];polygon[0]=atlasClipPosition(a);polygon[1]=atlasClipPosition(b);polygon[2]=atlasClipPosition(c);
    uint count=3;
    for(uint plane=0;plane<5;++plane) {
        if(count<3)return 0;
        uint n=0;float4 previous=polygon[count-1];float dp=atlasPlaneDistance(previous,plane);
        for(uint corner=0;corner<count;++corner) {
            float4 p=polygon[corner];float d=atlasPlaneDistance(p,plane);
            if((d>=0)!=(dp>=0))clipped[n++]=lerp(previous,p,dp/(dp-d));
            if(d>=0)clipped[n++]=p;
            previous=p;dp=d;
        }
        for(uint copy=0;copy<n;++copy)polygon[copy]=clipped[copy];count=n;
    }
    for(uint vertexIndex=0;vertexIndex<count;++vertexIndex)
        points[vertexIndex]=(polygon[vertexIndex].xy/polygon[vertexIndex].w*float2(0.5,-0.5)+0.5)*float2(atlasRanges[6].xy);
    return count;
}
float2 atlasOrientedPoint(float2 coordinate,uint4 box,uint rotated) {
    coordinate-=float2(box.xy);
    return rotated?float2(coordinate.y,float(box.z-box.x)-coordinate.x):coordinate;
}
uint atlasStripClip(float2 input[16],uint count,uint axis,float boundary,bool above,out float2 output[16]) {
    if(!count)return 0;
    uint n=0;float2 previous=input[count-1];float dp=(previous[axis]-boundary)*(above?1:-1);
    for(uint i0=0;i0<count;++i0) {
        float2 p=input[i0];float d=(p[axis]-boundary)*(above?1:-1);
        if((d>=0)!=(dp>=0))output[n++]=lerp(previous,p,dp/(dp-d));
        if(d>=0)output[n++]=p;
        previous=p;dp=d;
    }
    return n;
}
[numthreads(64,1,1)]
void atlasProxyShapeCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    if(atlasWork.Load(8)>0)return;
    uint index=atlasThread(group,lane);if(index>=primitiveCount)return;
    uint compact=atlasWork.Load(A_MAP+(primitiveBase+index)*4);if(compact>=atlasRanges[0].y)return;
    uint root=atlasWork.Load(A_PARENT+compact*4),chart=atlasWork.Load(A_ROOTCHART+root*4);
    if(chart>=atlasRanges[0].w)return;
    uint4 box=atlasWork.Load4(A_CHART+chart*32),meta=atlasWork.Load4(A_CHART+chart*32+16),unused;
    float2 points[16];
    uint count=atlasProxyPolygon(atlasVertices[index*3],atlasVertices[index*3+1],atlasVertices[index*3+2],points);
    if(count<3)return;
    float2 polygon[16],first[16],second[16];
    for(uint i=0;i<count;++i)polygon[i]=atlasOrientedPoint(points[i],box,meta.z);
    uint base=A_PROXY+chart*512,ignored;
    float area=0;for(uint corner2=0;corner2<count;++corner2) {
        float2 p=polygon[corner2],q=polygon[(corner2+1)%count];area+=p.x*q.y-p.y*q.x;
    }
    uint areaFixed=uint(min(abs(area)*128,4294967040.0)),oldArea;
    atlasWork.InterlockedAdd(A_AREA+chart*8,areaFixed,oldArea);
    if(oldArea>0xffffffffu-areaFixed)atlasWork.InterlockedAdd(A_AREA+chart*8+4,1,ignored);
    for(uint axis=0;axis<2;++axis)for(uint bin4=0;bin4<16;++bin4) {
        float low=float(bin4)*meta[axis]/16,high=float(bin4+1)*meta[axis]/16;
        uint n=atlasStripClip(polygon,count,axis,low,true,first);
        n=atlasStripClip(first,n,axis,high,false,second);
        if(!n)continue;
        float lo=3.402823e38,hi=0;
        for(uint i5=0;i5<n;++i5){lo=min(lo,second[i5][1-axis]);hi=max(hi,second[i5][1-axis]);}
        uint address=base+(axis*32+bin4*2)*4;
        atlasWork.InterlockedMin(address,asuint(max(0,lo)),ignored);
        atlasWork.InterlockedMax(address+4,asuint(max(0,hi)),ignored);
    }
    for(uint direction6=0;direction6<8;++direction6) {
        float angle=direction6*1.57079632679/8,s=sin(angle),c=cos(angle);
        float2 lo=3.402823e38,hi=-3.402823e38;
        for(uint i7=0;i7<count;++i7) {
            float2 p=float2(dot(polygon[i7],float2(c,s)),dot(polygon[i7],float2(-s,c)));
            lo=min(lo,p);hi=max(hi,p);
        }
        uint address=base+256+direction6*16;
        atlasWork.InterlockedMin(address,atlasOrdered(lo.x),ignored);atlasWork.InterlockedMin(address+4,atlasOrdered(lo.y),ignored);
        atlasWork.InterlockedMax(address+8,atlasOrdered(hi.x),ignored);atlasWork.InterlockedMax(address+12,atlasOrdered(hi.y),ignored);
    }
}
[numthreads(64,1,1)]
void atlasProxyFinishCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint chart=atlasThread(group,lane);if(chart>=atlasChartCount())return;
    uint4 meta=atlasWork.Load4(A_CHART+chart*32+16);float w=meta.x,h=meta.y;
    float colLo[16],colHi[16],rowLo[16],rowHi[16];
    float emptyTop=0,emptyBottom=0,emptyLeft=0,emptyRight=0;
    for(uint i8=0;i8<16;++i8) {
        colLo[i8]=asfloat(atlasWork.Load(A_PROXY+chart*512+i8*8));colHi[i8]=asfloat(atlasWork.Load(A_PROXY+chart*512+i8*8+4));
        rowLo[i8]=asfloat(atlasWork.Load(A_PROXY+chart*512+128+i8*8));rowHi[i8]=asfloat(atlasWork.Load(A_PROXY+chart*512+128+i8*8+4));
        if(colLo[i8]<=colHi[i8]){emptyTop+=colLo[i8];emptyBottom+=h-colHi[i8];}
        if(rowLo[i8]<=rowHi[i8]){emptyLeft+=rowLo[i8];emptyRight+=w-rowHi[i8];}
    }
    bool flipY=emptyTop>emptyBottom;
    bool flipX=emptyLeft-emptyRight>1.6*w;
    if(abs(emptyLeft-emptyRight)<=1.6*w) {
        float bottomLeft=0,bottomRight=0;
        for(uint cornerBin=0;cornerBin<16;++cornerBin)if(colLo[cornerBin]<=colHi[cornerBin]) {
            float empty=flipY?colLo[cornerBin]:h-colHi[cornerBin];
            if(cornerBin<8)bottomLeft+=empty;else bottomRight+=empty;
        }
        flipX=bottomLeft>bottomRight;
    }
    // Merge the two strip approximations before using their boundaries.
    for(uint i10=0;i10<16;++i10) {
        float lo=3.402823e38,hi=0;
        for(uint neighbor0=0;neighbor0<16;++neighbor0)if(rowLo[neighbor0]<=rowHi[neighbor0] && rowHi[neighbor0]>=float(i10)*w/16 && rowLo[neighbor0]<=float(i10+1)*w/16) {
            lo=min(lo,float(neighbor0)*h/16);hi=max(hi,float(neighbor0+1)*h/16);
        }
        float cl=max(colLo[i10],lo),ch=min(colHi[i10],hi);
        uint dst=flipX?15-i10:i10;
        atlasWork.Store2(A_PROXY+chart*512+dst*8,asuint(flipY?float2(h-ch,h-cl):float2(cl,ch)));
        lo=3.402823e38;hi=0;
        for(uint neighbor1=0;neighbor1<16;++neighbor1)if(colLo[neighbor1]<=colHi[neighbor1] && colHi[neighbor1]>=float(i10)*h/16 && colLo[neighbor1]<=float(i10+1)*h/16) {
            lo=min(lo,float(neighbor1)*w/16);hi=max(hi,float(neighbor1+1)*w/16);
        }
        float rl=max(rowLo[i10],lo),rh=min(rowHi[i10],hi);dst=flipY?15-i10:i10;
        atlasWork.Store2(A_PROXY+chart*512+128+dst*8,asuint(flipX?float2(w-rh,w-rl):float2(rl,rh)));
    }
    float best=3.402823e38;uint selected=0;float4 chosen=0;
    for(uint direction13=0;direction13<8;++direction13) {
        uint4 bits=atlasWork.Load4(A_PROXY+chart*512+256+direction13*16);
        float4 bounds=float4(atlasUnordered(bits.x),atlasUnordered(bits.y),atlasUnordered(bits.z),atlasUnordered(bits.w));
        float area=max(0,bounds.z-bounds.x)*max(0,bounds.w-bounds.y);
        if(area<best){best=area;selected=direction13;chosen=bounds;}
    }
    float angle=selected*1.57079632679/8;float2 a=float2(cos(angle),sin(angle)),b=float2(-a.y,a.x);
    float2 center=a*((chosen.x+chosen.z)*0.5)+b*((chosen.y+chosen.w)*0.5);
    if(flipX){center.x=w-center.x;a.x=-a.x;b.x=-b.x;}
    if(flipY){center.y=h-center.y;a.y=-a.y;b.y=-b.y;}
    atlasWork.Store4(A_OBB+chart*32,asuint(float4(center,a)));
    atlasWork.Store4(A_OBB+chart*32+16,asuint(float4((chosen.zw-chosen.xy)*0.5,b)));
    atlasWork.Store(A_CHART+chart*32+24,meta.z|(flipX?2:0)|(flipY?4:0));
}
float atlasObbGap(uint left,uint right,float width) {
    float4 aa=asfloat(atlasWork.Load4(A_OBB+left*32)),ab=asfloat(atlasWork.Load4(A_OBB+left*32+16));
    float4 ba=asfloat(atlasWork.Load4(A_OBB+right*32)),bb=asfloat(atlasWork.Load4(A_OBB+right*32+16));
    float entry=0,exit=3.402823e38;
    for(uint i14=0;i14<4;++i14) {
        float2 axis=i14==0?aa.zw:i14==1?ab.zw:i14==2?ba.zw:bb.zw;
        float distance=dot(ba.xy+float2(width,0)-aa.xy,axis);
        float radius=dot(abs(float2(dot(axis,aa.zw),dot(axis,ab.zw))),ab.xy)+
            dot(abs(float2(dot(axis,ba.zw),dot(axis,bb.zw))),bb.xy);
        if(abs(axis.x)<1e-6){if(abs(distance)>radius)return width;continue;}
        float a=(distance-radius)/axis.x,b=(distance+radius)/axis.x;
        entry=max(entry,min(a,b));exit=min(exit,max(a,b));
    }
    return exit<entry?width:clamp(entry,0,width);
}
[numthreads(64,1,1)]
void atlasGapsCS(uint3 group:SV_GroupID,uint lane:SV_GroupIndex) {
    uint i=atlasThread(group,lane),count=atlasChartCount();if(i>=count)return;
    if(i+1==count){atlasWork.Store4(A_GAPS+i*16,0);return;}
    uint a=atlasWork.Load(A_ORDER+i*4),b=atlasWork.Load(A_ORDER+(i+1)*4);
    float2 sa=float2(atlasWork.Load2(A_CHART+a*32+16)),sb=float2(atlasWork.Load2(A_CHART+b*32+16));
    float gap=sa.x;
    for(uint neighbor2=0;neighbor2<16;++neighbor2)for(uint k16=0;k16<16;++k16) {
        float2 ax=asfloat(atlasWork.Load2(A_PROXY+a*512+128+neighbor2*8));
        float2 bx=asfloat(atlasWork.Load2(A_PROXY+b*512+128+k16*8));
        if(ax.x>ax.y || bx.x>bx.y || float(neighbor2)*sa.y>=float(k16+1)*sb.y || float(k16)*sb.y>=float(neighbor2+1)*sa.y)continue;
        gap=min(gap,sa.x-ax.y+bx.x);
    }
    float localGap=gap,obbGap=atlasObbGap(a,b,sa.x);
    gap=max(localGap,obbGap);gap=max(0,min(gap,sa.x));
    uint unsafe=0;
    // Detect vertical interlocks of neighboring strip proxies (TABI 4.1.3).
    for(uint neighbor3=0;neighbor3<16;++neighbor3)for(uint k18=0;k18<16;++k18) {
        float2 ax=asfloat(atlasWork.Load2(A_PROXY+a*512+128+neighbor3*8));
        float2 bx=asfloat(atlasWork.Load2(A_PROXY+b*512+128+k18*8))+sa.x-gap;
        if(ax.x>ax.y || bx.x>bx.y || ax.y<=bx.x || bx.y<=ax.x)continue;
        if(float(neighbor3)*sa.y>=float(k18+1)*sb.y)unsafe|=1;
        else if(float(k18)*sb.y>=float(neighbor3+1)*sa.y)unsafe|=2;
        else unsafe|=3; // OBB was tighter: preserve alignment conservatively.
    }
    if(obbGap>localGap+1e-5) {
        float4 aa=asfloat(atlasWork.Load4(A_OBB+a*32)),ab=asfloat(atlasWork.Load4(A_OBB+a*32+16));
        float4 ba=asfloat(atlasWork.Load4(A_OBB+b*32)),bb=asfloat(atlasWork.Load4(A_OBB+b*32+16));
        float ay=aa.y+sign(aa.z)*aa.w*ab.x+sign(ab.z)*ab.w*ab.y;
        float by=ba.y-sign(ba.z)*ba.w*bb.x-sign(bb.z)*bb.w*bb.y;
        unsafe=abs(ay-by)<1e-5?3:ay>by?1:2;
    }
    if(gap<=0)unsafe=0;
    atlasWork.Store4(A_GAPS+i*16,uint4(asuint(gap),unsafe,0,0));
}

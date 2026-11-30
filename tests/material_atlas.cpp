#include "atlas_layout.hpp"
#include "shaders.hpp"
#include "terrain_material_data.hpp"
#include "surface_coordinates.hpp"
#include <d3d11.h>
#include <d3dcompiler.h>
#include <wrl/client.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <map>
#include <string>
#include <vector>
using Microsoft::WRL::ComPtr;
using namespace voxel;
namespace {
void require(HRESULT hr,const char* operation) {
    if(FAILED(hr))throw std::runtime_error(std::string(operation)+": "+std::to_string(hr));
}
struct Point { double x,y; };
using TestPolygon=std::vector<Point>;
TestPolygon clip(const TestPolygon& input,unsigned axis,double boundary,bool above) {
    TestPolygon output;if(input.empty())return output;
    auto coordinate=[&](Point p){return axis?p.y:p.x;};
    auto previous=input.back();double dp=(coordinate(previous)-boundary)*(above?1:-1);
    for(auto p:input) {
        const double d=(coordinate(p)-boundary)*(above?1:-1);
        if((d>=0)!=(dp>=0)){const double t=dp/(dp-d);output.push_back({previous.x+t*(p.x-previous.x),previous.y+t*(p.y-previous.y)});}
        if(d>=0)output.push_back(p);previous=p;dp=d;
    }
    return output;
}
double cross(Point a,Point b,Point c){return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
double distance(Point p,Point a,Point b) {
    const double dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
    const double t=den?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/den,0.0,1.0):0;
    return std::hypot(p.x-a.x-t*dx,p.y-a.y-t*dy);
}
double separation(const TestPolygon& a,const TestPolygon& b) {
    double result=1e30;
    for(std::size_t i=0;i<a.size();++i)for(std::size_t j=0;j<b.size();++j) {
        const Point p=a[i],q=a[(i+1)%a.size()],r=b[j],s=b[(j+1)%b.size()];
        if(cross(p,q,r)*cross(p,q,s)<0 && cross(r,s,p)*cross(r,s,q)<0)return 0;
        result=std::min({result,distance(p,r,s),distance(q,r,s),distance(r,p,q),distance(s,p,q)});
    }
    auto inside=[](Point p,const TestPolygon& polygon) {
        bool positive=false,negative=false;
        for(std::size_t i=0;i<polygon.size();++i){const auto c=cross(polygon[i],polygon[(i+1)%polygon.size()],p);positive|=c>1e-8;negative|=c<-1e-8;}
        return !(positive&&negative);
    };
    if(inside(a[0],b)||inside(b[0],a))return 0;
    return result;
}
std::uint32_t bits(float value){std::uint32_t result;std::memcpy(&result,&value,4);return result;}
float floating(std::uint32_t value){float result;std::memcpy(&result,&value,4);return result;}
std::uint32_t ordered(float value){auto b=bits(value);return b&0x80000000u?~b:b^0x80000000u;}
struct Gpu {
    ComPtr<ID3D11Device> device;ComPtr<ID3D11DeviceContext> context;
    std::map<std::string,ComPtr<ID3D11ComputeShader>> shaders;
    Gpu(bool hardware) {
        require(D3D11CreateDevice(nullptr,hardware?D3D_DRIVER_TYPE_HARDWARE:D3D_DRIVER_TYPE_WARP,nullptr,0,nullptr,0,
            D3D11_SDK_VERSION,&device,nullptr,&context),"Create atlas test device");
    }
    void dispatch(const char* name,UINT groups) {
        auto& shader=shaders[name];
        if(!shader) {
            std::string source=shaderSource;
            if(std::string(name)=="surfaceAddressTestCS")source+=R"hlsl(
                cbuffer SurfaceProbe : register(b3) {float4 surfaceProbe[8];};
                [numthreads(32,1,1)] void surfaceAddressTestCS(uint id:SV_DispatchThreadID) {
                    if(id>=24)return;uint axis=id%3;
                    float2 skew=surfaceSkew(surfaceProbe[id/3].xyz,axis);
                    uint2 cell=uint2(tileCell[axis].xy+int2(floor(skew)))&0x0fffffffu;
                    atlasWork.Store4(id*16,uint4(cell,asuint(frac(skew))));
                })hlsl";
            if(std::string(name)=="atlasProjectionTestCS")source+=R"hlsl(
                [numthreads(32,1,1)] void atlasProjectionTestCS(uint i:SV_GroupIndex) {
                    float4 planes=float4(0,1,-1,0.0001);
                    float4 p=float4(0.2,-0.4,0.05,planes[i/8]);
                    float4 result=atlasChartClip(p,uint4(4,8,12,20),uint4(10,20,0,0),i%8,0.75,float2(64,64),float2(128,128));
                    atlasWork.Store4(A_FRONT+i*16,asuint(result));
                })hlsl";
            ComPtr<ID3DBlob> code,error;const auto hr=D3DCompile(source.data(),source.size(),"atlas-test",nullptr,nullptr,name,"cs_5_0",
                D3DCOMPILE_ENABLE_STRICTNESS|D3DCOMPILE_IEEE_STRICTNESS|D3DCOMPILE_OPTIMIZATION_LEVEL3,0,&code,&error);
            if(FAILED(hr)&&error)throw std::runtime_error(static_cast<const char*>(error->GetBufferPointer()));
            require(hr,name);require(device->CreateComputeShader(code->GetBufferPointer(),code->GetBufferSize(),nullptr,&shader),name);
        }
        context->CSSetShader(shader.Get(),nullptr,0);context->Dispatch(std::max(1u,groups),1,1);
    }
    void surfaceAddresses() {
        auto buffer=[&](UINT bytes,UINT bind,UINT misc,const void* data,UINT usage=D3D11_USAGE_DEFAULT) {
            D3D11_BUFFER_DESC desc{};desc.ByteWidth=bytes;desc.BindFlags=bind;desc.MiscFlags=misc;desc.Usage=D3D11_USAGE(usage);
            if(usage==D3D11_USAGE_STAGING)desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
            D3D11_SUBRESOURCE_DATA initial{data,0,0};ComPtr<ID3D11Buffer> result;
            require(device->CreateBuffer(&desc,data?&initial:nullptr,&result),"Create surface coordinate test buffer");return result;
        };
        auto work=buffer(512,D3D11_BIND_UNORDERED_ACCESS,D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS,nullptr);
        auto read=buffer(512,0,0,nullptr,D3D11_USAGE_STAGING);
        D3D11_UNORDERED_ACCESS_VIEW_DESC desc{};desc.Format=DXGI_FORMAT_R32_TYPELESS;desc.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
        desc.Buffer.NumElements=128;desc.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;
        ComPtr<ID3D11UnorderedAccessView> uav;require(device->CreateUnorderedAccessView(work.Get(),&desc,&uav),"Create surface coordinate test UAV");
        const Vec bases[]{{0,0,0},{5321233.571,-1458130.530,3185600.265},{-5321233.571,1458130.530,-3185600.265}};
        for(auto base:bases)for(double period:{0.125,1.0,1.7,64.0})for(auto offset:{Vec{0.001,-0.003,0.002},Vec{-3.123,4.73,-2.718}}) {
            const Vec eye=base+offset;const auto address=surfaceCoordinates(eye,period,48);
            float frame[240]{};frame[180]=float(period);
            std::memcpy(frame+204,address.tilePhase,sizeof(address.tilePhase));std::memcpy(frame+216,address.tileCell,sizeof(address.tileCell));
            float probes[8][4]{};Vec points[8];
            for(int i=0;i<8;++i){points[i]=base+Vec{0.173+i*0.317,-0.241+i*0.513,0.197-i*0.271};const auto delta=points[i]-eye;for(int axis=0;axis<3;++axis)probes[i][axis]=float(delta[axis]);}
            auto constants=buffer(sizeof(frame),D3D11_BIND_CONSTANT_BUFFER,0,frame);
            auto positions=buffer(sizeof(probes),D3D11_BIND_CONSTANT_BUFFER,0,probes);
            context->CSSetConstantBuffers(0,1,constants.GetAddressOf());context->CSSetConstantBuffers(3,1,positions.GetAddressOf());
            context->CSSetUnorderedAccessViews(0,1,uav.GetAddressOf(),nullptr);dispatch("surfaceAddressTestCS",1);
            ID3D11UnorderedAccessView* empty=nullptr;context->CSSetUnorderedAccessViews(0,1,&empty,nullptr);context->CopyResource(read.Get(),work.Get());
            D3D11_MAPPED_SUBRESOURCE mapped{};require(context->Map(read.Get(),0,D3D11_MAP_READ,0,&mapped),"Read surface addresses");
            const auto* actual=static_cast<const UINT*>(mapped.pData);
            for(int i=0;i<8;++i)for(int axis=0;axis<3;++axis) {
                const double u=points[i][(axis+1)%3]/period,v=points[i][(axis+2)%3]/period;
                const double skew[]{u-v*0.5773502691896258,v*1.1547005383792515};
                for(int c=0;c<2;++c) {
                    const double expected=skew[c];const auto cell=std::int64_t(std::floor(expected));
                    const auto index=(i*3+axis)*4;
                    if(actual[index+c]!=(UINT(cell)&0x0fffffffu) || std::abs(floating(actual[index+2+c])-(expected-std::floor(expected)))>0.002)
                        throw std::runtime_error("Surface material moved when the camera crossed a random tile cell");
                }
            }
            context->Unmap(read.Get(),0);
        }
    }
    void graph(double translation) {
        struct SourceVertex {float hi[3],lo[3],normal[3];UINT color;};
        const double points[][3]{{-0.8,-0.5,2},{-0.2,-0.5,2},{-0.2,0.5,2},
            {-0.8,-0.5,2},{-0.2,0.5,2},{-0.8,0.5,2},
            {-0.2,0.5,2},{-0.2,-0.5,2},{0,0,2},
            {0.2,-0.5,2},{0.8,-0.5,2},{0.5,0.5,2},
            {-0.3,-0.3,0.05},{0.3,-0.3,1},{0,0.5,1},
            {-20,-20,2},{20,-20,2},{0,20,2}};
        std::vector<SourceVertex> vertices;
        for(const auto& p:points) {
            SourceVertex v{};for(int axis=0;axis<3;++axis){const auto value=p[axis]+translation;v.hi[axis]=float(value);v.lo[axis]=float(value-double(v.hi[axis]));}vertices.push_back(v);
        }
        const auto layout=atlasLayout(6,64,64,128,2,1);const auto& r=layout.ranges;
        std::vector<UINT> words(layout.bytes/4);words[0]=6;
        for(UINT i=0;i<6;++i){words[(r[1][0]+i*4)/4]=i;words[(r[1][1]+i*4)/4]=i;words[(r[1][2]+i*4)/4]=i;}
        std::fill(words.begin()+r[2][0]/4,words.begin()+r[2][0]/4+r[0][2]+1,0xffffffffu);
        auto buffer=[&](UINT bytes,UINT bind,UINT flags,UINT stride,const void* data) {
            D3D11_BUFFER_DESC d{};d.ByteWidth=bytes;d.BindFlags=bind;d.MiscFlags=flags;d.StructureByteStride=stride;
            d.Usage=data?D3D11_USAGE_IMMUTABLE:D3D11_USAGE_DEFAULT;
            if(bind&D3D11_BIND_UNORDERED_ACCESS)d.Usage=D3D11_USAGE_DEFAULT;
            D3D11_SUBRESOURCE_DATA initial{data,0,0};ComPtr<ID3D11Buffer> result;
            require(device->CreateBuffer(&d,data?&initial:nullptr,&result),"Create chart graph test buffer");return result;
        };
        auto work=buffer(layout.bytes,D3D11_BIND_UNORDERED_ACCESS,D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS,0,words.data());
        auto source=buffer(UINT(vertices.size()*sizeof(SourceVertex)),D3D11_BIND_SHADER_RESOURCE,D3D11_RESOURCE_MISC_BUFFER_STRUCTURED,sizeof(SourceVertex),vertices.data());
        ComPtr<ID3D11ShaderResourceView> sourceView;require(device->CreateShaderResourceView(source.Get(),nullptr,&sourceView),"Create chart graph vertex SRV");
        D3D11_UNORDERED_ACCESS_VIEW_DESC view{};view.Format=DXGI_FORMAT_R32_TYPELESS;view.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
        view.Buffer.NumElements=layout.bytes/4;view.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;ComPtr<ID3D11UnorderedAccessView> uav;
        require(device->CreateUnorderedAccessView(work.Get(),&view,&uav),"Create chart graph UAV");
        float camera[240]{};camera[8]=camera[13]=camera[18]=camera[20]=camera[21]=1;camera[22]=0.1f;camera[104]=camera[105]=64;
        for(int axis=0;axis<3;++axis){camera[axis]=float(translation);camera[axis+4]=float(translation-double(camera[axis]));}
        UINT config[64]{};std::memcpy(config,r.data(),sizeof(r));const UINT draw[]{0,0,0,6};
        auto cb0=buffer(sizeof(camera),D3D11_BIND_CONSTANT_BUFFER,0,0,camera);
        auto cb1=buffer(sizeof(draw),D3D11_BIND_CONSTANT_BUFFER,0,0,draw);
        auto cb2=buffer(sizeof(config),D3D11_BIND_CONSTANT_BUFFER,0,0,config);
        ID3D11Buffer* constants[]{cb0.Get(),cb1.Get(),cb2.Get()};context->CSSetConstantBuffers(0,3,constants);
        context->CSSetShaderResources(29,1,sourceView.GetAddressOf());context->CSSetUnorderedAccessViews(0,1,uav.GetAddressOf(),nullptr);
        dispatch("atlasEdgesCS",1);dispatch("atlasConnectCS",1);
        for(int i=0;i<4;++i)dispatch("atlasCompressCS",1);
        dispatch("atlasBoundsCS",1);dispatch("atlasChartsCS",1);
        dispatch("atlasProxyClearCS",12);dispatch("atlasProxyShapeCS",1);dispatch("atlasProxyFinishCS",1);
        dispatch("atlasProjectionTestCS",1);
        ID3D11UnorderedAccessView* empty=nullptr;context->CSSetUnorderedAccessViews(0,1,&empty,nullptr);
        D3D11_BUFFER_DESC d{};d.ByteWidth=layout.bytes;d.Usage=D3D11_USAGE_STAGING;d.CPUAccessFlags=D3D11_CPU_ACCESS_READ;ComPtr<ID3D11Buffer> readback;
        require(device->CreateBuffer(&d,nullptr,&readback),"Create chart graph readback");context->CopyResource(readback.Get(),work.Get());
        D3D11_MAPPED_SUBRESOURCE mapped{};require(context->Map(readback.Get(),0,D3D11_MAP_READ,0,&mapped),"Read chart graph");
        std::memcpy(words.data(),mapped.pData,layout.bytes);context->Unmap(readback.Get(),0);
        if(words[1]!=4||words[2])throw std::runtime_error("Shared-edge connected component count is incorrect");
        for(UINT i=0;i<6;++i)if(words[(r[1][2]+i*4)/4]!=(i<3?0:i))throw std::runtime_error("Connected component root is not the minimum triangle ID");
        for(UINT chart=0;chart<4;++chart) {
            const auto base=(r[3][0]+chart*32)/4;
            if(words[base]>words[base+2]||words[base+1]>words[base+3]||words[base+2]>64||words[base+3]>64)
                throw std::runtime_error("Near-plane clipped chart bound is invalid");
        }
        const UINT wideChart=words[(r[2][2]+5*4)/4];
        for(UINT bin=0;bin<16;++bin) {
            const auto base=(r[3][1]+wideChart*512+bin*8)/4;
            if(std::abs(floating(words[base]))>0.01 || std::abs(floating(words[base+1])-64)>0.01)
                throw std::runtime_error("TABI proxy underestimated a triangle covering the viewport");
        }
        for(UINT sample=0;sample<32;++sample) {
            const double planes[]{0,1,-1,0.0001},w=planes[sample/8];const UINT flags=sample%8;
            double x=(0.2*0.5+0.5*w)*64-4*w,y=(-0.4*-0.5+0.5*w)*64-8*w,sx=8,sy=12;
            if(flags&1){const double previous=x;x=y;y=sx*w-previous;std::swap(sx,sy);}
            if(flags&2)x=sx*w-x;if(flags&4)y=sy*w-y;
            const double expected[]{(11*w+x*0.75)/128*2-w,-(21*w+y*0.75)/128*2+w,0.05,w};
            for(UINT component=0;component<4;++component) {
                const double actual=floating(words[(r[4][3]+sample*16+component*4)/4]);
                if(!std::isfinite(actual)||std::abs(actual-expected[component])>1e-5)
                    throw std::runtime_error("Homogeneous chart transform failed on or behind the eye plane");
            }
        }
        std::cout<<"Shared-edge charting and near clipping passed at translation "<<translation<<'\n';
    }
    std::vector<std::uint32_t> pack(const std::vector<TestPolygon>& shapes,unsigned method,unsigned resolution,float rate=1,bool budgetExceeded=false) {
        const auto count=UINT(shapes.size());const auto layout=atlasLayout(count,1024,1024,resolution,method,rate);
        const auto& r=layout.ranges;std::vector<std::uint32_t> words(layout.bytes/4);
        auto store=[&](UINT address,UINT value){words.at(address/4)=value;};
        store(4,count);store(8,budgetExceeded?1:0);
        for(UINT chart=0;chart<count;++chart) {
            const auto& shape=shapes[chart];double w=0,h=0;
            for(auto p:shape){w=std::max(w,p.x);h=std::max(h,p.y);}
            const auto meta=r[3][0]+chart*32;store(meta+8,UINT(w));store(meta+12,UINT(h));store(meta+16,UINT(w));store(meta+20,UINT(h));store(meta+28,chart*7+3);
            double area=0;for(std::size_t corner=0;corner<shape.size();++corner){auto a=shape[corner],b=shape[(corner+1)%shape.size()];area+=a.x*b.y-a.y*b.x;}
            store(r[7][2]+chart*8,UINT(std::abs(area)*128));
            store(r[3][3]+UINT(h)*4,words[(r[3][3]+UINT(h)*4)/4]+1);
            for(UINT axis=0;axis<2;++axis)for(UINT bin=0;bin<16;++bin) {
                const auto extent=axis?h:w;auto part=clip(shape,axis,bin*extent/16,true);part=clip(part,axis,(bin+1)*extent/16,false);
                float lo=3.402823e38f,hi=0;
                for(auto p:part){const float value=float(axis?p.x:p.y);lo=std::min(lo,value);hi=std::max(hi,value);}
                const auto base=r[3][1]+chart*512+axis*128+bin*8;store(base,bits(lo));store(base+4,bits(hi));
            }
            for(UINT direction=0;direction<8;++direction) {
                const double angle=direction*1.5707963267948966/8,c=std::cos(angle),s=std::sin(angle);
                float lo[2]{3.402823e38f,3.402823e38f},hi[2]{-3.402823e38f,-3.402823e38f};
                for(auto p:shape){const float q[]{float(p.x*c+p.y*s),float(-p.x*s+p.y*c)};for(int axis=0;axis<2;++axis){lo[axis]=std::min(lo[axis],q[axis]);hi[axis]=std::max(hi[axis],q[axis]);}}
                const auto base=r[3][1]+chart*512+256+direction*16;store(base,ordered(lo[0]));store(base+4,ordered(lo[1]));store(base+8,ordered(hi[0]));store(base+12,ordered(hi[1]));
            }
        }
        D3D11_BUFFER_DESC desc{};desc.ByteWidth=layout.bytes;desc.Usage=D3D11_USAGE_DEFAULT;
        desc.BindFlags=D3D11_BIND_UNORDERED_ACCESS;desc.MiscFlags=D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
        D3D11_SUBRESOURCE_DATA initial{words.data(),0,0};ComPtr<ID3D11Buffer> work,constants,staging;
        require(device->CreateBuffer(&desc,&initial,&work),"Create atlas test scratch");
        D3D11_UNORDERED_ACCESS_VIEW_DESC view{};view.Format=DXGI_FORMAT_R32_TYPELESS;view.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
        view.Buffer.NumElements=layout.bytes/4;view.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;ComPtr<ID3D11UnorderedAccessView> uav;
        require(device->CreateUnorderedAccessView(work.Get(),&view,&uav),"Create atlas test UAV");
        desc={};desc.ByteWidth=256;desc.Usage=D3D11_USAGE_IMMUTABLE;desc.BindFlags=D3D11_BIND_CONSTANT_BUFFER;
        std::uint32_t config[64]{};std::memcpy(config,r.data(),sizeof(r));initial.pSysMem=config;
        require(device->CreateBuffer(&desc,&initial,&constants),"Create atlas test constants");
        context->CSSetConstantBuffers(2,1,constants.GetAddressOf());context->CSSetUnorderedAccessViews(0,1,uav.GetAddressOf(),nullptr);
        dispatch("atlasSlotClearCS",(count*4+63)/64);dispatch("atlasBucketOffsetsCS",1);
        dispatch("atlasCuckooCS",(count+63)/64);dispatch("atlasOrderCS",1);
        if(method==3){dispatch("atlasProxyFinishCS",(count+63)/64);dispatch("atlasGapsCS",(count+63)/64);}
        dispatch(method==1?"atlasGridPackCS":method==2?"atlasFastPackCS":"atlasTabiPackCS",method==1?(count+63)/64:64);
        if(method!=1)dispatch("atlasChooseCS",1);
        ID3D11UnorderedAccessView* empty=nullptr;context->CSSetUnorderedAccessViews(0,1,&empty,nullptr);
        desc={};desc.ByteWidth=layout.bytes;desc.Usage=D3D11_USAGE_STAGING;desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
        require(device->CreateBuffer(&desc,nullptr,&staging),"Create atlas test readback");context->CopyResource(staging.Get(),work.Get());
        D3D11_MAPPED_SUBRESOURCE mapped{};require(context->Map(staging.Get(),0,D3D11_MAP_READ,0,&mapped),"Read atlas packing");
        std::memcpy(words.data(),mapped.pData,layout.bytes);context->Unmap(staging.Get(),0);
        if(!count||budgetExceeded) {
            if(words[2]!=UINT(budgetExceeded)||words[3]||words[6]!=0xffffffffu)throw std::runtime_error("Empty scene should require no atlas or error fallback");
            return {};
        }
        if(method==3 && count==384 && !(words[9]&4))throw std::runtime_error("TABI hybrid optimization was not exercised");
        if(method==3 && count==20 && !(words[9]&1))throw std::runtime_error("TABI knee detection was not exercised");
        if(words[2]||words[3]||words[6]==0xffffffffu)throw std::runtime_error("Atlas pack failed: method="+std::to_string(method));
        const UINT candidate=words[6];std::vector<TestPolygon> packed;std::vector<std::uint32_t> placements;
        for(UINT order=0;order<count;++order) {
            const auto chart=words[(r[3][2]+order*4)/4];
            if(order && words[(r[3][0]+chart*32+20)/4]>words[(r[3][0]+words[(r[3][2]+(order-1)*4)/4]*32+20)/4])throw std::runtime_error("Charts not sorted by height");
        }
        for(UINT chart=0;chart<count;++chart) {
            const auto base=(r[4][2]+(candidate*r[0][3]+chart)*32)/4;
            placements.insert(placements.end(),words.begin()+base,words.begin()+base+8);
            const UINT flags=words[base+4];const double scale=floating(words[base+5]);
            const auto meta=(r[3][0]+chart*32)/4;const double w=words[meta+4],h=words[meta+5];
            if(scale<=0||!std::isfinite(scale))throw std::runtime_error("Invalid chart scale");
            TestPolygon transformed;for(auto p:shapes[chart]) {
                if(flags&2)p.x=w-p.x;if(flags&4)p.y=h-p.y;
                p.x=words[base]+1+p.x*scale;p.y=words[base+1]+1+p.y*scale;
                if(p.x<0||p.y<0||p.x>resolution||p.y>resolution)throw std::runtime_error("Atlas chart out of bounds");
                transformed.push_back(p);
            }
            for(const auto& other:packed)if(separation(other,transformed)<1.98)throw std::runtime_error("Atlas overlap/gutter violation: method="+std::to_string(method)+" chart="+std::to_string(chart));
            packed.push_back(std::move(transformed));
        }
        std::cout<<"method="<<method<<" charts="<<count<<" resolution="<<resolution<<" scale="<<floating(words[5])<<" features="<<words[9]<<'\n';
        return placements;
    }
};
}
int main(int argc,char** argv) {
    try {
        Gpu gpu(argc>1&&std::string(argv[1])=="--hardware");
        for(double translation:{0.0,1e12,-1e12})gpu.graph(translation);
        for(unsigned method=1;method<=3;++method)gpu.pack({},method,512);
        for(unsigned test=0;test<4;++test) {
            std::vector<TestPolygon> shapes;
            const unsigned count=test==0?12:test==1?96:test==2?384:20;
            for(unsigned i=0;i<count;++i) {
                const double h=test==2?3+i%3:test==3?(i==0?400:45+i%6):20+(i*73)%320,w=std::max(4.0,std::floor(h*(0.2+0.13*(i%6))));
                if(i%3==0)shapes.push_back({{0,0},{w,0},{w,h},{0,h}});
                else if(i%3==1)shapes.push_back({{0,0},{w,h*0.7},{w,h},{0,h*0.3}});
                else shapes.push_back({{0,0},{w,h},{0,h}});
            }
            for(unsigned method=1;method<=3;++method) {
                if(test==0)gpu.pack(shapes,method,512,1,true);
                const auto first=gpu.pack(shapes,method,512);
                if(first!=gpu.pack(shapes,method,512))throw std::runtime_error("Non-deterministic atlas placement");
            }
        }
        for(bool volume:{false,true}) {
            const auto mips=makeTerrainMaterial(volume,32);
            if(mips.front().edge!=32||mips.back().edge!=1)throw std::runtime_error("Incomplete material mips");
        }
        gpu.surfaceAddresses();
        const auto library=makeSurfaceLibrary(32);
        for(const auto& layer:library) {
            if(layer.mips.size()!=6 || layer.gaussian.size()!=6 || layer.inverse.size()!=256*6*4)
                throw std::runtime_error("Incomplete surface library mip/CDF tables");
            const auto& data=layer.mips[0].gradient;
            auto lo=255u,hi=0u;for(std::size_t i=2;i<data.size();i+=4){lo=std::min(lo,unsigned(data[i]));hi=std::max(hi,unsigned(data[i]));}
            if(hi-lo<15)throw std::runtime_error("Surface height channel has no usable relief");
        }
        std::cout<<"Surface random tile addresses: three axes, negative coordinates, Earth scale, camera cell crossings and fractional periods passed\n";
        std::cout<<"Atlas packing: bounds, two-pixel gutters, sorting, determinism and material mip chains passed\n";
        return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}

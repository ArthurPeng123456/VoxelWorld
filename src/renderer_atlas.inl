// GPU implementation of the chart construction/packing/baking pipeline.
enum class AtlasKernel { Clear,Visibility,Edges,Connect,Compress,Bounds,Charts,BucketOffsets,SlotClear,
    Cuckoo,Order,FastPack,Choose,ProxyClear,ProxyShape,ProxyFinish,Gaps,TabiPack,GridPack,Count };
struct AtlasBatch { D3D12_VERTEX_BUFFER_VIEW view;UINT base;ID3D12Resource* resource;bool deviceBuffer; };

void createAtlasPipelines(const D3D12_GRAPHICS_PIPELINE_STATE_DESC& geometryState,
                          const D3D12_GRAPHICS_PIPELINE_STATE_DESC& screenState) {
    const char* entries[]{"atlasClearCS","atlasVisibilityCS","atlasEdgesCS","atlasConnectCS","atlasCompressCS",
        "atlasBoundsCS","atlasChartsCS","atlasBucketOffsetsCS","atlasSlotClearCS","atlasCuckooCS","atlasOrderCS",
        "atlasFastPackCS","atlasChooseCS","atlasProxyClearCS","atlasProxyShapeCS","atlasProxyFinishCS","atlasGapsCS","atlasTabiPackCS","atlasGridPackCS"};
    static_assert(std::size(entries)==std::size_t(AtlasKernel::Count));
    for(std::size_t i=0;i<std::size(entries);++i) {
        const auto shader=compile(entries[i],"cs_5_0");D3D12_COMPUTE_PIPELINE_STATE_DESC state{};
        state.pRootSignature=root.Get();state.CS={shader->GetBufferPointer(),shader->GetBufferSize()};
        require(device->CreateComputePipelineState(&state,IID_PPV_ARGS(&atlasCompute[i])),entries[i]);
    }
    auto state=geometryState;
    const auto vs=compile("atlasSurfaceVS","vs_5_0"),ps=compile("atlasMaterialPS","ps_5_0");
    state.VS={vs->GetBufferPointer(),vs->GetBufferSize()};state.PS={ps->GetBufferPointer(),ps->GetBufferSize()};
    state.NumRenderTargets=2;state.RTVFormats[0]=state.RTVFormats[1]=hdrFormat;
    for(unsigned i=2;i<8;++i)state.RTVFormats[i]=DXGI_FORMAT_UNKNOWN;
    require(device->CreateGraphicsPipelineState(&state,IID_PPV_ARGS(&atlasBakePipeline)),"Create atlas material baking pipeline");
    state=screenState;const auto resolve=compile("atlasResolvePS","ps_5_0");
    state.PS={resolve->GetBufferPointer(),resolve->GetBufferSize()};
    state.NumRenderTargets=2;state.RTVFormats[0]=state.RTVFormats[1]=hdrFormat;
    require(device->CreateGraphicsPipelineState(&state,IID_PPV_ARGS(&atlasResolvePipeline)),"Create atlas material resolve pipeline");
}

void ensureAtlas(UINT triangles,const RenderSettings& settings) {
    currentAtlasLayout=atlasLayout(triangles,width,height,UINT(settings.materialAtlasResolution),
        UINT(settings.materialAtlas),float(settings.materialShadingRate));
    const auto createBuffer=[&](ComPtr<ID3D12Resource>& result,UINT64 bytes,D3D12_HEAP_TYPE kind,
                               D3D12_RESOURCE_STATES state,D3D12_RESOURCE_FLAGS flags) {
        auto desc=buffer(bytes);desc.Flags=flags;const auto properties=heap(kind);
        require(device->CreateCommittedResource(&properties,D3D12_HEAP_FLAG_NONE,&desc,state,nullptr,
            IID_PPV_ARGS(result.ReleaseAndGetAddressOf())),"Allocate material atlas buffer");
    };
    if(atlasCapacity<currentAtlasLayout.bytes) {
        atlasCapacity=(UINT64(currentAtlasLayout.bytes)+65535)&~UINT64(65535);
        createBuffer(atlasScratch,atlasCapacity,D3D12_HEAP_TYPE_DEFAULT,D3D12_RESOURCE_STATE_UNORDERED_ACCESS,D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        atlasScratchState=D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};view.Format=DXGI_FORMAT_R32_TYPELESS;
        view.ViewDimension=D3D12_SRV_DIMENSION_BUFFER;view.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        view.Buffer.NumElements=UINT(atlasCapacity/4);view.Buffer.Flags=D3D12_BUFFER_SRV_FLAG_RAW;
        device->CreateShaderResourceView(atlasScratch.Get(),&view,shaderView(24));
        D3D12_UNORDERED_ACCESS_VIEW_DESC uav{};uav.Format=DXGI_FORMAT_R32_TYPELESS;uav.ViewDimension=D3D12_UAV_DIMENSION_BUFFER;
        uav.Buffer.NumElements=UINT(atlasCapacity/4);uav.Buffer.Flags=D3D12_BUFFER_UAV_FLAG_RAW;
        device->CreateUnorderedAccessView(atlasScratch.Get(),nullptr,&uav,shaderView(32));
    }
    if(!atlasConstants) {
        createBuffer(atlasConstants,256,D3D12_HEAP_TYPE_UPLOAD,D3D12_RESOURCE_STATE_GENERIC_READ,D3D12_RESOURCE_FLAG_NONE);
        createBuffer(atlasReadback,256,D3D12_HEAP_TYPE_READBACK,D3D12_RESOURCE_STATE_COPY_DEST,D3D12_RESOURCE_FLAG_NONE);
    }
    if(atlasResolution!=UINT(settings.materialAtlasResolution)) {
        atlasResolution=UINT(settings.materialAtlasResolution);D3D12_CLEAR_VALUE clear{};clear.Format=hdrFormat;
        texture(atlasColor,atlasResolution,atlasResolution,1,hdrFormat,D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,clear);
        texture(atlasNormal,atlasResolution,atlasResolution,1,hdrFormat,D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,clear);
        device->CreateRenderTargetView(atlasColor.Get(),nullptr,target(buffers+17));
        device->CreateRenderTargetView(atlasNormal.Get(),nullptr,target(buffers+18));
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};view.Format=hdrFormat;view.ViewDimension=D3D12_SRV_DIMENSION_TEXTURE2D;
        view.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;view.Texture2D.MipLevels=1;
        device->CreateShaderResourceView(atlasColor.Get(),&view,shaderView(26));
        device->CreateShaderResourceView(atlasNormal.Get(),&view,shaderView(27));
        clear={};clear.Format=depthFormat;clear.DepthStencil.Depth=0;
        texture(atlasDepth,atlasResolution,atlasResolution,1,DXGI_FORMAT_R32_TYPELESS,D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,clear);
        D3D12_DEPTH_STENCIL_VIEW_DESC depthView{};depthView.Format=depthFormat;depthView.ViewDimension=D3D12_DSV_DIMENSION_TEXTURE2D;
        device->CreateDepthStencilView(atlasDepth.Get(),&depthView,depthTarget(1+shadowCascadeCount));
    }
    void* destination=nullptr;const D3D12_RANGE noReads{0,0};
    require(atlasConstants->Map(0,&noReads,&destination),"Map atlas configuration");
    std::memcpy(destination,currentAtlasLayout.ranges.data(),sizeof(currentAtlasLayout.ranges));atlasConstants->Unmap(0,nullptr);
}
void atlasBarrier() {
    D3D12_RESOURCE_BARRIER barrier{};barrier.Type=D3D12_RESOURCE_BARRIER_TYPE_UAV;barrier.UAV.pResource=atlasScratch.Get();
    list->ResourceBarrier(1,&barrier);
}
void atlasDispatch(AtlasKernel kernel,UINT elements) {
    list->SetPipelineState(atlasCompute[std::size_t(kernel)].Get());
    const UINT groups=(elements+63)/64;
    list->Dispatch(std::min(1024u,std::max(1u,groups)),std::max(1u,(groups+1023)/1024),1);atlasBarrier();
}
void atlasSources(AtlasKernel kernel,const std::vector<AtlasBatch>& batches) {
    for(const auto& batch:batches) {
        const UINT count=batch.view.SizeInBytes/(sizeof(GpuVertex)*3);
        if(batch.deviceBuffer)transition(*list.Get(),batch.resource,D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER,D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        const UINT constants[]{0,0,batch.base,count};list->SetComputeRoot32BitConstants(1,4,constants,0);
        list->SetComputeRootShaderResourceView(3,batch.view.BufferLocation);
        atlasDispatch(kernel,count);
        if(batch.deviceBuffer)transition(*list.Get(),batch.resource,D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
    }
}
void prepareMaterialAtlas(const std::vector<AtlasBatch>& batches,const RenderSettings& settings) {
    UINT triangles=0;for(const auto& batch:batches)triangles+=batch.view.SizeInBytes/(sizeof(GpuVertex)*3);
    ensureAtlas(triangles,settings);
    transition(*list.Get(),atlasScratch.Get(),atlasScratchState,D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    atlasScratchState=D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    transition(*list.Get(),triangleIds.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    list->SetComputeRootSignature(root.Get());list->SetComputeRootConstantBufferView(0,frameUpload->GetGPUVirtualAddress());
    list->SetComputeRootDescriptorTable(2,srv->GetGPUDescriptorHandleForHeapStart());
    list->SetComputeRootConstantBufferView(4,atlasConstants->GetGPUVirtualAddress());
    const auto& layout=currentAtlasLayout.ranges;
    atlasDispatch(AtlasKernel::Clear,std::max({layout[0][0],layout[0][2]+1,layout[0][1],8194u}));
    list->SetPipelineState(atlasCompute[std::size_t(AtlasKernel::Visibility)].Get());
    list->Dispatch((width+7)/8,(height+7)/8,1);atlasBarrier();
    atlasSources(AtlasKernel::Edges,batches);atlasDispatch(AtlasKernel::Connect,layout[0][1]*3);
    for(int iteration=0;iteration<4;++iteration)atlasDispatch(AtlasKernel::Compress,layout[0][1]);
    atlasDispatch(AtlasKernel::Bounds,layout[0][1]);atlasDispatch(AtlasKernel::Charts,layout[0][1]);
    atlasDispatch(AtlasKernel::SlotClear,layout[0][3]*4);
    list->SetPipelineState(atlasCompute[std::size_t(AtlasKernel::BucketOffsets)].Get());list->Dispatch(1,1,1);atlasBarrier();
    atlasDispatch(AtlasKernel::Cuckoo,layout[0][3]);
    list->SetPipelineState(atlasCompute[std::size_t(AtlasKernel::Order)].Get());list->Dispatch(1,1,1);atlasBarrier();
    if(settings.materialAtlas==MaterialAtlas::Tabi) {
        atlasDispatch(AtlasKernel::ProxyClear,layout[0][3]*128);atlasSources(AtlasKernel::ProxyShape,batches);
        atlasDispatch(AtlasKernel::ProxyFinish,layout[0][3]);atlasDispatch(AtlasKernel::Gaps,layout[0][3]);
    }
    if(settings.materialAtlas==MaterialAtlas::Grid)atlasDispatch(AtlasKernel::GridPack,layout[0][3]);
    else {
        const auto pack=settings.materialAtlas==MaterialAtlas::Tabi?AtlasKernel::TabiPack:AtlasKernel::FastPack;
        list->SetPipelineState(atlasCompute[std::size_t(pack)].Get());list->Dispatch(64,1,1);atlasBarrier();
        list->SetPipelineState(atlasCompute[std::size_t(AtlasKernel::Choose)].Get());list->Dispatch(1,1,1);atlasBarrier();
    }
    transition(*list.Get(),atlasScratch.Get(),D3D12_RESOURCE_STATE_UNORDERED_ACCESS,D3D12_RESOURCE_STATE_COPY_SOURCE);
    list->CopyBufferRegion(atlasReadback.Get(),0,atlasScratch.Get(),0,256);
    atlasScratchState=D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE|D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    transition(*list.Get(),atlasScratch.Get(),D3D12_RESOURCE_STATE_COPY_SOURCE,atlasScratchState);
    transition(*list.Get(),triangleIds.Get(),D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    list->SetGraphicsRootSignature(root.Get());list->SetGraphicsRootConstantBufferView(0,frameUpload->GetGPUVirtualAddress());
    list->SetGraphicsRootDescriptorTable(2,srv->GetGPUDescriptorHandleForHeapStart());
    list->SetGraphicsRootConstantBufferView(4,atlasConstants->GetGPUVirtualAddress());
}
void shadeMaterialAtlas(const std::vector<AtlasBatch>& batches) {
    transition(*list.Get(),atlasColor.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_RENDER_TARGET);
    transition(*list.Get(),atlasNormal.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_RENDER_TARGET);
    transition(*list.Get(),atlasDepth.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_DEPTH_WRITE);
    const D3D12_VIEWPORT viewport{0,0,float(atlasResolution),float(atlasResolution),0,1};
    const D3D12_RECT scissor{0,0,LONG(atlasResolution),LONG(atlasResolution)};
    list->RSSetViewports(1,&viewport);list->RSSetScissorRects(1,&scissor);
    const D3D12_CPU_DESCRIPTOR_HANDLE targets[]{target(buffers+17),target(buffers+18)};
    const auto atlasDsv=depthTarget(1+shadowCascadeCount);const float zero[4]{};
    list->ClearRenderTargetView(targets[0],zero,0,nullptr);list->ClearRenderTargetView(targets[1],zero,0,nullptr);
    list->ClearDepthStencilView(atlasDsv,D3D12_CLEAR_FLAG_DEPTH,0,0,0,nullptr);
    list->OMSetRenderTargets(2,targets,FALSE,&atlasDsv);list->SetPipelineState(atlasBakePipeline.Get());
    for(const auto& batch:batches) {
        const UINT count=batch.view.SizeInBytes/sizeof(GpuVertex);
        const UINT constants[]{0,0,batch.base,count/3};list->SetGraphicsRoot32BitConstants(1,4,constants,0);
        list->IASetVertexBuffers(0,1,&batch.view);list->DrawInstanced(count,1,0,0);
    }
    transition(*list.Get(),atlasColor.Get(),D3D12_RESOURCE_STATE_RENDER_TARGET,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    transition(*list.Get(),atlasNormal.Get(),D3D12_RESOURCE_STATE_RENDER_TARGET,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    transition(*list.Get(),atlasDepth.Get(),D3D12_RESOURCE_STATE_DEPTH_WRITE,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
}

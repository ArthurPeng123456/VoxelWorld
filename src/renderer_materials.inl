// Included inside Dx12Renderer::Impl; resources follow the renderer's frame fence.
void createTerrainMaterials() {
    struct Source { unsigned width,height,depth;const std::vector<std::uint8_t>* bytes; };
    auto uploadTexture=[&](ComPtr<ID3D12Resource>& destination,const std::vector<Source>& sources,
                           unsigned width,unsigned height,unsigned depth,unsigned mipCount,bool volume,unsigned slot) {
        auto desc=buffer(width);desc.Dimension=volume?D3D12_RESOURCE_DIMENSION_TEXTURE3D:D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        desc.Height=height;desc.DepthOrArraySize=UINT16(depth);desc.MipLevels=UINT16(mipCount);
        desc.Format=pixelFormat;desc.Layout=D3D12_TEXTURE_LAYOUT_UNKNOWN;
        terrainMaterialBytes+=device->GetResourceAllocationInfo(0,1,&desc).SizeInBytes;
        const auto properties=heap(D3D12_HEAP_TYPE_DEFAULT);
        require(device->CreateCommittedResource(&properties,D3D12_HEAP_FLAG_NONE,&desc,D3D12_RESOURCE_STATE_COPY_DEST,
            nullptr,IID_PPV_ARGS(&destination)),"Create terrain material texture");
        std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> layouts(sources.size());UINT64 bytes=0;
        device->GetCopyableFootprints(&desc,0,UINT(sources.size()),0,layouts.data(),nullptr,nullptr,&bytes);
        ComPtr<ID3D12Resource> staging;const auto uploadHeap=heap(D3D12_HEAP_TYPE_UPLOAD);const auto uploadDesc=buffer(bytes);
        require(device->CreateCommittedResource(&uploadHeap,D3D12_HEAP_FLAG_NONE,&uploadDesc,D3D12_RESOURCE_STATE_GENERIC_READ,
            nullptr,IID_PPV_ARGS(&staging)),"Create material texture upload");
        void* data=nullptr;const D3D12_RANGE noReads{0,0};require(staging->Map(0,&noReads,&data),"Map material upload");
        for(std::size_t i=0;i<sources.size();++i)for(unsigned z=0;z<sources[i].depth;++z)for(unsigned y=0;y<sources[i].height;++y)
            std::memcpy(static_cast<std::uint8_t*>(data)+layouts[i].Offset+(SIZE_T(z)*sources[i].height+y)*layouts[i].Footprint.RowPitch,
                sources[i].bytes->data()+(SIZE_T(z)*sources[i].height+y)*sources[i].width*4,sources[i].width*4);
        staging->Unmap(0,nullptr);require(allocator->Reset(),"Reset material upload allocator");
        require(list->Reset(allocator.Get(),nullptr),"Reset material upload commands");
        for(UINT i=0;i<UINT(sources.size());++i) {
            D3D12_TEXTURE_COPY_LOCATION from{},to{};from.pResource=staging.Get();from.Type=D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
            from.PlacedFootprint=layouts[i];to.pResource=destination.Get();to.Type=D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;to.SubresourceIndex=i;
            list->CopyTextureRegion(&to,0,0,0,&from,nullptr);
        }
        transition(*list.Get(),destination.Get(),D3D12_RESOURCE_STATE_COPY_DEST,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        require(list->Close(),"Close material upload");ID3D12CommandList* commands[]{list.Get()};queue->ExecuteCommandLists(1,commands);submitted=true;wait();
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};view.Format=pixelFormat;view.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        view.ViewDimension=volume?D3D12_SRV_DIMENSION_TEXTURE3D:D3D12_SRV_DIMENSION_TEXTURE2DARRAY;
        if(volume)view.Texture3D.MipLevels=mipCount;
        else {view.Texture2DArray.MipLevels=mipCount;view.Texture2DArray.ArraySize=depth;}
        device->CreateShaderResourceView(destination.Get(),&view,shaderView(slot));
    };
    const auto legacy=makeTerrainMaterial(false),solid=makeTerrainMaterial(true);
    const auto library=makeSurfaceLibrary();
    for(unsigned channel=0;channel<2;++channel) {
        std::vector<Source> array;
        for(const auto& mip:legacy)array.push_back({mip.edge,mip.edge,1,channel?&mip.gradient:&mip.color});
        for(const auto& layer:library)for(const auto& mip:layer.mips)array.push_back({mip.edge,mip.edge,1,channel?&mip.gradient:&mip.color});
        uploadTexture(terrainMaterials[channel],array,legacy[0].edge,legacy[0].edge,surfaceLayerCount+1,unsigned(legacy.size()),false,18+channel);
        array.clear();for(const auto& mip:solid)array.push_back({mip.edge,mip.edge,mip.depth,channel?&mip.gradient:&mip.color});
        uploadTexture(terrainMaterials[2+channel],array,solid[0].edge,solid[0].edge,solid[0].depth,unsigned(solid.size()),true,20+channel);
    }
    std::vector<Source> array;
    for(const auto& layer:library)for(std::size_t level=0;level<layer.mips.size();++level)
        array.push_back({layer.mips[level].edge,layer.mips[level].edge,1,&layer.gaussian[level]});
    uploadTexture(surfaceGaussian,array,legacy[0].edge,legacy[0].edge,surfaceLayerCount,unsigned(legacy.size()),false,30);
    array.clear();for(const auto& layer:library)array.push_back({256,unsigned(layer.mips.size()),1,&layer.inverse});
    uploadTexture(surfaceInverse,array,256,unsigned(legacy.size()),surfaceLayerCount,1,false,31);
}
void prepareSurfaceEdits(const Camera& camera) {
    struct GpuEdit {float centerRadius[4],layerStrength[4];};
    const UINT64 bytes=std::max(UINT64(sizeof(GpuEdit)),UINT64(surfaceEdits.size())*sizeof(GpuEdit));
    if(bytes>surfaceEditCapacity) {
        surfaceEditCapacity=(bytes+65535)&~UINT64(65535);const auto properties=heap(D3D12_HEAP_TYPE_UPLOAD);const auto desc=buffer(surfaceEditCapacity);
        require(device->CreateCommittedResource(&properties,D3D12_HEAP_FLAG_NONE,&desc,D3D12_RESOURCE_STATE_GENERIC_READ,
            nullptr,IID_PPV_ARGS(surfaceEditBuffer.ReleaseAndGetAddressOf())),"Create material edit buffer");
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};view.ViewDimension=D3D12_SRV_DIMENSION_BUFFER;view.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        view.Buffer.NumElements=UINT(surfaceEditCapacity/sizeof(GpuEdit));view.Buffer.StructureByteStride=sizeof(GpuEdit);
        device->CreateShaderResourceView(surfaceEditBuffer.Get(),&view,shaderView(32));
    }
    void* data=nullptr;const D3D12_RANGE noReads{0,0};require(surfaceEditBuffer->Map(0,&noReads,&data),"Map material edits");
    auto* edits=static_cast<GpuEdit*>(data);
    const Vec eye=camera.eye-camera.planetCenter;
    for(std::size_t i=0;i<surfaceEdits.size();++i) {
        const auto& edit=surfaceEdits[i];const Vec relative=edit.center-eye;
        edits[i]={{float(relative.x),float(relative.y),float(relative.z),float(edit.radius)},
                  {float(edit.layer),float(edit.strength),0,0}};
    }
    surfaceEditBuffer->Unmap(0,nullptr);
}

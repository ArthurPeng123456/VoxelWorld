// Included inside Dx12Renderer::Impl; resources follow the renderer's frame fence.
void createTerrainMaterials() {
    for(int volume=0;volume<2;++volume) {
        const auto mips=makeTerrainMaterial(volume!=0);
        for(int channel=0;channel<2;++channel) {
            const auto slot=unsigned(volume*2+channel);
            auto desc=buffer(mips.front().edge);
            desc.Dimension=volume?D3D12_RESOURCE_DIMENSION_TEXTURE3D:D3D12_RESOURCE_DIMENSION_TEXTURE2D;
            desc.Height=mips.front().edge;desc.DepthOrArraySize=UINT16(mips.front().depth);
            desc.MipLevels=UINT16(mips.size());desc.Format=pixelFormat;desc.Layout=D3D12_TEXTURE_LAYOUT_UNKNOWN;
            terrainMaterialBytes+=device->GetResourceAllocationInfo(0,1,&desc).SizeInBytes;
            const auto properties=heap(D3D12_HEAP_TYPE_DEFAULT);
            require(device->CreateCommittedResource(&properties,D3D12_HEAP_FLAG_NONE,&desc,D3D12_RESOURCE_STATE_COPY_DEST,
                nullptr,IID_PPV_ARGS(&terrainMaterials[slot])),"Create terrain material texture");
            std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> layouts(mips.size());UINT64 bytes=0;
            device->GetCopyableFootprints(&desc,0,UINT(mips.size()),0,layouts.data(),nullptr,nullptr,&bytes);
            ComPtr<ID3D12Resource> staging;const auto uploadHeap=heap(D3D12_HEAP_TYPE_UPLOAD);const auto uploadDesc=buffer(bytes);
            require(device->CreateCommittedResource(&uploadHeap,D3D12_HEAP_FLAG_NONE,&uploadDesc,D3D12_RESOURCE_STATE_GENERIC_READ,
                nullptr,IID_PPV_ARGS(&staging)),"Create material texture upload");
            void* data=nullptr;const D3D12_RANGE noReads{0,0};require(staging->Map(0,&noReads,&data),"Map material upload");
            for(std::size_t i=0;i<mips.size();++i) {
                const auto& mip=mips[i];const auto& layout=layouts[i];const auto& source=channel?mip.gradient:mip.color;
                for(unsigned z=0;z<mip.depth;++z)for(unsigned y=0;y<mip.edge;++y)
                    std::memcpy(static_cast<std::uint8_t*>(data)+layout.Offset+(SIZE_T(z)*mip.edge+y)*layout.Footprint.RowPitch,
                        source.data()+(SIZE_T(z)*mip.edge+y)*mip.edge*4,mip.edge*4);
            }
            staging->Unmap(0,nullptr);require(allocator->Reset(),"Reset material upload allocator");
            require(list->Reset(allocator.Get(),nullptr),"Reset material upload commands");
            for(UINT i=0;i<UINT(mips.size());++i) {
                D3D12_TEXTURE_COPY_LOCATION from{},to{};from.pResource=staging.Get();from.Type=D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
                from.PlacedFootprint=layouts[i];to.pResource=terrainMaterials[slot].Get();to.Type=D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;to.SubresourceIndex=i;
                list->CopyTextureRegion(&to,0,0,0,&from,nullptr);
            }
            transition(*list.Get(),terrainMaterials[slot].Get(),D3D12_RESOURCE_STATE_COPY_DEST,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            require(list->Close(),"Close material upload");ID3D12CommandList* commands[]{list.Get()};queue->ExecuteCommandLists(1,commands);submitted=true;wait();
            D3D12_SHADER_RESOURCE_VIEW_DESC view{};view.Format=pixelFormat;view.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
            view.ViewDimension=volume?D3D12_SRV_DIMENSION_TEXTURE3D:D3D12_SRV_DIMENSION_TEXTURE2D;
            if(volume)view.Texture3D.MipLevels=UINT(mips.size());else view.Texture2D.MipLevels=UINT(mips.size());
            device->CreateShaderResourceView(terrainMaterials[slot].Get(),&view,shaderView(18+slot));
        }
    }
}

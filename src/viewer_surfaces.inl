// Native GPU comparisons for layered materials, spatial tiling, paint and LOD.
int captureSurfaces() {
    std::filesystem::create_directories(opts_.captures);
    SetWindowPos(window_,nullptr,0,0,1280,850,SWP_NOMOVE|SWP_NOZORDER);
    renderer_->setClipmapLines({});paused_=true;
    std::ofstream timing(opts_.captures/"surface-gpu.csv");
    timing<<"preset,scenario,gpu_frame_ms,material_ms,atlas_ms,graph_errors,pack_failures\n";
    auto capture=[&](const std::string& preset,const std::string& scenario,Camera view,const std::vector<Vertex>& objects=std::vector<Vertex>{}) {
        renderer_->resetTemporalHistory();
        for(int frame=0;frame<(view.settings.taaEnabled?48:12);++frame)renderer_->draw(view,objects);
        double total=0,material=0,atlas=0;
        for(int frame=0;frame<16;++frame){renderer_->draw(view,objects);const auto t=renderer_->materialGpuTiming();total+=t.totalMs;material+=t.materialMs;atlas+=t.atlasMs;}
        renderer_->draw(view,objects,opts_.captures/(preset+"-"+scenario+".bmp"),true);
        const auto t=renderer_->materialGpuTiming();
        if(renderer_->diagnostics().invalidValues || t.graphErrors || t.packFailures)throw std::runtime_error("Invalid layered surface GPU output: "+preset+"/"+scenario);
        timing<<preset<<','<<scenario<<','<<total/16<<','<<material/16<<','<<atlas/16<<','<<t.graphErrors<<','<<t.packFailures<<'\n';
    };
    for(const auto preset:terrainPresets) {
        const std::string label=name(preset);
        if(preset!=opts_.terrain){world_.reset();planet_=Planet(opts_.seed,preset);opts_.terrain=preset;rebuild();}
        renderer_->setMaterialEdits({});surface_=controlling_=true;freeView_=false;buildObjects();
        Camera terrain=camera();terrain.settings=opts_.render;terrain.terrain=preset;terrain.timeSeconds=0;
        terrain.settings.vsyncEnabled=false;terrain.settings.taaEnabled=false;
        terrain.settings.atmosphereEnabled=terrain.settings.cloudsEnabled=terrain.settings.shadowsEnabled=false;
        capture(label,"planet",terrain,objects_);
        auto orbital=terrain;orbital.eye=Vec{0,-2.5*planetRadius,0.4*planetRadius};
        orbital.forward=unit(Vec{}-orbital.eye);orbital.right=unit(cross(orbital.forward,{0,0,1}));orbital.up=cross(orbital.right,orbital.forward);
        capture(label,"planet-orbit",orbital,objects_);
        orbital.settings.surfaceDistanceLod=false;capture(label,"planet-orbit-unfiltered",orbital,objects_);
        const Vec origin{0,0,planetRadius+50};
        std::vector<Vertex> floor;Shape tile=sampleShape(3,{0,0,1});tile.size={1000,1000,0.1};
        appendBox(floor,tile,origin-Vec{0,0,0.1},color({0.5,0.18,0},0));renderer_->setTerrain(floor);
        Camera view=terrain;view.settings=RenderSettings{};view.settings.vsyncEnabled=false;
        view.settings.atmosphereEnabled=view.settings.cloudsEnabled=view.settings.shadowsEnabled=view.settings.taaEnabled=false;
        view.terrain=preset;view.eye=origin+Vec{0,-12,7};view.forward=unit(origin-view.eye);
        view.right=unit(cross(view.forward,{0,0,1}));view.up=cross(view.right,view.forward);view.nearPlane=0.05;view.farPlane=20*planetRadius;
        view.settings.surfaceMacroScale=8;
        capture(label,"layers",view);
        auto linear=view;linear.settings.surfaceHeightBlend=false;capture(label,"linear-blend",linear);
        auto single=view;single.settings.surfaceLayers=false;capture(label,"single-layer",single);
        auto macro=view;macro.settings.surfaceMacro=false;capture(label,"macro-off",macro);
        auto four=view;four.settings.surfaceLayerLimit=4;capture(label,"four-layers",four);
        for(unsigned layer=0;layer<surfaceLayerCount;++layer) {
            renderer_->setMaterialEdits({{origin,2000,layer,1}});capture(label,"material-"+std::to_string(layer),view);
        }
        renderer_->setMaterialEdits({});
        // Parallel receiver: a period is exactly 64 screen pixels in both axes.
        RECT rect{};GetClientRect(viewport_,&rect);
        Camera top=view;top.settings.surfaceLayers=top.settings.surfaceMacro=top.settings.surfaceDistanceLod=false;
        top.settings.surfaceHeightBlend=false;top.settings.materialContrast=2;
        top.eye=origin+Vec{0,0,double(rect.bottom)*1.92*top.settings.materialPeriodM/128};
        top.forward={0,0,-1};top.right={1,0,0};top.up={0,1,0};
        for(int mode=0;mode<3;++mode){top.settings.surfaceDetiling=mode;capture(label,detilingNames[mode],top);}
        for(int frame=0;frame<4;++frame)renderer_->draw(top,{},opts_.captures/(label+"-stable-"+std::to_string(frame)+".bmp"));
        // A cut exposes the same 3D material field; paint does not follow mesh IDs.
        view.eye=origin+Vec{0,-3,2.5};view.forward=unit(origin-view.eye);view.right=unit(cross(view.forward,{0,0,1}));view.up=cross(view.right,view.forward);
        renderer_->setTerrain(materialEditFixture(origin,false));capture(label,"cut-before",view);
        auto cut=materialEditFixture(origin,true);renderer_->setTerrain(cut);capture(label,"cut-after",view);
        renderer_->setMaterialEdits({{origin+Vec{0,0,-0.2},1.8,3,1}});capture(label,"paint",view);
        auto reordered=cut;
        for(std::size_t first=0,last=reordered.size()-3;first<last;first+=3,last-=3)
            for(std::size_t corner=0;corner<3;++corner)std::swap(reordered[first+corner],reordered[last+corner]);
        renderer_->setTerrain(reordered);capture(label,"paint-republished",view);
        const Vec translation{1e12,-1e12,1e12};auto moved=cut;for(auto& v:moved)v.position=v.position+translation;
        auto remote=view;remote.eye=remote.eye+translation;remote.planetCenter=translation;
        renderer_->setTerrain(moved);capture(label,"translated",remote);renderer_->setTerrain(cut);
        renderer_->setMaterialEdits({});capture(label,"paint-cleared",view);
        for(const auto atlas:{MaterialAtlas::Grid,MaterialAtlas::FastAtlas,MaterialAtlas::Tabi}) {
            auto cached=view;cached.settings.materialAtlas=atlas;cached.settings.materialAtlasResolution=1024;
            capture(label,"atlas-"+std::string(materialAtlasNames[int(atlas)]),cached);
        }
        renderer_->setTerrain(floor);view.eye=origin+Vec{0,-12,7};view.forward=unit(origin-view.eye);view.right=unit(cross(view.forward,{0,0,1}));view.up=cross(view.right,view.forward);
        for(double distance:{4.0,16.0,64.0,256.0}) {
            auto lod=view;lod.eye=origin+Vec{0,-distance,distance*0.6};lod.forward=unit(origin-lod.eye);lod.right=unit(cross(lod.forward,{0,0,1}));lod.up=cross(lod.right,lod.forward);
            capture(label,"lod-"+std::to_string(int(distance)),lod);
            if(distance==256){lod.settings.surfaceDistanceLod=false;capture(label,"lod-256-unfiltered",lod);}
        }
        for(const auto mode:{TerrainMaterial::Triplanar,TerrainMaterial::Stochastic,TerrainMaterial::Solid}) {
            auto test=view;test.settings.terrainMaterial=mode;test.settings.taaEnabled=mode==TerrainMaterial::Stochastic;
            capture(label,"projection-"+std::string(terrainMaterialNames[int(mode)]),test);
        }
    }
    return 0;
}

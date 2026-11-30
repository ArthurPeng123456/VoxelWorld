// Synthetic editable SDF fixture: a solid half-space with an optional sphere
// subtracted. This tests material/topology publication, not an interactive brush.
std::vector<Vertex> materialEditFixture(Vec origin,bool cut) {
    auto sdf=[=](Vec p){return std::max(p.z,cut?0.75-length(p-Vec{0,0,-0.25}):-100.0);};
    auto normal=[&](Vec p){const double h=0.001;return unit(Vec{
        sdf(p+Vec{h,0,0})-sdf(p-Vec{h,0,0}),sdf(p+Vec{0,h,0})-sdf(p-Vec{0,h,0}),
        sdf(p+Vec{0,0,h})-sdf(p-Vec{0,0,h})});};
    constexpr int tetrahedra[6][4]{{0,1,3,7},{0,3,2,7},{0,2,6,7},{0,6,4,7},{0,4,5,7},{0,5,1,7}};
    std::vector<Vertex> mesh;
    for(int z=0;z<16;++z)for(int y=0;y<32;++y)for(int x=0;x<32;++x) {
        Vec corners[8];double values[8];
        for(int c=0;c<8;++c){corners[c]={-2+(x+(c&1))*0.125,-2+(y+((c>>1)&1))*0.125,-1.25+(z+(c>>2))*0.1};values[c]=sdf(corners[c]);}
        for(const auto& tetra:tetrahedra) {
            std::vector<Vec> points;
            for(int a=0;a<4;++a)for(int b=a+1;b<4;++b) {
                const int i=tetra[a],j=tetra[b];if((values[i]<0)==(values[j]<0))continue;
                points.push_back(corners[i]+(corners[j]-corners[i])*(values[i]/(values[i]-values[j])));
            }
            if(points.size()<3)continue;
            Vec center{};for(auto p:points)center=center+p;center=center/double(points.size());
            const Vec n=normal(center),u=unit(points[0]-center),v=cross(n,u);
            std::sort(points.begin(),points.end(),[&](Vec a,Vec b){return std::atan2(dot(a-center,v),dot(a-center,u))<std::atan2(dot(b-center,v),dot(b-center,u));});
            for(std::size_t i=1;i+1<points.size();++i) {
                Vec a=points[0],b=points[i],c=points[i+1];if(dot(cross(b-a,c-a),n)<0)std::swap(b,c);
                for(auto p:{a,b,c})mesh.push_back(vertex(origin+p,normal(p),color({0.5,0.18,0},0)));
            }
        }
    }
    return mesh;
}
int captureMaterials() {
    std::filesystem::create_directories(opts_.captures);
    SetWindowPos(window_,nullptr,0,0,1280,850,SWP_NOMOVE|SWP_NOZORDER);
    surface_=controlling_=true;freeView_=false;paused_=true;
    renderer_->setClipmapLines({});buildObjects();
    Camera view=camera();view.timeSeconds=0;
    view.settings.vsyncEnabled=false;
    // Keep the historical projection/atlas benchmark as a stable reference;
    // the new layered pipeline has its own --capture-surfaces suite.
    view.settings.surfaceEnabled=false;
    view.settings.cloudsEnabled=view.settings.atmosphereEnabled=view.settings.shadowsEnabled=false;
    std::vector<MaterialAtlas> atlases;
    if(opts_.render.materialAtlas==MaterialAtlas::Off)atlases={MaterialAtlas::Off,MaterialAtlas::Grid,MaterialAtlas::FastAtlas,MaterialAtlas::Tabi};
    else atlases={opts_.render.materialAtlas};
    std::ofstream csv(opts_.captures/"material-gpu.csv");
    csv<<"scene,mode,atlas,frame,geometry_ms,atlas_ms,material_ms,lighting_ms,pipeline_ms,charts,atlas_scale,graph_errors,pack_failures,atlas_bytes,detail_bytes\n";
    unsigned scenarios=0;
    auto scenario=[&](const std::string& scene,Camera camera,const std::vector<Vertex>& objects,bool timed=true) {
        const auto stem="material-"+scene+"-"+terrainMaterialNames[int(camera.settings.terrainMaterial)]+"-"+materialAtlasNames[int(camera.settings.materialAtlas)];
        // Warm the GPU without the display limiter, then restart the temporal
        // sequence so every saved comparison uses exactly the same phases.
        if(timed) {
            const auto start=std::chrono::steady_clock::now();
            do{renderer_->draw(camera,objects);}while(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<0.25);
        }
        renderer_->resetTemporalHistory();
        for(int frame=0;frame<48;++frame)renderer_->draw(camera,objects);
        if(timed)for(int frame=0;frame<32;++frame) {
            renderer_->draw(camera,objects);const auto gpu=renderer_->materialGpuTiming();
            if(gpu.graphErrors||gpu.packFailures)throw std::runtime_error("Atlas construction/packing failed in "+stem);
            csv<<scene<<','<<terrainMaterialNames[int(camera.settings.terrainMaterial)]<<','
               <<materialAtlasNames[int(camera.settings.materialAtlas)]<<','<<frame<<','<<gpu.geometryMs<<','
               <<gpu.atlasMs<<','<<gpu.materialMs<<','<<gpu.lightingMs<<','<<gpu.frameMs<<','
               <<gpu.charts<<','<<gpu.atlasScale<<','<<gpu.graphErrors<<','<<gpu.packFailures<<','<<gpu.atlasBytes<<','<<gpu.materialBytes<<'\n';
        }
        renderer_->draw(camera,objects,opts_.captures/(stem+".bmp"),true);
        if(renderer_->diagnostics().invalidValues)throw std::runtime_error("Non-finite material output: "+stem);
        ++scenarios;
    };
    for(auto atlas:atlases)for(std::size_t mode=0;mode<terrainMaterialNames.size();++mode) {
        view.settings.materialAtlas=atlas;view.settings.terrainMaterial=TerrainMaterial(mode);
        scenario("mars",view,objects_);
    }
    const Vec origin{0,0,planetRadius+50};
    std::vector<Vertex> floor;
    Shape tile=sampleShape(3,{0,0,1});tile.size={10,10,0.1};
    appendBox(floor,tile,origin-Vec{0,0,0.1},color({0.5,0.18,0},0));
    renderer_->setTerrain(floor);
    view.eye=origin+Vec{0,-2.5,1.5};view.forward=unit(origin+Vec{0,0.5,0}-view.eye);
    view.right=unit(cross(view.forward,{0,0,1}));view.up=cross(view.right,view.forward);view.nearPlane=0.05;
    for(auto atlas:atlases)for(std::size_t mode=0;mode<terrainMaterialNames.size();++mode) {
        view.settings.materialAtlas=atlas;view.settings.terrainMaterial=TerrainMaterial(mode);
        scenario("plane",view,{});
        // Same material and camera, consecutive temporal phases after warmup.
        for(int phase=0;phase<4;++phase)renderer_->draw(view,{},opts_.captures/("stable-"+
            std::string(terrainMaterialNames[mode])+"-"+materialAtlasNames[int(atlas)]+"-"+std::to_string(phase)+".bmp"));
    }
    Camera noTaa=view;noTaa.settings.taaEnabled=false;noTaa.settings.materialAtlas=MaterialAtlas::Off;
    for(auto mode:{TerrainMaterial::Triplanar,TerrainMaterial::Stochastic}) {
        noTaa.settings.terrainMaterial=mode;scenario("taa-off",noTaa,{},false);
    }
    view.settings.terrainMaterial=TerrainMaterial::Solid;
    for(auto atlas:atlases) {
        view.settings.materialAtlas=atlas;
        for(double distance:{4.0,16.0,64.0,256.0}) {
            Camera lod=view;lod.eye=origin+Vec{0,-distance,distance*0.6};lod.forward=unit(origin-lod.eye);
            lod.right=unit(cross(lod.forward,{0,0,1}));lod.up=cross(lod.right,lod.forward);
            scenario("lod-"+std::to_string(int(distance)),lod,{},false);
        }
    }
    view.eye=origin+Vec{0,-2.5,2};view.forward=unit(origin-view.eye);view.right=unit(cross(view.forward,{0,0,1}));view.up=cross(view.right,view.forward);
    for(bool cut:{false,true}) {
        const auto mesh=materialEditFixture(origin,cut);renderer_->setTerrain(mesh);
        for(auto atlas:atlases) {
            view.settings.materialAtlas=atlas;view.settings.terrainMaterial=TerrainMaterial::Solid;
            scenario(cut?"edit-after":"edit-before",view,{},false);
            if(cut)for(auto mode:{TerrainMaterial::Legacy,TerrainMaterial::Triplanar,TerrainMaterial::Biplanar,TerrainMaterial::Stochastic}) {
                view.settings.terrainMaterial=mode;scenario("edit-after",view,{},false);
                if(mode==TerrainMaterial::Stochastic)for(int phase=0;phase<4;++phase)
                    renderer_->draw(view,{},opts_.captures/("curved-stochastic-"+std::string(materialAtlasNames[int(atlas)])+"-"+std::to_string(phase)+".bmp"));
            }
            view.settings.terrainMaterial=TerrainMaterial::Solid;
            if(cut) {
                const Vec translation{1e12,-1e12,1e12};auto translated=mesh;
                for(auto& v:translated)v.position=v.position+translation;
                Camera remote=view;remote.eye=remote.eye+translation;remote.planetCenter=translation;
                renderer_->setTerrain(translated);scenario("edit-translated",remote,{},false);renderer_->setTerrain(mesh);
            }
        }
    }
    std::ofstream report(opts_.captures/"material-validation.txt");
    report<<"renderer="<<(renderer_->isWarp()?"WARP":"hardware")<<"\nmaterial_modes=5\natlas_modes="<<atlases.size()
        <<"\nscenarios="<<scenarios<<"\ndynamic_sdf_cut_fixture=passed\nlarge_translation_m=1e12\n"
        <<"timing_scope=gbuffer_to_tonemap_excludes_csm_uploads_present\n"
        <<"vsync=off\ngpu_warmup_seconds=0.25\n"
        <<"material_ms=atlas_bake_plus_resolve_or_direct_material\n";
    return 0;
}

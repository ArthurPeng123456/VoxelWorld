// Rolled, low-altitude horizon regression, including the user's reported position.
int captureCloudGrazing() {
    std::filesystem::create_directories(opts_.captures);
    SetWindowPos(window_,nullptr,0,0,1280,900,SWP_NOMOVE|SWP_NOZORDER);
    renderer_->setClipmapLines({});paused_=true;opts_.render.freeCameraGroundGuard=false;
    const Vec eye{4678896.846,-3874562.075,1920078.908},radial=unit(eye);
    const auto basis=frameAt(radial);
    flight_.reset(eye,basis[0],radial);freeView_=true;updateTerrain(true);
    std::ofstream report(opts_.captures/"grazing-position.txt");
    report<<"camera_altitude_m="<<length(eye)-planetRadius<<"\nterrain_altitude_m="<<planet_.sampleSurface(radial,1).elevation<<'\n';
    for(int bearing=0;bearing<4;++bearing) {
        Camera view=camera();view.eye=eye;view.timeSeconds=0;view.settings.vsyncEnabled=false;view.settings.shadowsEnabled=false;
        view.settings.taaEnabled=false;
        const double angle=bearing*pi*0.5;
        view.forward=unit(basis[0]*std::cos(angle)+basis[1]*std::sin(angle)+radial*0.02);
        const Vec right=unit(cross(view.forward,radial)),up=cross(right,view.forward);
        const double roll=0.96;view.right=right*std::cos(roll)+up*std::sin(roll);view.up=cross(view.right,view.forward);
        const auto capture=[&](const std::string& name,Camera camera) {
            renderer_->resetTemporalHistory();
            for(int frame=0;frame<(camera.settings.taaEnabled?48:1);++frame)renderer_->draw(camera,{});
            renderer_->draw(camera,{},opts_.captures/("grazing-"+std::to_string(bearing)+"-"+name+".bmp"),true);
        };
        capture("on",view);
        auto clear=view;clear.settings.cloudsEnabled=false;capture("off",clear);
        auto noAir=view;noAir.settings.atmosphereEnabled=false;capture("no-air",noAir);
        auto high=view;high.settings.cloudSteps=96;capture("high",high);
        auto temporal=view;temporal.settings.taaEnabled=true;capture("temporal",temporal);
        view.settings.cloudCoverage=0.85;capture("dense",view);
        const double rawAgl=length(eye)-cameraTerrainRadius(eye);
        flight_.reset(eye,view.forward,view.up);
        opts_.render.freeCameraGroundGuard=false;
        if(constrainFreeCamera() || length(flight_.position()-eye)>1e-9)throw std::runtime_error("Underground inspection mode moved the camera");
        key(VK_F4,true);
        const Vec corrected=flight_.position();
        const double correctedAgl=length(corrected)-cameraTerrainRadius(corrected);
        if(correctedAgl<opts_.render.cameraClearanceM-1e-6 || length(flight_.forward()-view.forward)>1e-12 || length(flight_.up()-view.up)>1e-12)
            throw std::runtime_error("Camera ground correction lost clearance or orientation");
        auto safe=view;safe.eye=corrected;capture("guarded",safe);
        auto safeOff=safe;safeOff.settings.cloudsEnabled=false;capture("guarded-off",safeOff);
        auto taa=safe;taa.settings.taaEnabled=true;capture("guarded-temporal",taa);
        const auto cloudPixels=renderer_->diagnostics().cloudPixels;
        const Vec start=radial*(planetRadius+planet_.elevationRange().upper+1000);
        flight_.setPosition(eye);resolveFreeCameraMovement(start);
        const double sweepAgl=length(flight_.position())-cameraTerrainRadius(flight_.position());
        if(sweepAgl<opts_.render.cameraClearanceM-1e-6)throw std::runtime_error("Camera segment crossed loaded terrain");
        const Vec wholePlanetStart=radial*(planetRadius+planet_.elevationRange().upper+10000);
        flight_.setPosition(wholePlanetStart*-1);resolveFreeCameraMovement(wholePlanetStart);
        if(dot(flight_.position(),radial)<0 || length(flight_.position())-cameraTerrainRadius(flight_.position())<opts_.render.cameraClearanceM-1e-6)
            throw std::runtime_error("Fast free camera tunneled through the planet");
        report<<"bearing_"<<bearing<<"_raw_agl_m="<<rawAgl<<"\nbearing_"<<bearing<<"_corrected_agl_m="<<correctedAgl
              <<"\nbearing_"<<bearing<<"_sweep_agl_m="<<sweepAgl<<"\nbearing_"<<bearing<<"_guarded_cloud_pixels="<<cloudPixels<<'\n';
        opts_.render.freeCameraGroundGuard=false;
    }
    return 0;
}

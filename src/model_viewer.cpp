#include "dx12_renderer.hpp"
#include "ecology_mesh.hpp"

#include <commctrl.h>
#include <commdlg.h>
#include <shellapi.h>
#include <windowsx.h>

#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace voxel {
namespace {

constexpr Vec origin{0,0,planetRadius};
constexpr double pi=3.141592653589793;
enum class View { Source, Surface, Slice };
enum Control : int { Open=1, Asset, Mode, VisualLod, VoxelLod, Finest, Coarsest, Apply, Axis, Slice, Wind };

constexpr std::array species{
    PlantKind::Broadleaf,PlantKind::Birch,PlantKind::Pine,PlantKind::Maple,PlantKind::Willow,
    PlantKind::Shrub,PlantKind::DryScrub,PlantKind::BerryShrub,PlantKind::Fern,
    PlantKind::Boulder,PlantKind::Shale,PlantKind::Pebbles
};
constexpr std::array names{
    L"Broadleaf",L"Birch",L"Pine",L"Maple",L"Willow",L"Shrub",L"Dry scrub",L"Berry shrub",L"Fern",
    L"Boulder",L"Shale",L"Pebbles"
};

struct Request {
    PlantKind kind{PlantKind::Broadleaf};
    std::filesystem::path file;
    double finest{.0625},coarsest{.25};
    unsigned lod{};
    bool sameAsset(const Request& other) const {
        return kind==other.kind && file==other.file && finest==other.finest && coarsest==other.coarsest;
    }
    bool operator==(const Request& other) const { return sameAsset(other) && lod==other.lod; }
};

struct Preview {
    Request request;
    std::shared_ptr<const ModelAsset> asset;
    std::shared_ptr<const ModelVoxelLod> voxels;
    Box bounds;
    std::array<std::size_t,ecologyTiers> triangles{};
    std::array<unsigned,ecologyTiers> levels{};
};

std::uint32_t rgb(unsigned r,unsigned g,unsigned b) { return r|(g<<8)|(b<<16)|(254u<<24); }

void addTriangle(std::vector<Vertex>& output,const Triangle& triangle,std::uint32_t color) {
    const auto& [a,b,c]=triangle.vertices;
    const Vec normal=unit(cross(b-a,c-a));
    for (const auto point : triangle.vertices) output.push_back({point+origin,normal,color});
}

Preview buildPreview(Request request,const std::optional<Preview>& cached) {
    Preview result{};
    if (cached && request.sameAsset(cached->request)) result=*cached;
    else {
        result.asset=request.file.empty()?makeEcologyCollisionAsset(request.kind,request.finest,request.coarsest):
            ModelAsset::loadObj(request.file,request.finest,request.coarsest);
        result.bounds=result.asset->bounds();
        if (request.file.empty()) for (unsigned tier=0;tier<ecologyTiers;++tier) {
            const auto mesh=makeEcologyMesh(request.kind,tier);
            result.triangles[tier]=mesh.vertices.size()/3;
            for (const auto& p : mesh.pivots) result.levels[tier]=std::max(p.level,result.levels[tier]);
            if (tier==0) for (const auto& v : mesh.vertices) {
                const Vec p{v.position[0],v.position[1],v.position[2]};
                result.bounds.lo=min(result.bounds.lo,p);
                result.bounds.hi=max(result.bounds.hi,p);
            }
        } else result.triangles[0]=result.asset->sourceTriangles().size();
    }
    result.request=std::move(request);
    result.voxels=result.asset->voxelLod(std::ldexp(result.request.finest,int(result.request.lod)));
    return result;
}

std::vector<Vertex> surfaceVertices(const ModelVoxelLod& lod) {
    std::vector<Vertex> result;
    for (const auto& brick : lod.bricks) {
        if (!brick.meshEmpty()) {
            for (const auto triangle : brick.triangles()) addTriangle(result,triangle,rgb(56,173,198));
        } else if (brick.surfaceBounds) {
            Chunk scratch{};
            scratch.cells=brick.cells;
            scratch.box=brick.box;
            scratch.spacing=brick.spacing;
            scratch.field=brick.field;
            meshChunk(scratch,false);
            for (const auto& triangle : scratch.mesh) addTriangle(result,triangle,rgb(56,173,198));
        }
    }
    return result;
}

std::vector<Vertex> sliceVertices(const ModelVoxelLod& lod,int axis,double plane) {
    std::vector<Vertex> result;
    const int u=(axis+1)%3,v=(axis+2)%3;
    for (const auto& brick : lod.bricks) {
        if (plane<brick.box.lo[axis] || plane>=brick.box.hi[axis]) continue;
        Key slot{};
        slot[axis]=std::clamp(int((plane-brick.box.lo[axis])/brick.spacing),0,brick.cells-1);
        for (int y=0;y<brick.cells;++y) for (int x=0;x<brick.cells;++x) {
            slot[u]=x;
            slot[v]=y;
            const auto cell=brick.cell(slot);
            if (cell.minimum()>0) continue;
            Vec a=cell.origin,b=a,c=a,d=a;
            a[axis]=b[axis]=c[axis]=d[axis]=plane;
            b[u]+=brick.spacing;
            c[u]+=brick.spacing;
            c[v]+=brick.spacing;
            d[v]+=brick.spacing;
            const auto color=cell.maximum()>=0?rgb(237,163,68):((x^y)&1)?rgb(48,116,147):rgb(62,142,167);
            addTriangle(result,{{a,b,c}},color);
            addTriangle(result,{{a,c,d}},color);
        }
    }
    return result;
}

class ModelViewer {
public:
    ModelViewer(HINSTANCE instance,int show,bool warp,std::filesystem::path file,std::filesystem::path captures)
        : captures_(std::move(captures)) {
        INITCOMMONCONTROLSEX common{sizeof(common),ICC_BAR_CLASSES};
        InitCommonControlsEx(&common);
        registerWindow(instance,L"VoxelModelViewer",windowProc);
        registerWindow(instance,L"VoxelModelViewport",viewProc);
        window_=CreateWindowExW(0,L"VoxelModelViewer",L"VoxelWorld | Model Viewer",
            WS_OVERLAPPEDWINDOW,CW_USEDEFAULT,CW_USEDEFAULT,1180,795,nullptr,nullptr,instance,this);
        if (!window_) throw std::runtime_error("Could not create model viewer window");
        viewport_=CreateWindowExW(0,L"VoxelModelViewport",nullptr,WS_CHILD|WS_VISIBLE,
            0,0,100,100,window_,nullptr,instance,this);
        if (!viewport_) throw std::runtime_error("Could not create model viewport");
        makeControls();
        layout();
        ShowWindow(window_,show);
        UpdateWindow(window_);
        renderer_=std::make_unique<Dx12Renderer>(viewport_,warp,!captures_.empty(),Dx12Renderer::Mode::Studio);
        if (file.empty()) chooseBuiltin(0);
        else chooseFile(std::move(file));
    }

    ~ModelViewer() {
        if (job_.valid()) job_.wait();
        renderer_.reset();
        if (window_) DestroyWindow(window_);
    }

    int run() {
        if (!captures_.empty()) return capture();
        while (!closed_) {
            MSG msg{};
            while (PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)) {
                if (msg.message==WM_QUIT) return int(msg.wParam);
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
            if (closed_) break;
            poll();
            if (!IsIconic(window_) && (dirty_ || animated())) draw();
            else MsgWaitForMultipleObjectsEx(0,nullptr,job_.valid()?15:INFINITE,QS_ALLINPUT,MWMO_INPUTAVAILABLE);
        }
        return 0;
    }

private:
    static void registerWindow(HINSTANCE instance,const wchar_t* name,WNDPROC proc) {
        WNDCLASSW wc{};
        wc.hInstance=instance;
        wc.lpfnWndProc=proc;
        wc.lpszClassName=name;
        wc.hCursor=LoadCursorW(nullptr,IDC_ARROW);
        wc.hbrBackground=GetSysColorBrush(COLOR_BTNFACE);
        if (!RegisterClassW(&wc)) throw std::runtime_error("Could not register model viewer window");
    }

    HWND control(const wchar_t* type,const wchar_t* label,DWORD style,int id,int x,int y,int w,int h) {
        HWND item=CreateWindowExW(0,type,label,style|WS_CHILD|WS_VISIBLE,x,y,w,h,window_,
            id?reinterpret_cast<HMENU>(INT_PTR(id)):nullptr,GetModuleHandleW(nullptr),nullptr);
        SendMessageW(item,WM_SETFONT,WPARAM(GetStockObject(DEFAULT_GUI_FONT)),TRUE);
        if (id) controls_[std::size_t(id)]=item;
        return item;
    }

    void label(const wchar_t* text,int x,int y,int w) { control(L"STATIC",text,0,0,x,y,w,20); }

    template<class Entries>
    void combo(int id,const Entries& entries,int x,int y,int w) {
        const auto box=control(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_TABSTOP|WS_VSCROLL,id,x,y,w,345);
        for (const auto entry : entries) SendMessageW(box,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(entry));
        select(id,0);
    }

    void makeControls() {
        control(L"BUTTON",L"Open OBJ...",WS_TABSTOP,Open,10,8,91,26);
        combo(Asset,names,108,8,160);
        combo(Mode,std::array{L"Source mesh",L"Voxel surface",L"Voxel slice"},277,8,127);
        label(L"Mesh LOD",419,13,65);
        combo(VisualLod,std::array{L"0",L"1",L"2"},486,8,61);
        label(L"Voxel LOD",564,13,66);
        combo(VoxelLod,std::array{L"0",L"1",L"2"},634,8,69);
        control(L"BUTTON",L"Wind",BS_AUTOCHECKBOX|WS_TABSTOP,Wind,722,8,77,26);
        SendMessageW(controls_[Wind],BM_SETCHECK,BST_CHECKED,0);
        label(L"Finest (m)",10,48,58);
        control(L"EDIT",L".0625",WS_BORDER|ES_AUTOHSCROLL|WS_TABSTOP,Finest,70,43,75,25);
        label(L"Coarsest (m)",157,48,76);
        control(L"EDIT",L".25",WS_BORDER|ES_AUTOHSCROLL|WS_TABSTOP,Coarsest,239,43,75,25);
        control(L"BUTTON",L"Apply",WS_TABSTOP,Apply,326,43,76,24);
        label(L"Slice",419,48,43);
        combo(Axis,std::array{L"X",L"Y",L"Z"},464,43,57);
        select(Axis,2);
        HWND slider=control(TRACKBAR_CLASSW,L"",TBS_NOTICKS|WS_TABSTOP,Slice,530,43,188,27);
        SendMessageW(slider,TBM_SETRANGE,TRUE,MAKELPARAM(0,1000));
        SendMessageW(slider,TBM_SETPOS,TRUE,420);
        label(L"Drag to orbit   |   Wheel to zoom",740,48,230);
        status_=control(L"STATIC",L"Initializing graphics...",SS_LEFT,0,9,0,1000,34);
    }

    void layout() {
        if (!viewport_) return;
        RECT rect{};
        GetClientRect(window_,&rect);
        MoveWindow(viewport_,0,78,rect.right,std::max(1L,rect.bottom-117),TRUE);
        if (status_) MoveWindow(status_,9,std::max(78L,rect.bottom-34),std::max(10L,rect.right-18),30,TRUE);
        dirty_=true;
    }

    int choice(int id) const { return int(SendMessageW(controls_[id],CB_GETCURSEL,0,0)); }
    void select(int id,int i) { SendMessageW(controls_[id],CB_SETCURSEL,WPARAM(i),0); }
    void status(const std::wstring& value) { SetWindowTextW(status_,value.c_str()); }

    void setSpacings(double finest,double coarsest) {
        std::wostringstream a,b;
        a<<std::setprecision(9)<<finest;
        b<<std::setprecision(9)<<coarsest;
        SetWindowTextW(controls_[Finest],a.str().c_str());
        SetWindowTextW(controls_[Coarsest],b.str().c_str());
    }

    void chooseBuiltin(unsigned i) {
        if (i>=species.size()) return;
        wanted_.kind=species[i];
        wanted_.file.clear();
        const auto kind=wanted_.kind;
        const double spacing=ecologyTree(kind)?.0625:ecologyRock(kind)?.03125:.015625;
        select(Asset,int(i));
        wanted_.lod=0;
        setSpacings(spacing,spacing*4);
        apply();
    }

    void chooseFile(std::filesystem::path file) {
        wanted_.file=std::move(file);
        wanted_.lod=0;
        select(Asset,-1);
        setSpacings(.125,.5);
        apply();
    }

    void openFile() {
        wchar_t path[4096]{};
        OPENFILENAMEW dialog{};
        dialog.lStructSize=sizeof(dialog);
        dialog.hwndOwner=window_;
        dialog.lpstrFilter=L"Closed OBJ meshes (*.obj)\0*.obj\0\0";
        dialog.lpstrFile=path;
        dialog.nMaxFile=DWORD(std::size(path));
        dialog.Flags=OFN_FILEMUSTEXIST|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR;
        if (GetOpenFileNameW(&dialog)) chooseFile(path);
    }

    void apply() {
        const auto number=[&](int id) {
            wchar_t text[96]{};
            GetWindowTextW(controls_[id],text,int(std::size(text)));
            std::size_t read{};
            const double value=std::stod(text,&read);
            if (read!=std::wstring(text).find_last_not_of(L" \t")+1 || !std::isfinite(value))
                throw std::invalid_argument("Enter voxel spacings in meters");
            return value;
        };
        const double finest=number(Finest), coarsest=number(Coarsest);
        if (!(finest>=.001 && coarsest>=finest && coarsest<=64))
            throw std::invalid_argument("Voxel spacing must be 0.001 to 64 m, finest <= coarsest");
        wanted_.finest=finest;
        wanted_.coarsest=coarsest;
        int count=1;
        for (double step=finest;step*2<=coarsest;step*=2) ++count;
        wanted_.lod=std::min(wanted_.lod,unsigned(count-1));
        SendMessageW(controls_[VoxelLod],CB_RESETCONTENT,0,0);
        for (int i=0;i<count;++i) {
            std::wostringstream item;
            item<<i<<L"  ("<<std::setprecision(5)<<std::ldexp(finest,i)<<L" m)";
            SendMessageW(controls_[VoxelLod],CB_ADDSTRING,0,reinterpret_cast<LPARAM>(item.str().c_str()));
        }
        select(VoxelLod,int(wanted_.lod));
        request();
    }

    void request() {
        if (job_.valid()) return;
        status(L"Building HashDAG voxel LOD...");
        running_=wanted_;
        job_=std::async(std::launch::async,buildPreview,running_,preview_);
    }

    void poll() {
        if (!job_.valid() || job_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        try {
            auto result=job_.get();
            if (!(running_==wanted_)) { request(); return; }
            const bool changed=!preview_ || preview_->request.file!=result.request.file ||
                preview_->request.kind!=result.request.kind;
            preview_=std::move(result);
            if (changed) {
                distance_=std::max(.08,length(preview_->bounds.hi-preview_->bounds.lo)*.98);
                azimuth_=.71;
                elevation_=.28;
            }
            uploadView();
        } catch (const std::exception& error) {
            if (!(running_==wanted_)) { request(); return; }
            const std::string msg=error.what();
            status(std::wstring(msg.begin(),msg.end()));
            failure_=msg;
        }
    }

    bool builtinSource() const { return preview_ && view_==View::Source && preview_->request.file.empty(); }
    bool animated() const { return builtinSource() && (SendMessageW(controls_[Wind],BM_GETCHECK,0,0)==BST_CHECKED); }

    void uploadView() {
        if (!preview_) return;
        view_=View(choice(Mode));
        renderer_->setClipmapLines({});
        if (builtinSource()) {
            renderer_->clearTerrain();
            EcologySnapshot snapshot;
            EcologyGpuInstance sample{};
            sample.hi[2]=float(planetRadius);
            sample.up[2]=sample.scale=sample.from=sample.to=1;
            sample.kind=unsigned(preview_->request.kind);
            sample.shade=ecologyRock(preview_->request.kind)?float(144u|(55u<<8)|(202u<<16)):1.0f;
            snapshot.instances.push_back(sample);
            snapshot.counts[sample.kind]=1;
            renderer_->setEcology(&snapshot);
        } else {
            renderer_->setEcology(nullptr);
            std::vector<Vertex> vertices;
            if (view_==View::Source) {
                for (const auto& triangle : preview_->asset->sourceTriangles())
                    addTriangle(vertices,triangle,rgb(175,188,205));
            } else if (view_==View::Surface) vertices=surfaceVertices(*preview_->voxels);
            else {
                const int axis=choice(Axis);
                const auto fraction=double(SendMessageW(controls_[Slice],TBM_GETPOS,0,0))/1000;
                const auto& box=preview_->asset->bounds();
                const double plane=box.lo[axis]+(box.hi[axis]-box.lo[axis])*fraction;
                vertices=sliceVertices(*preview_->voxels,axis,plane);
            }
            renderer_->setTerrain(vertices);
            previewTriangles_=vertices.size()/3;
        }
        updateStatus();
        dirty_=true;
    }

    void updateStatus() {
        if (!preview_) return;
        const auto& p=*preview_;
        const bool imported=!p.request.file.empty();
        const auto name=std::find(species.begin(),species.end(),p.request.kind)-species.begin();
        const auto tier=unsigned(choice(VisualLod));
        std::wostringstream message;
        message<<(imported?p.request.file.filename().wstring():names[std::size_t(name)])
               <<L"   |   Voxel LOD "<<p.request.lod<<L"   |   Effective spacing "<<std::setprecision(6)
               <<p.voxels->spacing<<L" m   |   "<<p.voxels->bricks.size()<<L" bricks   |   "
               <<std::fixed<<std::setprecision(2)<<p.voxels->bytes()/1048576.0<<L" MiB";
        message<<L"\r\n"<<(builtinSource()?p.triangles[tier]:previewTriangles_)<<L" triangles";
        if (builtinSource()) message<<L"   |   "<<p.levels[tier]<<L" GPU wind levels";
        if (view_==View::Slice) message<<L"   |   Blue: solid   |   Amber: surface cells";
        status(message.str());
    }

    void draw(const std::filesystem::path& file={},std::optional<float> time={}) {
        Camera camera{};
        const Vec target=preview_?preview_->bounds.center():Vec{0,0,2};
        const Vec direction{std::cos(elevation_)*std::cos(azimuth_),std::cos(elevation_)*std::sin(azimuth_),
                            std::sin(elevation_)};
        camera.eye=origin+target+direction*distance_;
        camera.forward=direction*-1;
        camera.right=unit(cross(camera.forward,{0,0,1}));
        camera.up=cross(camera.right,camera.forward);
        camera.nearPlane=std::max(.002,distance_*.002);
        camera.farPlane=std::max(100.0,distance_*3);
        camera.settings.shadowsEnabled=false;
        camera.settings.atmosphereEnabled=false;
        camera.settings.cloudsEnabled=false;
        camera.settings.taaEnabled=animated();
        camera.settings.ecologyWind=animated();
        camera.settings.ecologyValleyFog=false;
        camera.sunDirection=unit(Vec{.33,.46,.83});
        camera.foliageTime=time;
        if (builtinSource()) {
            camera.terrain=TerrainPreset::Ecology;
            camera.ecologyPreviewLod=unsigned(choice(VisualLod));
        }
        renderer_->draw(camera,{},file,!file.empty());
        dirty_=false;
    }

    void waitForPreview() {
        failure_.clear();
        while (job_.valid()) { job_.wait(); poll(); }
        if (!preview_ || !failure_.empty()) throw std::runtime_error(failure_.empty()?"No model for capture":failure_);
    }

    int capture() {
        std::filesystem::create_directories(captures_);
        std::ofstream report(captures_/"models.csv");
        report<<"asset,view,triangles,pivot_levels,spacing_m,bricks,voxel_bytes,moving_pixels,invalid_gpu_values\n";
        const auto image=[&](const std::string& asset,const std::string& label,std::optional<float> time={}) {
            draw(captures_/(asset+"-"+label+".bmp"),time);
            const auto tier=unsigned(choice(VisualLod));
            const auto diag=renderer_->diagnostics();
            report<<asset<<','<<label<<','<<(builtinSource()?preview_->triangles[tier]:previewTriangles_)<<','
                  <<(builtinSource()?preview_->levels[tier]:0)<<','<<preview_->voxels->spacing<<','
                  <<preview_->voxels->bricks.size()<<','<<preview_->voxels->bytes()<<','<<diag.movingObjectPixels<<','<<diag.invalidValues<<'\n';
            if (diag.invalidValues) throw std::runtime_error("Invalid GPU values in model preview");
        };
        waitForPreview();
        if (!wanted_.file.empty()) image("import","source");
        else for (const auto i : {0u,2u,7u,9u}) {
            chooseBuiltin(i);
            waitForPreview();
            select(Mode,int(View::Source));
            select(VisualLod,0);
            uploadView();
            const std::string asset=i==0?"broadleaf":i==2?"pine":i==7?"berry-shrub":"boulder";
            draw({},0.0f);
            image(asset,"source",.7f);
            if (i==0) {
                if (preview_->levels[0]!=4 || renderer_->diagnostics().movingObjectPixels==0)
                    throw std::runtime_error("Four-level animated tree did not produce wind motion");
                select(VisualLod,1);
                image(asset,"render-lod1",.7f);
            }
            select(Mode,int(View::Surface));
            uploadView();
            image(asset,"voxel-lod0");
            if (i==0 || i==9) {
                wanted_.lod=2;
                select(VoxelLod,2);
                request();
                waitForPreview();
                image(asset,"voxel-lod2");
                select(Mode,int(View::Slice));
                uploadView();
                image(asset,"slice");
            }
        }
        if (!wanted_.file.empty()) {
            select(Mode,int(View::Surface));
            uploadView();
            image("import","voxel-lod0");
            setSpacings(.25,1);
            apply();
            waitForPreview();
            if (preview_->voxels->spacing!=.25) throw std::runtime_error("Applying a new voxel spacing did not rebuild the preview");
            image("import","voxel-rebuilt");
        }
        return 0;
    }

    void command(int id,int notification) {
        if (!renderer_) return;
        switch (id) {
        case Open: openFile(); break;
        case Asset: if (notification==CBN_SELCHANGE) chooseBuiltin(unsigned(choice(Asset))); break;
        case Mode: if (notification==CBN_SELCHANGE) uploadView(); break;
        case VoxelLod:
            if (notification==CBN_SELCHANGE) { wanted_.lod=unsigned(choice(VoxelLod)); request(); }
            break;
        case VisualLod: updateStatus(); dirty_=true; break;
        case Axis: if (view_==View::Slice) uploadView(); break;
        case Apply: apply(); break;
        case Wind: renderer_->resetTemporalHistory(); dirty_=true; break;
        }
    }

    static ModelViewer* attach(HWND window,UINT msg,LPARAM l) {
        if (msg==WM_NCCREATE)
            SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(
                reinterpret_cast<CREATESTRUCTW*>(l)->lpCreateParams));
        return reinterpret_cast<ModelViewer*>(GetWindowLongPtrW(window,GWLP_USERDATA));
    }

    static LRESULT CALLBACK windowProc(HWND window,UINT msg,WPARAM w,LPARAM l) {
        auto* app=attach(window,msg,l);
        if (!app) return DefWindowProcW(window,msg,w,l);
        try {
            switch (msg) {
            case WM_SIZE: app->layout(); return 0;
            case WM_COMMAND: app->command(LOWORD(w),HIWORD(w)); return 0;
            case WM_HSCROLL:
                if (app->view_==View::Slice && LOWORD(w)!=TB_THUMBTRACK) app->uploadView();
                return 0;
            case WM_GETMINMAXINFO:
                reinterpret_cast<MINMAXINFO*>(l)->ptMinTrackSize={850,460}; return 0;
            case WM_CLOSE: app->closed_=true; return 0;
            case WM_DESTROY: PostQuitMessage(0); return 0;
            }
        } catch (const std::exception& error) {
            const std::string msgText=error.what();
            app->status(std::wstring(msgText.begin(),msgText.end()));
            return 0;
        }
        return DefWindowProcW(window,msg,w,l);
    }

    static LRESULT CALLBACK viewProc(HWND window,UINT msg,WPARAM w,LPARAM l) {
        auto* app=attach(window,msg,l);
        if (!app) return DefWindowProcW(window,msg,w,l);
        const POINT point{GET_X_LPARAM(l),GET_Y_LPARAM(l)};
        switch (msg) {
        case WM_ERASEBKGND: return 1;
        case WM_PAINT: {
            PAINTSTRUCT paint{};
            BeginPaint(window,&paint);
            EndPaint(window,&paint);
            app->dirty_=true;
            return 0;
        }
        case WM_LBUTTONDOWN: app->mouse_=point; SetCapture(window); return 0;
        case WM_LBUTTONUP: if (GetCapture()==window) ReleaseCapture(); return 0;
        case WM_MOUSEMOVE:
            if (GetCapture()==window) {
                app->azimuth_=std::remainder(app->azimuth_+(point.x-app->mouse_.x)*.008,2*pi);
                app->elevation_=std::clamp(app->elevation_+(point.y-app->mouse_.y)*.008,-1.48,1.48);
                app->mouse_=point;
                app->dirty_=true;
            }
            return 0;
        case WM_MOUSEWHEEL:
            app->distance_=std::clamp(app->distance_*std::pow(.84,double(GET_WHEEL_DELTA_WPARAM(w))/WHEEL_DELTA),.015,5000.0);
            app->dirty_=true;
            return 0;
        }
        return DefWindowProcW(window,msg,w,l);
    }

    std::filesystem::path captures_;
    HWND window_{},viewport_{},status_{};
    std::array<HWND,Wind+1> controls_{};
    std::unique_ptr<Dx12Renderer> renderer_;
    std::optional<Preview> preview_;
    std::future<Preview> job_;
    Request wanted_,running_;
    std::string failure_;
    View view_{View::Source};
    POINT mouse_{};
    double azimuth_{.71},elevation_{.28},distance_{12};
    std::size_t previewTriangles_{};
    bool closed_{},dirty_{true};
};
}
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR,int show) {
    std::filesystem::path captures;
    try {
        int count{};
        const auto arguments=CommandLineToArgvW(GetCommandLineW(),&count);
        if (!arguments) throw std::runtime_error("Could not read model viewer arguments");
        std::vector<std::wstring> args(arguments+1,arguments+count);
        LocalFree(arguments);
        std::filesystem::path file;
        bool warp=false;
        for (auto i=args.begin();i!=args.end();++i) {
            if (*i==L"--warp") warp=true;
            else if (*i==L"--capture" && std::next(i)!=args.end()) captures=*++i;
            else if (file.empty()) file=*i;
            else throw std::invalid_argument("Use VoxelModelViewer [model.obj] [--capture directory] [--warp]");
        }
        return voxel::ModelViewer(instance,show,warp,file,captures).run();
    } catch (const std::exception& error) {
        if (captures.empty()) MessageBoxA(nullptr,error.what(),"Voxel Model Viewer",MB_ICONERROR|MB_OK);
        else {
            std::filesystem::create_directories(captures);
            std::ofstream(captures/"error.txt")<<error.what()<<'\n';
        }
        return 1;
    }
}

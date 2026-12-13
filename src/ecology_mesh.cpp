#include "ecology_mesh.hpp"

#include <stdexcept>

namespace voxel {
namespace {

constexpr double pi = 3.141592653589793;
constexpr double tau = 2 * pi;
constexpr Vec oakBark{.31,.213,.134}, birchBark{.60,.57,.48}, pineBark{.29,.207,.159};
constexpr Vec grassGreen{.21,.33,.073}, oakGreen{.158,.314,.092}, birchGreen{.218,.358,.102};
constexpr Vec pineGreen{.087,.208,.114}, shrubGreen{.19,.302,.112}, dryTint{.30,.347,.20};
constexpr Vec rockGray{.377,.337,.281};

double noise(std::uint32_t seed) {
    seed = (seed ^ (seed >> 16)) * 0x7feb352du;
    seed = (seed ^ (seed >> 15)) * 0x846ca68bu;
    return double((seed ^ (seed >> 16)) & 0xffffu) / 65535;
}
double smooth(double lo, double hi, double value) {
    const double t = std::clamp((value - lo) / (hi - lo), 0.0, 1.0);
    return t * t * (3 - 2*t);
}
std::uint8_t byte(double value) { return std::uint8_t(std::clamp(value, 0.0, 1.0) * 255 + .5); }
struct UV { float u{}, v{}; };

struct Builder {
    EcologyMeshes& mesh;
    unsigned pivot{};
    EcologySurface surface{EcologySurface::Flat};
    std::vector<ModelTube>* collisionTubes{};
    bool closeStoneBases{};

    unsigned joint(Vec center, double strength, unsigned parent, double phase, double flutter) {
        if (mesh.pivots.size() >= 65536) throw std::runtime_error("Ecology pivot budget exceeded");
        mesh.pivots.push_back({{float(center.x),float(center.y),float(center.z)},float(strength),parent,
                               float(phase),float(flutter)});
        return unsigned(mesh.pivots.size() - 1);
    }

    void vertex(Vec p, Vec n, Vec rgb, UV uv) {
        if (collisionTubes) return;
        const auto color = unsigned(byte(rgb.x)) | (unsigned(byte(rgb.y)) << 8) | (unsigned(byte(rgb.z)) << 16) | (254u << 24);
        mesh.vertices.push_back({{float(p.x),float(p.y),float(p.z)},{float(n.x),float(n.y),float(n.z)},
                                 {uv.u,uv.v},color,(unsigned(surface) << 16) | pivot});
    }

    void tri(Vec a, Vec b, Vec c, Vec tint, Vec normal, UV ua = {}, UV ub = {}, UV uc = {}) {
        vertex(a,normal,tint,ua); vertex(b,normal,tint,ub); vertex(c,normal,tint,uc);
    }

    void card(Vec center, Vec x, Vec y, Vec tint, Vec n) {
        const Vec a = center - x - y, b = center + x - y, c = center + x + y, d = center - x + y;
        tri(a,b,c,tint,n,{0,1},{1,1},{1,0});
        tri(a,c,d,tint,n,{0,1},{1,0},{0,0});
    }

    void tube(Vec a, Vec b, double radius, double end, Vec tint, int sides) {
        if (collisionTubes) {
            collisionTubes->push_back({a, b, radius, end});
            return;
        }
        const Vec axis = unit(b-a);
        const Vec u = unit(cross(std::abs(axis.z)<.9 ? Vec{0,0,1} : Vec{0,1,0}, axis));
        const Vec v = cross(axis,u);
        for(int i=0;i<sides;++i) {
            const auto ring = [&](int j) { return u*std::cos(j*tau/sides)+v*std::sin(j*tau/sides); };
            const Vec n = ring(i), m = ring(i+1);
            const float s = float(i)/sides, next = float(i+1)/sides;
            const float lengthUv = float(length(b-a) / std::max(.24, radius*4));
            const Vec p = a+n*radius, q = a+m*radius, r = b+m*end, w = b+n*end;
            vertex(p,n,tint,{s,0}); vertex(q,m,tint,{next,0}); vertex(r,m,tint,{next,lengthUv});
            vertex(p,n,tint,{s,0}); vertex(r,m,tint,{next,lengthUv}); vertex(w,n,tint,{s,lengthUv});
        }
    }

    void blade(Vec root, Vec rise, Vec lean, Vec side, double width, double thickness, Vec tint, unsigned tier) {
        const int sides = tier == 2 ? 3 : 4;
        const int rings = 3 - int(tier);
        std::array<std::array<Vec,4>,3> section;
        for (int row=0; row<rings; ++row) {
            const double t = double(row) / rings;
            const Vec center = root + rise*t + lean*(t*t);
            const Vec tangent = unit(rise + lean*(2*t));
            const Vec ridge = unit(cross(tangent,side));
            const double profile = (1-t) * (1+.55*t);
            for (int i=0; i<sides; ++i) {
                const double angle = tau*i/sides + (sides == 3 ? pi/6 : 0);
                section[row][i] = center + side*(width*profile*std::cos(angle)) + ridge*(thickness*profile*std::sin(angle));
            }
        }
        const auto face = [&](Vec a, Vec b, Vec c, Vec color) { tri(a,b,c,color,unit(cross(b-a,c-a))); };
        for (int i=1; i<sides-1; ++i) face(section[0][0],section[0][i+1],section[0][i],tint*.66);
        for (int i=0; i<sides; ++i) {
            const int next = (i+1)%sides;
            for (int row=1; row<rings; ++row) {
                const auto color = tint*(.77+.20*row/rings);
                face(section[row-1][i],section[row-1][next],section[row][next],color);
                face(section[row-1][i],section[row][next],section[row][i],color);
            }
            face(section[rings-1][i],section[rings-1][next],root+rise+lean,tint*1.08);
        }
    }

    void grass(PlantKind kind, unsigned tier) {
        const bool carpet = kind == PlantKind::Carpet, flowers = kind == PlantKind::Meadow;
        const bool clover = kind == PlantKind::Clover, tussock = kind == PlantKind::Tussock;
        const int blades = tier == 0 ? (carpet ? 15 : tussock ? 19 : 13) : tier == 1 ? 7 : 5;
        const auto baseTint = (tussock ? Vec{.25,.335,.078} : clover ? Vec{.15,.32,.083} : grassGreen);
        surface = EcologySurface::Flat;
        for(int i=0;i<blades;++i) {
            const auto seed = unsigned(i + unsigned(kind)*97);
            const double a = i*2.39996323, r = .04 + (carpet?.31:.67)*std::sqrt(noise(seed+17));
            const Vec along{std::cos(a),std::sin(a),0}, crosswise{-along.y,along.x,0};
            const Vec root = along*r - Vec{0,0,.06};
            const double height = (carpet?.61:clover?.30:tussock?.84:.67) * (.56+.77*noise(seed+117));
            const double width = (tussock?.024:carpet?.030:.032) * (.74+.47*noise(seed+311)) * (1+.61*tier);
            const Vec rise{0,0,height};
            const Vec lean = along*(height*(.18+.59*noise(seed+151))) + crosswise*(height*(noise(seed+213)-.5)*.22);
            const Vec tip = root+rise+lean;
            const Vec tint = baseTint * (.72 + .51*noise(seed+181)) + Vec{.045,.022,0}*noise(seed+263);
            pivot = joint(root, .78 + .35*noise(seed+15),0,0,0);
            blade(root,rise,lean,crosswise,width,width*.24,tint,tier);
            if (clover && i%2==0) {
                for(int petal=0; petal<3; ++petal) {
                    const double k=a+tau*petal/3;
                    const Vec ray{std::cos(k),std::sin(k),0};
                    blade(tip,ray*.126,Vec{0,0,.029},cross(Vec{0,0,1},ray),.045,.009,tint,tier+1 > 2 ? 2 : tier+1);
                }
            } else if (flowers && i%(tier?3:4)==0) {
                const Vec bloom=tip+Vec{0,0,.17};
                blade(root,rise+Vec{0,0,.17},lean,crosswise,.012,.009,tint,tier);
                const Vec petals= i%3==0 ? Vec{.91,.74,.22} : i%3==1 ? Vec{.88,.86,.72} : Vec{.50,.31,.74};
                blade(bloom-Vec{0,0,.013},Vec{0,0,.039},{},crosswise,.023,.021,Vec{.74,.45,.07},2);
                for(int petal=0;petal<6;++petal) {
                    const double k=petal*tau/6;
                    const Vec ray{std::cos(k),std::sin(k),0};
                    blade(bloom+ray*.016,ray*.079,Vec{0,0,.013},cross(Vec{0,0,1},ray),.023,.008,petals,2);
                }
            }
        }
    }

    void seedHead(Vec base, Vec rise, Vec side, double width, Vec tint, unsigned tier) {
        const int steps=tier==0?5:tier==1?3:2, sides=tier==0?6:4;
        const Vec axis=unit(rise), ridge=cross(axis,side);
        const auto radial=[&](int k) { return side*std::cos(tau*k/sides)+ridge*std::sin(tau*k/sides); };
        const auto sample=[&](int row,int k) {
            const double t=double(row)/steps;
            if (row==0 || row==steps) return base+rise*t;
            return base+rise*t+radial(k)*(width*std::pow(std::sin(pi*t),.76)*(1.18-.53*t));
        };
        const auto emit=[&](int row,int k) {
            const Vec normal=unit(radial(k)*.52+axis*(.71+.19*row/steps));
            vertex(sample(row,k),normal,tint*(.73+.31*row/steps),{});
        };
        for (int j=0;j<sides;++j) {
            const int k=(j+1)%sides;
            emit(0,k); emit(1,k); emit(1,j);
            for (int i=1;i<steps-1;++i) {
                emit(i,j); emit(i,k); emit(i+1,k);
                emit(i,j); emit(i+1,k); emit(i+1,j);
            }
            emit(steps-1,j); emit(steps-1,k); emit(steps,j);
        }
    }

    void flowering(PlantKind kind, unsigned tier) {
        const bool plume=kind==PlantKind::Silvergrass, rush=kind==PlantKind::Rush;
        const bool lupine=kind==PlantKind::Lupine, iris=kind==PlantKind::Iris;
        const double height=plume?1.80:rush?1.43:lupine?1.04:iris?.90:1.26;
        const Vec leaf=plume?Vec{.252,.297,.099}:rush?Vec{.162,.266,.100}:Vec{.118,.234,.089};
        const int stems=tier==0?(plume?9:7):tier==1?4:2;
        const int leaves=tier==0?3:tier==1?2:1;
        surface=EcologySurface::Flat;
        for (int i=0;i<stems;++i) {
            const unsigned seed=53*unsigned(i+1)+unsigned(kind)*137;
            const double angle=i*2.39996323;
            const Vec ray{std::cos(angle),std::sin(angle),0}, across{-ray.y,ray.x,0};
            const Vec root=ray*(.08+.18*noise(seed+1))-Vec{0,0,.07};
            const double h=height*(.64+.44*noise(seed+3));
            const Vec rise{0,0,h};
            const Vec lean=ray*h*(plume?.29:rush?.12:.21);
            const auto axis=[&](double t) { return root+rise*t+lean*t*t; };
            pivot=joint(root,plume?.23:rush?.19:.37,0,0,0);
            blade(root,rise,lean,across,plume?.015:.019,.009,leaf,tier);
            for (int j=0;j<leaves;++j) {
                const double spin=angle+2.39996323*j;
                const Vec leafRay{std::cos(spin),std::sin(spin),0};
                const auto side=cross(Vec{0,0,1},leafRay);
                const auto base=axis(.08+.16*j);
                const auto spread=leafRay*(iris?.22:plume?.41:.258);
                blade(base,Vec{0,0,h*(iris?.68:.38)},spread,side,
                      iris?.049:plume?.031:.039,.007,leaf*(.85+.30*noise(seed+j)),tier);
            }
            const Vec top=axis(1);
            if (plume || rush) {
                const Vec color=plume?Vec{.71,.626,.477}:Vec{.246,.146,.069};
                const Vec feather=unit(rise+lean*2)*(plume?.39+.11*noise(seed+32):.26);
                seedHead(top-feather*.52,feather,across,plume?.042:.031,color,tier);
                const int awns=plume?(tier==0?13:tier==1?5:2):0;
                for (int j=0;j<awns;++j) {
                    const double phase=angle+2.39996323*j;
                    const Vec outward{std::cos(phase),std::sin(phase),0};
                    const double t=double(j)/awns;
                    blade(top+feather*(t*.66-.39),feather*(.54-.29*t),outward*(.066-.041*t),
                          cross(Vec{0,0,1},outward),.004+.007*(1-t),.003,color*(.92+.15*noise(seed+j+41)),2);
                }
            } else {
                const int buds=tier==0?(iris?6:14):tier==1?(iris?5:8):4;
                const Vec color=lupine?Vec{.235,.168,.463}:iris?Vec{.390,.245,.477}:Vec{.622,.425,.077};
                for (int j=0;j<buds;++j) {
                    const double spin=angle+2.39996323*j;
                    const Vec outward{std::cos(spin),std::sin(spin),0};
                    const double t=double(j)/buds;
                    const Vec base=iris?top+outward*.015:top+Vec{0,0,t*.25-.13};
                    const double spread=iris?.145:lupine?.091-.047*t:.16-.072*t;
                    blade(base,outward*spread,Vec{0,0,iris?(j%2?.064:-.033):.027},
                          cross(Vec{0,0,1},outward),iris?.065:lupine?.033:.034,.011,
                          color*(.83+.38*noise(seed+80+j)),tier==0 && iris?1:2);
                }
            }
        }
    }

    void leafy(Vec crown, Vec direction, Vec tint, EcologySurface texture, double size, unsigned seed, int cards) {
        surface = texture;
        for(int i=0;i<cards;++i) {
            const double a = i*2.39996323 + noise(seed)*tau;
            const Vec u{std::cos(a),std::sin(a),0};
            const Vec v = unit(Vec{0,0,1}*(.58+.39*noise(seed+unsigned(i)*18))+cross(Vec{0,0,1},u)*.65);
            const Vec center = crown + u*(.45*size*noise(seed+unsigned(i)*31)) + direction*(.30*size*noise(seed+unsigned(i)*7));
            const Vec color = tint * (.78+.25*noise(seed+unsigned(i)*13));
            // Broad leaf cards carry depth-oriented normals for canopy shading.
            const Vec n = unit(unit(cross(u,v))*.35 + unit(center-crown+Vec{0,0,size*.28})*.65);
            card(center,u*size*(.76+.23*noise(seed+unsigned(i)*43)),v*size,color,n);
        }
    }

    void bush(PlantKind kind, unsigned tier) {
        const bool fern = kind==PlantKind::Fern, dry=kind==PlantKind::DryScrub, berries=kind==PlantKind::BerryShrub;
        const unsigned root = joint({}, .079, 0, .3, .11);
        const int stems = tier == 0 ? (fern?11:12) : tier == 1 ? 7 : 3;
        if(tier==2) {
            pivot=root;
            leafy({0,0,.57},{0,0,1}, dry?dryTint:shrubGreen,
                 dry?EcologySurface::Scrub:berries?EcologySurface::Berries:EcologySurface::Foliage, .83, 41, 3);
            return;
        }
        for(int i=0;i<stems;++i) {
            const unsigned h = unsigned(i+83);
            const double a=i*2.39996323, r=.24+.67*noise(h+7);
            const Vec direction{std::cos(a),std::sin(a),0};
            const Vec base=direction*(r*.16);
            const Vec tip=direction*r+Vec{0,0,(fern?.43:.63)+.41*noise(h+97)};
            surface=EcologySurface::Bark;
            pivot=joint(base,fern?.27:.142,root,a,.12);
            tube(base,tip,.043,.008,dry?oakBark*1.2:oakBark,tier==0?6:4);
            const Vec tint=dry?dryTint:shrubGreen;
            if(fern) {
                surface=EcologySurface::Leaf;
                const Vec side=cross(Vec{0,0,1},direction);
                for(int j=1;j<=(tier==0?7:4);++j) {
                    const double t=j/(tier==0?8.0:5.0);
                    const auto pos=base+(tip-base)*t;
                    for(int sign:{-1,1}) {
                        const Vec blade=side*(sign*(.06+.19*std::sin(pi*t)))+direction*.075;
                        const auto color=tint*(.8+.25*noise(h+j));
                        if (tier==0) {
                            surface=EcologySurface::Flat;
                            this->blade(pos,blade*1.65,Vec{0,0,-.065},unit(cross(blade,{0,0,1})),.052,.012,color,1);
                        } else {
                            card(pos+blade*.75,unit(cross(blade,{0,0,1}))*.05,blade,color,{0,0,1});
                        }
                    }
                }
            } else {
                pivot=joint(tip,.066,pivot,a*.9,.32);
                leafy(tip,unit(tip-base), tint, dry?EcologySurface::Scrub:
                      berries?EcologySurface::Berries:EcologySurface::Foliage,.46,h,tier==0?5:3);
                if(tier==0) leafy(tip*.72,unit(tip-base),tint*.83,EcologySurface::Foliage,.32,h+41,3);
            }
        }
    }

    void pineCanopy(double height, double width, unsigned tier) {
        surface=EcologySurface::Flat;
        const int layers=tier==0?8:tier==1?7:5;
        const int sides=tier==0?15:tier==1?12:9;
        for (int skirt=0;skirt<layers;++skirt) {
            const double t=double(skirt)/(layers-1);
            const double z=height*(.235+.629*t);
            const double w=width*(.92-.81*t)*(.89+.20*noise(unsigned(skirt)+369));
            const Vec tip{.15*t,.10*std::sin(skirt*2.12),std::min(height,z+height*(.14+.04*(1-t)))};
            const auto ring=[&](int i) {
                const auto k=unsigned(skirt*91+i*17);
                const double angle=tau*i/sides+skirt*.378;
                const double radius=w*(.71+.43*noise(k+5));
                return Vec{tip.x+radius*std::cos(angle),tip.y+radius*std::sin(angle),z+w*(noise(k+81)-.54)*.27};
            };
            for (int i=0;i<sides;++i) {
                const Vec a=ring(i), b=ring((i+1)%sides);
                const Vec n=unit(cross(b-a,tip-a));
                const Vec tint=pineGreen*(.77+.38*noise(unsigned(skirt*133+i+19)));
                tri(a,b,tip,tint,n);
                tri(a,{tip.x,tip.y,z-.13},b,tint*.70,{0,0,-1});
            }
        }
    }

    void tree(PlantKind kind, unsigned tier) {
        const bool birch=kind==PlantKind::Birch, pine=kind==PlantKind::Pine;
        const bool maple=kind==PlantKind::Maple, willow=kind==PlantKind::Willow;
        const double h=pine?10.7:birch?10.2:maple?7.1:willow?7.6:8.4;
        const double width=pine?1.94:birch?2.28:maple?3.49:willow?4.02:3.01;
        const Vec bark=pine?pineBark:birch?birchBark:oakBark;
        const Vec tint=pine?pineGreen:birch?birchGreen:maple?Vec{.485,.216,.055}:willow?Vec{.211,.285,.106}:oakGreen;
        const auto barkSurface=birch?EcologySurface::BirchBark:EcologySurface::Bark;
        const auto leafSurface=pine?EcologySurface::Needles:birch?EcologySurface::BirchFoliage:EcologySurface::Foliage;
        const auto root=joint({},pine?.046:birch?.069:.037,0,.6,.038);
        const auto trunk=[&](double t) {
            return Vec{(maple?-1.34:willow?.76:birch?.45:.22)*t*t,
                       (maple?.44:.17)*std::sin(t*3.1),h*t};
        };
        surface=barkSurface; pivot=root;
        const int sections=tier==0?7:tier==1?4:2;
        for(int i=0;i<sections;++i) {
            const auto lo=double(i)/sections,hi=double(i+1)/sections;
            const double radius=birch?.205:pine?.245:.405;
            const Vec from=i?trunk(lo):Vec{0,0,-.31};
            tube(from,trunk(hi),radius*(1-lo)+.024,radius*(1-hi)+.024,bark,tier==0?11:tier==1?7:4);
        }
        if (pine) {
            pineCanopy(h,width,tier);
            if (tier==2) return;
        }
        if(tier==2) {
            // Several alpha silhouettes keep directional depth at long range.
            for(int level=0;level<(pine?4:3);++level) {
                const double t=.46+.15*level;
                const auto crown=trunk(t);
                const double size=width*(pine?(1.13-.20*level):(.97-.09*level));
                leafy(crown,{0,0,1},tint,leafSurface,size,unsigned(level+7),3);
                if (willow && level<2) {
                    for (int j=0;j<4;++j) {
                        const Vec dir{std::cos(j*tau/4),std::sin(j*tau/4),0};
                        leafy(crown+dir*(size*.70)-Vec{0,0,1.35}, {0,0,-1},tint*.87,leafSurface,1.15,unsigned(j+7*level),2);
                    }
                }
            }
            return;
        }
        if (tier==0) {
            for (int i=0;i<6;++i) {
                const double a=i*tau/6;
                const auto tip=Vec{std::cos(a),std::sin(a),-.2}*(birch?.65:.83);
                tube(trunk(.067),tip,birch?.073:.14,.027,bark*.9,6);
            }
        }
        const int branches= tier==0?(pine?29:birch?25:28):(pine?13:10);
        for(int i=0;i<branches;++i) {
            const unsigned seed=unsigned(i*89+31);
            const double f=double(i)/branches, t=pine?.23+.68*f:.32+.60*f;
            const double a=i*2.39996323+noise(seed+7)*.58;
            const Vec radial{std::cos(a),std::sin(a),0}, side{-radial.y,radial.x,0};
            const double spread=width*(.54+.47*noise(seed+47))*(pine?1.24-.85*f:std::sin(pi*(f*.78+.15)));
            const Vec start=trunk(t), elbow=start+radial*(spread*.51)+Vec{0,0,pine?-.15:spread*.24};
            const Vec tip=start+radial*spread+side*(.24*(noise(seed+9)-.5))+Vec{0,0,pine?.32:spread*(willow?.32:.51)};
            surface=barkSurface;
            const auto branch=joint(start, pine?.099:birch?.146:.102,root,a,.085);
            pivot=branch;
            const auto girth=(birch?.093:.136)*(1-f*.68);
            tube(start,elbow,girth,girth*.61,bark,tier==0?8:5);
            tube(elbow,tip,girth*.61,.012,bark,tier==0?7:4);
            const auto direction=unit(tip-elbow);
            pivot=joint(tip,pine?.079:.092,branch,a+1.4,pine?.16:.39);
            const auto crownTint=maple?tint*(.82+.26*noise(seed+8))+Vec{.032,.089,.008}*noise(seed+101):tint;
            leafy(tip,direction,crownTint,leafSurface,pine?.83:birch?1.02:1.20,seed,tier==0?5:4);
            if (willow) for (int j=0;j<(tier==0?4:2);++j) {
                const double stagger=double(j+1)/5;
                const auto begin=elbow+(tip-elbow)*stagger;
                const auto end=begin+radial*(.40+.35*stagger)+side*(.26*(noise(seed+j)-.5))-
                               Vec{0,0,1.3+1.45*noise(seed+unsigned(j)+4)};
                surface=barkSurface;
                pivot=joint(begin,.129,branch,a+j*.63,.39);
                tube(begin,end,.022,.006,bark,4);
                for (int tuft=0;tuft<(tier==0?4:2);++tuft) {
                    const auto middle=begin+(end-begin)*(.24+.19*tuft);
                    leafy(middle,{0,0,-1},tint*(1.04-.08*tuft),leafSurface,.67,seed+unsigned(11*j+3*tuft),3);
                }
            }
            if(tier==0) for(int j=0;j<3;++j) {
                const double w=.34+.21*j;
                const auto mid=start+(tip-start)*w;
                const auto branchTip=mid+radial*.37+side*((j%2?1:-1)*(.41+.25*noise(seed+j)))
                                     +Vec{0,0,pine?.10:.24};
                surface=barkSurface;
                pivot=branch;
                tube(mid,branchTip,girth*.33,.009,bark*.92,5);
                pivot=joint(branchTip,pine?.064:.107,branch,a+.73*j,pine?.16:.43);
                leafy(branchTip,unit(branchTip-mid),crownTint*.92,leafSurface,pine?.62:birch?.78:.86,seed+unsigned(j*31),4);
                // Some distinct near leaves sit outside the texture-card groups.
                if(!pine) {
                    surface=birch?EcologySurface::BirchLeaf:EcologySurface::Leaf;
                    const auto leafCenter=branchTip+unit(branchTip-mid)*.46;
                    card(leafCenter,side*.125,unit(Vec{0,0,1}+radial*.51)*.23,crownTint*1.12,unit(Vec{0,0,1}+radial));
                }
            }
        }
    }

    void rock(PlantKind kind, unsigned tier) {
        surface=EcologySurface::Rock;
        pivot=0;
        const int stones=kind==PlantKind::Pebbles?(tier==0?9:tier==1?6:3):1;
        const int sides=tier==0?12:tier==1?8:5;
        for(int i=0;i<stones;++i) {
            const double angle=i*2.39996323, displacement=i?.23+.55*noise(unsigned(41+i*23)):0;
            const Vec center{std::cos(angle)*displacement,std::sin(angle)*displacement,0};
            const double size=kind==PlantKind::Boulder?1.05:kind==PlantKind::Shale?.52:.135+.095*noise(unsigned(i+83));
            const double height=size*(kind==PlantKind::Shale?.57:.91);
            const Vec hue=rockGray*(.80+.36*noise(unsigned(i+19)));
            const auto ring=[&](int r,int j) {
                const auto k=unsigned(j%sides),seed=unsigned(i*65+r*61)+k*27;
                const auto a=k*tau/sides+r*.17+angle;
                const auto radius=size*(r==0?.67:r==1?.98:.57)*(.77+.43*noise(seed));
                const auto z=height*(r==0?-.11:r==1?.32+.21*noise(seed+1):.66+.37*noise(seed+1));
                return center+Vec{std::cos(a)*radius*1.38,std::sin(a)*radius*.89,z};
            };
            for(int j=0;j<sides;++j) {
                const auto emit=[&](Vec a,Vec b,Vec c) {
                    const auto n=unit(cross(b-a,c-a));
                    tri(a,b,c,hue* (.83+.28*noise(unsigned(i*69+j))),n,
                        {float(a.x),float(a.z+a.y*.5)},{float(b.x),float(b.z+b.y*.5)},{float(c.x),float(c.z+c.y*.5)});
                };
                for(int r=0;r<2;++r) {
                    emit(ring(r,j),ring(r,j+1),ring(r+1,j));
                    emit(ring(r,j+1),ring(r+1,j+1),ring(r+1,j));
                }
                emit(ring(2,j),ring(2,j+1),center+Vec{.11*size,-.07*size,height*.94});
                if (closeStoneBases) emit(ring(0,j+1),ring(0,j),center-Vec{0,0,.11*height});
            }
        }
    }
};

struct Texel { double tone{}, alpha{}, berry{}; };
struct Sprig { double x,y,cosine,sine,width,length,tint; };

Texel lamina(double x,double y,bool birch) {
    const double t=(y+.45)/.90;
    if(t<0||t>1)return {};
    const double s=std::sin(pi*t);
    const double curve=.025*std::sin(7*t);
    const double lobe=birch? .024*std::sin(112*t): .060*std::sin(48*t)*s;
    const double half=(birch?.235:.248)*std::pow(s,birch?.82:.62)+lobe;
    const double dist=std::abs(x-curve);
    const double alpha=1-smooth(half-.012,half+.011,dist);
    const double veins=std::exp(-42*std::abs(std::sin(36*(t-1.42*dist))))*.08+
                       .21*std::exp(-dist*109);
    const double tone=.76+.24*s-.34*dist+.062*std::sin(119*t+83*x)+veins;
    return {tone,alpha,0};
}

std::vector<std::uint8_t> ecologyTexture(EcologySurface material,unsigned edge) {
    const bool birch=material==EcologySurface::BirchLeaf || material==EcologySurface::BirchFoliage;
    const bool needles=material==EcologySurface::Needles, dry=material==EcologySurface::Scrub;
    std::vector<Sprig> leaves;
    for(unsigned i=0;i<(needles?73u:dry?68u:108u);++i) {
        const double t=double(i)/72, a=needles?(.96+(i%2)*1.31):noise(i*29+4)*tau;
        const double y=needles?(.36-.71*t):((noise(i*40+7)-.5)*.80);
        const double x=needles?((i%2?1:-1)*(.135+.13*std::sin(pi*t)))*(1-.47*t):
                                  ((noise(i*53+17)-.5)*.80)*(1-.57*y*y);
        leaves.push_back({x,y,std::cos(a),std::sin(a),needles?.031: .13+.16*noise(i*44+9),
                          needles?.082+.16*(1-t):.115+.12*noise(i*53+2),.51+.49*noise(i*31+171)});
    }
    std::vector<std::uint8_t> result(std::size_t(edge)*edge*4);
    for(unsigned y=0;y<edge;++y) for(unsigned x=0;x<edge;++x) {
        const double u=(x+.5)/edge-.5,v=.5-(y+.5)/edge;
        Texel tex;
        if(material==EcologySurface::Leaf||material==EcologySurface::BirchLeaf) tex=lamina(u,v,birch);
        else if(material==EcologySurface::Bark || material==EcologySurface::BirchBark) {
            const double ridge=std::sin(101*u+2.8*std::sin(15*v+13*u)+.68*std::sin(51*u-12*v));
            const double fiber=std::sin(330*u+2.0*std::sin(63*v));
            const double grain=noise(x+y*edge);
            if (material==EcologySurface::BirchBark) {
                const double wrinkle=std::pow(std::max(0.0,std::sin(132*v+6*std::cos(13*u)+.8*fiber)),10);
                tex={.88+.09*ridge+.06*grain-.62*wrinkle*smooth(-.7,.75,std::sin(37*u+24*v)),1,0};
            } else {
                tex={.64+.23*ridge+.11*fiber+.12*grain-.29*std::pow(std::max(0.0,-ridge),10),1,0};
            }
        } else if(material==EcologySurface::Rock) {
            const double band=std::sin(36*v+4*std::sin(17*u+3*v));
            tex={.79+.10*band+.09*noise(x+y*edge)+.07*std::sin(67*u-21*v),1,0};
        } else {
            for(const auto& l:leaves) {
                const double dx=u-l.x,dy=v-l.y;
                if(std::abs(dx)>.15||std::abs(dy)>.15)continue;
                const double xx=(dx*l.cosine-dy*l.sine)/l.width, yy=(dx*l.sine+dy*l.cosine)/l.length;
                if(std::abs(xx)>.42||std::abs(yy)>.47)continue;
                auto layer=lamina(xx,yy,birch||dry||needles);
                if(layer.alpha<=.01)continue;
                tex.tone=tex.alpha<.01?layer.tone*l.tint:tex.tone+(layer.tone*l.tint-tex.tone)*layer.alpha;
                tex.alpha=1-(1-tex.alpha)*(1-layer.alpha);
            }
            if(material==EcologySurface::Berries) for(unsigned i=0;i<9;++i) {
                const double x0=(noise(i*18+431)-.5)*.53,y0=(noise(i*54+772)-.5)*.63;
                const double d=std::hypot(u-x0,v-y0);
                tex.berry=std::max(tex.berry,1-smooth(.012,.021,d));
            }
            if(tex.berry>.01) tex.alpha=std::max(tex.alpha,tex.berry);
        }
        const auto i=(std::size_t(y)*edge+x)*4;
        const double berry=tex.berry;
        const double tone=tex.alpha>.005 ? tex.tone : .70;
        result[i]=byte(tone+(1.0-tone)*berry);
        result[i+1]=byte(tone*(1-.70*berry));
        result[i+2]=byte(tone*(.93-.54*berry));
        result[i+3]=byte(tex.alpha);
    }
    return result;
}

} // namespace

EcologyMeshes makeEcologyMeshes() {
    EcologyMeshes output{};
    output.pivots.push_back({});
    Builder builder{output};
    for(unsigned tier=0;tier<ecologyTiers;++tier) for(unsigned index=0;index<plantKinds;++index) {
        auto& range=output.ranges[tier*plantKinds+index];
        range.first=std::uint32_t(output.vertices.size());
        const auto kind=PlantKind(index);
        if(kind<=PlantKind::Carpet) builder.grass(kind,tier);
        else if(kind<=PlantKind::BerryShrub) builder.bush(kind,tier);
        else if(ecologyTree(kind)) builder.tree(kind,tier);
        else if(kind<=PlantKind::Boulder) builder.rock(kind,tier);
        else builder.flowering(kind,tier);
        range.count=std::uint32_t(output.vertices.size())-range.first;
    }
    return output;
}

std::shared_ptr<const ModelAsset> makeEcologyCollisionAsset(PlantKind kind) {
    EcologyMeshes mesh{};
    mesh.pivots.emplace_back();
    Builder builder{mesh};
    if (ecologyTree(kind)) {
        std::vector<ModelTube> tubes;
        builder.collisionTubes = &tubes;
        builder.tree(kind, 0);
        return ModelAsset::fromCollisionGeometry(std::move(tubes), {}, .0625, .25);
    }
    if (!ecologyRock(kind)) throw std::invalid_argument("Ecology species has no solid collider");
    builder.closeStoneBases = true;
    builder.rock(kind, 0);
    std::vector<Triangle> triangles;
    for (std::size_t i = 0; i < mesh.vertices.size(); i += 3) {
        Triangle tri{};
        for (unsigned corner = 0; corner < 3; ++corner) {
            const auto& p = mesh.vertices[i + corner].position;
            tri.vertices[corner] = {p[0], p[1], p[2]};
        }
        triangles.push_back(tri);
    }
    return ModelAsset::fromCollisionGeometry({}, std::move(triangles), .03125, .125);
}

ModelTransform ecologyModelTransform(const EcologyGpuInstance& instance) {
    const Vec position{double(instance.hi[0]) + instance.lo[0], double(instance.hi[1]) + instance.lo[1],
                       double(instance.hi[2]) + instance.lo[2]};
    const Vec up = unit({instance.up[0], instance.up[1], instance.up[2]});
    const Vec tangent = unit(cross(std::abs(up.z) < .9 ? Vec{0,0,1} : Vec{0,1,0}, up));
    const Vec across = cross(up, tangent);
    const double sine = std::sin(instance.yaw), cosine = std::cos(instance.yaw);
    return {position, {tangent * cosine + across * sine, across * cosine - tangent * sine, up}, instance.scale};
}

EcologyTextures makeEcologyTextures() {
    EcologyTextures result;
    for(unsigned slice=0;slice<result.size();++slice) {
        auto& mips=result[slice];
        mips.push_back({256,ecologyTexture(EcologySurface(slice+1),256)});
        for(unsigned edge=128;edge>=2;edge/=2) {
            std::vector<std::uint8_t> coarse(std::size_t(edge)*edge*4);
            const auto& fine=mips.back().pixels;
            for(unsigned y=0;y<edge;++y) for(unsigned x=0;x<edge;++x) {
                double alpha=0;
                std::array<double,3> color{};
                for(unsigned j=0;j<2;++j) for(unsigned i=0;i<2;++i) {
                    const auto p=(std::size_t(2*y+j)*edge*2+2*x+i)*4;
                    const double a=fine[p+3]/255.0;
                    alpha+=a;
                    for(unsigned c=0;c<3;++c)color[c]+=a*fine[p+c];
                }
                const auto p=(std::size_t(y)*edge+x)*4;
                for(unsigned c=0;c<3;++c)
                    coarse[p+c]=alpha>0 ? std::uint8_t(std::clamp(color[c]/alpha,0.0,255.0)) : std::uint8_t(180);
                coarse[p+3]=byte(alpha*.25);
            }
            mips.push_back({edge,std::move(coarse)});
        }
        // Match the fraction of texels passing the shared leaf cutout threshold.
        // Apply the adjustment after building the linear pyramid to avoid accumulating it.
        constexpr double cutoff = .39 * 255;
        const auto coverage = [&](const EcologyTextureLevel& mip, double gain) {
            std::size_t covered = 0;
            for (std::size_t i=3;i<mip.pixels.size();i+=4) covered += mip.pixels[i]*gain>=cutoff;
            return double(covered)/(mip.pixels.size()/4);
        };
        const double target=coverage(mips.front(),1);
        if (target<.999) for (std::size_t level=1;level<mips.size();++level) {
            auto& mip=mips[level];
            double lo=.67,hi=1.80;
            for (int step=0;step<8;++step) {
                const double mid=(lo+hi)*.5;
                if (coverage(mip,mid)<target) lo=mid;
                else hi=mid;
            }
            for (std::size_t i=3;i<mip.pixels.size();i+=4) mip.pixels[i]=byte(mip.pixels[i]*hi/255);
        }
    }
    return result;
}

} // namespace voxel

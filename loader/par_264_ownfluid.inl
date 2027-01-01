// par_264_ownfluid.inl - CellFactor: Revolution (PhysX 2.6.4): step 1b, UnhobbleX's own fluid for this game. NOT the PhysX solver.
//
// Included by par_264_fluid.cpp (inside its namespace: it uses that file's checked calls, vcall, and its emitter reader, read_em).
// Turned on by the line "own" in par_264_fluid.txt, and only while UnhobbleX is on (ParCtl::enabled): switch UnhobbleX off and the
// core's fluid is back at once. This is an experiment for one game, not exact physics: it is meant for UnhobbleX+ and is marked so
// in every log line ("own fluid"). Until it has a mode of its own the switch is the file and the on/off key.
//
// What the game's fluid is (census, 28 Dec 2026): one fluid of up to 7,000 particles with no particle interaction, collision with
// static and dynamic shapes, gravity disabled and an external acceleration the game sets again every frame (that is what makes the
// bursts: the emitter never changes), restitution 0.99, friction 0, six drain shapes. One emitter, constant flow rate, ellipse.
// The game reads positions, lifetimes and densities from its buffer, and calls getWorldBounds every frame.
//
// How it is taken over (host-lite: the core created the fluid and keeps it):
//   - The core's fluid is switched off with setFlag(NX_FF_ENABLED, false) (slot 39) and emptied with removeAllParticles (slot 10).
//     A switched-off 2.6.4 fluid costs nothing and leaves the game's buffer alone (the disable test, 29 Dec 2026).
//   - A ux_fluid::Fluid with the core fluid's settings, read through its getters, and the visual solver for single pieces
//     (ux_fluid::single_pieces, as Mirror's Edge's glass) steps at each fetch with the time the game's simulate calls gave since the
//     last one; the scene link reads the level and the moving shapes with the 2.6.4 method numbers (slots264 below, each checked
//     against the core's code). The external acceleration is read every frame and given to it as its gravity (the core's fluid has
//     gravity off), so floors count as floors for the solver.
//   - Our emitter follows the core's emitter (read through its getters, read_em): its pose, shape, size, random position and
//     angle, speed, rate and lifetime. New particles start along the frame at a random time of it.
//   - The rows go into the game's own 2.6.4 buffer (PD264). Densities are SPH densities from the particles' neighbours (poly6,
//     the fluid's kernel radius and particle mass), self included, as the game's rendering needs real ones (MarkPremier, #64: zero
//     densities slowed it to a crawl). Before taking over, "own" spends the first seconds comparing that formula on the core's own
//     particles with the densities the core wrote, and logs how well they match.
//   - NxFluid::getWorldBounds (slot 55, the fluid class's table) returns our particles' bounds while ours is active.
// Leaving (the switch off, the game releasing the fluid, or any fault): ours is dropped and the core's fluid switched on again.
namespace own {
namespace uf=ux_fluid;
enum : unsigned { SCENE_GRAVITY=5, SCENE_SIMULATE=104, FLUID_METHOD=17, FLUID_STIFF=19, FLUID_VISC=21, FLUID_DAMP=23, FLUID_EXT_ACC=25,
                  FLUID_COLLISION=27, FLUID_REST_STATIC=29, FLUID_FRIC_STATIC=31, FLUID_REST_DYN=33, FLUID_FRIC_DYN=35, FLUID_RESPONSE=38,
                  FLUID_MAX=42, FLUID_KERNEL=43, FLUID_MOTION=44, FLUID_COLL_DIST=45, FLUID_PACKET=46, FLUID_PPM=47, FLUID_DENSITY=48,
                  FLUID_GROUP=52, FLUID_BOUNDS=55 };
enum : unsigned { EMF_ENABLED=1u<<4, FE_RECTANGULAR=1u<<0, FE_ELLIPSE=1u<<1, FE_PRESSURE=1u<<0, FE_FLOW=1u<<1 };

// The scene, actor and shape method numbers of the 2.6.4 core, as par_census.cpp's 2.6.4 layout has them. Each one the scene link
// calls was checked against the core's code (28-30 Dec 2026: the bytes each pops, and the shape getters behind the forwarding
// jumps; getGlobalPose 16 composes the actor's pose with the shape's).
scene_link::Slots slots264() {
    scene_link::Slots s;
    s.masks=false; s.scene_gravity=5; s.scene_group_flag=24; s.scene_nb_actors=37; s.scene_actors=38; s.scene_timing=57;
    s.actor_flag=25; s.actor_dynamic=26;
    s.sphere_radius=36; s.box_dims=36; s.plane=37; s.capsule_radius=37; s.capsule_height=39; s.mesh=37; s.convex=37;
    return s;
}

struct Own {
    void* core=nullptr; void* scene=nullptr; uf::Fluid* ours=nullptr; scene_link::Link* link=nullptr;
    bool active=false,failed=false,skip=false; DWORD seen=0,last_log=0,last_em=0,next_sample=0; unsigned samples=0;
    PD264 pd{}; uf::Config cfg;
    std::vector<void*> ems; std::vector<EmState> em_state;
    double carry=0; uint32_t rng=0x2640001u;
    unsigned frames=0,emitted=0,takeovers=0; double step_ms=0,dens_ms=0,max_ms=0; uint64_t lost_seen=0;
    float bounds[6]={0,0,0,0,0,0}; bool have_bounds=false;
    bool core_dens_zero=true,core_dens_seen=false,nodyn=false;   // the core wrote no density for any of its particles
};
Own g_own[4]; unsigned g_own_n;
bool g_on;                                                        // "own" in par_264_fluid.txt
// Diagnostic switches (30 Dec 2026: the first game run showed glitches the fluid-off run did not have: rigid bodies drawn as if
// at half the frame rate, grenade throws and soldiers stalling). par_264_fluid.txt is read again every 2 s while "own" is on, so
// each can be flipped during a match: nodyn (ours ignores moving shapes: the poses of 2,500 shapes are not read every frame),
// corebounds (getWorldBounds answers from the core's fluid), pause (ours off, the core's fluid back; so is a missing file),
// realdens (write SPH densities even where the core writes none).
volatile bool g_nodyn,g_corebounds,g_pause,g_realdens,g_file_present=true;
DWORD g_sample_ms=15000;                                          // how long the core's own densities are compared first
uf::Pool* g_pool;                                                 // never destroyed (as ux_fluid_host.inl's: workers live as long as the process)
struct Acc { void* scene; float dt; } g_acc[4];
typedef void (__fastcall* SimFn)(void*,void*,float);
typedef void (__fastcall* BoundsFn)(void*,void*,float*);
SimFn g_orig_sim; BoundsFn g_orig_bounds; void** g_fluid_vt;

double ms_since(const LARGE_INTEGER& t0) { LARGE_INTEGER t,f; QueryPerformanceCounter(&t); QueryPerformanceFrequency(&f); return 1000.0*(double)(t.QuadPart-t0.QuadPart)/(double)f.QuadPart; }
float rnd(Own& o) { uint32_t x=o.rng; x^=x<<13; x^=x>>17; x^=x<<5; o.rng=x; return (float)(x>>8)*(1.f/16777216.f); }
uf::V3 v3(const float* p) { return uf::V3{p[0],p[1],p[2]}; }

// SPH density of n particles (positions at pos with stride bytes), self included: m * 315/(64 pi h^9) * sum (h^2 - r^2)^3 over r < h.
// A hash grid of cells of side h; a bucket's entries are checked against the cell they belong to, so two cells that share a bucket
// are never counted twice.
void densities(const float* pos,unsigned stride,unsigned n,float h,float mass,float* out,unsigned out_stride) {
    static std::vector<int> cell; static std::vector<uint32_t> head,next;
    if (!n || !(h>0)) return;
    uint32_t size=1; while (size<n*2) size<<=1;
    cell.resize((size_t)n*3); head.assign(size,~0u); next.resize(n);
    auto P=[&](unsigned i) { return (const float*)((const char*)pos+(size_t)i*stride); };
    auto bucket=[&](int x,int y,int z) { return ((uint32_t)x*73856093u^(uint32_t)y*19349663u^(uint32_t)z*83492791u)&(size-1); };
    const float inv=1/h;
    for (unsigned i=0;i<n;++i) {
        const float* p=P(i); int* c=&cell[(size_t)i*3];
        c[0]=uf::ifloor(p[0]*inv); c[1]=uf::ifloor(p[1]*inv); c[2]=uf::ifloor(p[2]*inv);
        const uint32_t b=bucket(c[0],c[1],c[2]); next[i]=head[b]; head[b]=i;
    }
    const float h2=h*h,k=mass*315.f/(64.f*3.14159265f*h2*h2*h2*h2*h);
    for (unsigned i=0;i<n;++i) {
        const float* p=P(i); const int* c=&cell[(size_t)i*3]; float sum=0;
        for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) for (int dz=-1;dz<=1;++dz) {
            const int x=c[0]+dx,y=c[1]+dy,z=c[2]+dz;
            for (uint32_t j=head[bucket(x,y,z)];j!=~0u;j=next[j]) {
                const int* d=&cell[(size_t)j*3]; if (d[0]!=x || d[1]!=y || d[2]!=z) continue;
                const float* q=P(j); const float rx=p[0]-q[0],ry=p[1]-q[1],rz=p[2]-q[2],r2=rx*rx+ry*ry+rz*rz;
                if (r2<h2) { const float w=h2-r2; sum+=w*w*w; }
            }
        }
        *(float*)((char*)out+(size_t)i*out_stride)=k*sum;
    }
}

uf::ParticleData write_of(const PD264& s) {
    uf::ParticleData d{}; d.count=s.count; d.pos=s.pos; d.vel=s.vel; d.life=s.life; d.density=s.density; d.id=s.id; d.flags=s.flags;
    d.pos_stride=s.strides[0]; d.vel_stride=s.strides[1]; d.life_stride=s.strides[2]; d.density_stride=s.strides[3];
    d.id_stride=s.strides[4]; d.flags_stride=s.strides[5]; d.name=s.name; return d;
}
PD264 read_pd(void* f) { PD264 pd; memset(&pd,0,sizeof(pd)); vcall<PD264*>(f,FLUID_WRITE,&pd); return pd; }
unsigned read_fflags(void* f) { unsigned v=0; for (unsigned b=0;b<7;++b) if (vcall<int>(f,FLUID_GET_FLAG,1u<<b)&0xFF) v|=1u<<b; return v; }

uf::Config read_config(void* scene,void* f,const PD264& pd) {
    uf::Config c;
    c.max_particles=vcall<unsigned>(f,FLUID_MAX); if (pd.max && pd.max<c.max_particles) c.max_particles=pd.max;
    c.method=vcall<unsigned>(f,FLUID_METHOD); c.collision_method=vcall<unsigned>(f,FLUID_COLLISION); c.flags=read_fflags(f);
    c.rest_ppm=vcall<float>(f,FLUID_PPM); c.rest_density=vcall<float>(f,FLUID_DENSITY); c.kernel_mult=vcall<float>(f,FLUID_KERNEL);
    c.motion_mult=vcall<float>(f,FLUID_MOTION); c.coll_dist_mult=vcall<float>(f,FLUID_COLL_DIST); c.packet_mult=vcall<unsigned>(f,FLUID_PACKET);
    c.stiffness=vcall<float>(f,FLUID_STIFF); c.viscosity=vcall<float>(f,FLUID_VISC); c.damping=vcall<float>(f,FLUID_DAMP);
    vcall<uf::V3*>(f,FLUID_EXT_ACC,&c.ext_acc);
    c.rest_static=vcall<float>(f,FLUID_REST_STATIC); c.dfric_static=vcall<float>(f,FLUID_FRIC_STATIC);   // 2.6.4's "adhesion" is the friction
    c.rest_dyn=vcall<float>(f,FLUID_REST_DYN); c.dfric_dyn=vcall<float>(f,FLUID_FRIC_DYN); c.response=vcall<float>(f,FLUID_RESPONSE);
    c.group=(uint16_t)vcall<unsigned>(f,FLUID_GROUP);
    vcall<uf::V3*>(scene,SCENE_GRAVITY,&c.gravity);
    c.reserve=0; c.surface=0; c.fade_in=0; c.sfric_static=c.attr_static=c.sfric_dyn=c.attr_dyn=0;
    c.write=write_of(pd); c.packets=uf::PacketData{}; c.deletion=uf::IdData{}; c.creation=uf::IdData{};   // the game asks for neither id list nor packets
    c.threads=(unsigned)std::max(1,std::min(32,g_ctl->threads));
    uf::single_pieces(c.visual); c.visual.enabled=true;
    c.visual.limit_speed=true;        // the motion limit per step of the game (limit_step), as the core has it: 0.78 m per 0.0294 s step
    return c;
}
// The fluid's acceleration as our gravity: what the core's fluid feels (its gravity is off, NX_FF_DISABLE_GRAVITY), every frame.
void set_acceleration(Own& o,uf::Config& c) {
    uf::V3 ext{0,0,0}; vcall<uf::V3*>(o.core,FLUID_EXT_ACC,&ext);
    uf::V3 g=(o.cfg.flags&uf::FF_DISABLE_GRAVITY)?uf::V3{0,0,0}:o.cfg.gravity;
    c.gravity=g+ext; c.ext_acc=uf::V3{0,0,0}; c.flags&=~uf::FF_DISABLE_GRAVITY;
}

void bounds_of(Own& o) {
    const unsigned n=o.pd.count?*o.pd.count:0; o.have_bounds=n && o.pd.pos; if (!o.have_bounds) return;
    float lo[3],hi[3]; const float* p=o.pd.pos; for (int a=0;a<3;++a) lo[a]=hi[a]=p[a];
    for (unsigned i=1;i<n;++i) { p=(const float*)((const char*)o.pd.pos+(size_t)i*o.pd.strides[0]); for (int a=0;a<3;++a) { lo[a]=std::min(lo[a],p[a]); hi[a]=std::max(hi[a],p[a]); } }
    for (int a=0;a<3;++a) { o.bounds[a]=lo[a]; o.bounds[3+a]=hi[a]; }
}

void refresh_emitters(Own& o) {
    o.ems.clear(); o.em_state.clear();
    const unsigned ne=vcall<unsigned>(o.core,FLUID_NB_EMITTERS); if (!ne || ne>32) return;
    void** em=vcall<void**>(o.core,FLUID_EMITTERS); if (!em) return;
    for (unsigned j=0;j<ne;++j) if (em[j]) { o.ems.push_back(em[j]); o.em_state.push_back(read_em(em[j])); }
}
// Where a 2.6.4 emitter puts particles, and how many it can make in one of its steps (core+1CF7D0 and +1D0D20, read 1 Jan 2027). The
// core does not fill the emitter's area at random: it has a fixed grid of sites, rows half a spacing apart in turn, one rest spacing
// between sites. In a step it wants rate * step particles and goes over the grid floor(wanted / sites) + 1 times, one particle a site,
// leaving out the sites outside an ellipse - but it counts those as sites. When the ellipse's sites run out the rest is not made, and
// not made up for later. Eastern Weapons' emitter: 8 x 10 sites, 37 in the ellipse, so 37 a step of 0.0294 s where the rate asks for
// 58.8: 1,260 a second, not 2,000 (the first count of every session is 74, and its largest burst was 5,032 = 37 x 34 steps x 4 s).
struct Sites { float dx=0,dy=0,ppm=0; unsigned shape=~0u,all=0; std::vector<uf::V3> at; };
void find_sites(Sites& g,const EmState& s,float ppm) {
    if (g.dx==s.dx && g.dy==s.dy && g.ppm==ppm && g.shape==s.shape) return;
    g.dx=s.dx; g.dy=s.dy; g.ppm=ppm; g.shape=s.shape; g.all=0; g.at.clear(); if (!(ppm>0) || !(s.dx>=0) || !(s.dy>=0)) return;
    float col=1/ppm,row=1.7320508f*col*.5f; const float half=col*.5f;
    if (s.dx/col>512 || s.dy/row>512) return;                       // no sensible grid: the whole rate, over the whole area
    unsigned nx=2*(unsigned)(s.dx/col),ny=2*(unsigned)(s.dy/row); if (!nx || !ny) { nx=ny=1; col=row=0; }
    const float edge=nx>1?.5f-1.f/(nx-1):.5f,x0=(nx-.5f)*.5f,y0=(ny-1.f)*.5f; g.all=nx*ny;
    for (unsigned x=0;x<nx;++x) for (unsigned y=0;y<ny;++y) {
        const float off=(y&1)?(col>0?half:0.f):0.f,ex=(x+off-x0)/nx,ey=(y-y0)*(.5f*1.7320508f)/ny;   // (the core adds the offset in metres here)
        if (!(s.shape&FE_RECTANGULAR) && !(ex*ex+ey*ey<edge*edge)) continue;
        g.at.push_back(uf::V3{x*col+off-x0*col,y*row-y0*row,0});
    }
}
// The particles a second the core makes of the rate asked for, at its own step. It wants a whole number each step and carries the
// fraction over, so the wanted number goes back and forth between two values, and the passes over the grid may too: their average.
float core_rate(const Sites& g,float rate,float core_step) {
    if (!g.all || !(core_step>0)) return rate;
    const float want=std::min(rate*core_step,60000.f); const unsigned n=(unsigned)want; const float part=want-n;
    auto made=[&](unsigned k) { return (float)std::min((size_t)k,(k/g.all+1)*g.at.size()); };
    return std::min(rate,(made(n)*(1-part)+made(n+1)*part)/core_step);
}
// The particles the core's emitters would have made in dt seconds. A particle leaves from a site of the emitter's plane, plus up to the
// random position on each local axis, along local z, tilted by up to the random angle, at the emitter's speed. The core makes a step's
// particles at once; ours leave at a random time of the frame (and have moved that far by its end), as many a second.
unsigned emit(Own& o,float dt) {
    static Sites sites[32]; unsigned which=0;
    static std::vector<float> pos,vel,life; pos.clear(); vel.clear(); life.clear();
    for (const EmState& s:o.em_state) {
        if (!(s.flags&EMF_ENABLED) || !(s.rate>=0) || !(s.speed>=0)) continue;
        float rate=s.rate;
        if (!(s.type&FE_FLOW)) {                                    // constant pressure: as many as fill the stream at the rest spacing
            const float area=(s.shape&FE_ELLIPSE)?3.14159265f*s.dx*s.dy:4*s.dx*s.dy,ppm=o.cfg.rest_ppm;
            rate=area*s.speed*ppm*ppm*ppm;
        }
        Sites& g=sites[which++%32]; const bool flow=(s.type&FE_FLOW)!=0; if (flow) { find_sites(g,s,o.cfg.rest_ppm); rate=core_rate(g,rate,o.cfg.visual.limit_step); }
        const bool on_sites=flow && !g.at.empty();
        o.carry+=(double)rate*dt; unsigned n=(unsigned)o.carry; o.carry-=n; if (n>4096) n=4096;
        const float* m=s.pose.m; const uf::V3 ax{m[0],m[3],m[6]},ay{m[1],m[4],m[7]},az{m[2],m[5],m[8]},t{s.pose.t.x,s.pose.t.y,s.pose.t.z};
        const float cmin=cosf(std::min(std::max(s.rand_angle,0.f),3.14159265f));
        for (unsigned i=0;i<n;++i) {
            float lx,ly;
            if (on_sites) { const uf::V3& a=g.at[std::min((size_t)(rnd(o)*g.at.size()),g.at.size()-1)]; lx=a.x; ly=a.y; }
            else if (s.shape&FE_RECTANGULAR) { lx=(2*rnd(o)-1)*s.dx; ly=(2*rnd(o)-1)*s.dy; }
            else { const float r=sqrtf(rnd(o)),a=6.2831853f*rnd(o); lx=r*cosf(a)*s.dx; ly=r*sinf(a)*s.dy; }
            lx+=(2*rnd(o)-1)*s.rand_pos.x; ly+=(2*rnd(o)-1)*s.rand_pos.y; const float lz=(2*rnd(o)-1)*s.rand_pos.z;
            const float ct=1-(1-cmin)*rnd(o),st=sqrtf(std::max(0.f,1-ct*ct)),ph=6.2831853f*rnd(o);
            const uf::V3 dir=az*ct+(ax*cosf(ph)+ay*sinf(ph))*st,v=dir*s.speed;
            const uf::V3 x=t+ax*lx+ay*ly+az*lz+v*(rnd(o)*dt);
            pos.insert(pos.end(),{x.x,x.y,x.z}); vel.insert(vel.end(),{v.x,v.y,v.z}); life.push_back(s.life);
        }
    }
    uint32_t n=(uint32_t)life.size(); if (!n) return 0;
    uf::ParticleData in{}; in.count=&n; in.pos=pos.data(); in.vel=vel.data(); in.life=life.data(); in.pos_stride=in.vel_stride=12; in.life_stride=4;
    return o.ours->add(in,true);
}

bool fluid_listed(void* scene,void* f) {
    const unsigned nf=vcall<unsigned>(scene,SCENE_NB_FLUIDS); if (!nf || nf>8) return false;
    void** fl=vcall<void**>(scene,SCENE_FLUIDS); if (!fl) return false;
    for (unsigned k=0;k<nf;++k) if (fl[k]==f) return true;
    return false;
}

void give_back(Own& o,const char* why) {
    if (o.ours) { o.ours->destroy(); o.ours=nullptr; }
    if (o.active) {
        o.active=false; o.have_bounds=false;
        if (o.pd.count) *o.pd.count=0;                              // the core writes its own rows from its next fetch on
        vcall<void>(o.core,FLUID_SET_FLAG,(unsigned)FF_ENABLED,true);
        logf_("par/264 own fluid: fluid %p back to the PhysX core (%s); getFlag ENABLED now %d",o.core,why,vcall<int>(o.core,FLUID_GET_FLAG,(unsigned)FF_ENABLED)&0xFF);
    }
}
// The game's fluid is gone (released, or its scene's level changed): nothing of it is called again.
void forget(Own& o,const char* why) {
    if (o.ours) { o.ours->destroy(); o.ours=nullptr; }
    if (o.active) logf_("par/264 own fluid: fluid %p %s; ours dropped",o.core,why);
    o.active=false; o.have_bounds=false; o.core=nullptr; o.skip=false; o.failed=false;
}

// Once per level read: which shapes have which flags (2.6.4 NxShapeFlag bits 0-15 and NxActorFlag bits 0-7), and every drain or
// skipped shape with its bounds - the census counted 6 drains where the scene link found 2, with 19 shapes left out by flags.
void log_shapes(void* scene) {
    const unsigned na=vcall<unsigned>(scene,37); void** actors=na?vcall<void**>(scene,38):nullptr; if (!actors) return;
    unsigned bits[16]={0},abits[8]={0},shown=0,total=0;
    for (unsigned i=0;i<na;++i) {
        void* a=actors[i]; if (!a) continue; unsigned af=0; for (unsigned b=0;b<8;++b) if (vcall<int>(a,25,1u<<b)&0xFF) { af|=1u<<b; ++abits[b]; }
        const bool dyn=(vcall<int>(a,26)&0xFF)!=0; const unsigned ns=vcall<unsigned>(a,19); void** sh=ns?vcall<void**>(a,20):nullptr; if (!sh || ns>64) continue;
        for (unsigned k=0;k<ns;++k) {
            void* x=sh[k]; if (!x) continue; ++total; unsigned f=0; for (unsigned b=0;b<16;++b) if (vcall<int>(x,6,1u<<b)) { f|=1u<<b; ++bits[b]; }
            if (((f&(1u<<8)) || (f&0x417) || (af&9)) && shown<40) {
                float bb[6]; vcall<float*>(x,4,bb); ++shown;
                logf_("par/264 own fluid:   shape %p type %u %s, flags 0x%04X, actor flags 0x%02X, bounds (%.1f %.1f %.1f)..(%.1f %.1f %.1f)",x,vcall<unsigned>(x,23),dyn?"dynamic":"static",f,af,bb[0],bb[1],bb[2],bb[3],bb[4],bb[5]);
            }
        }
    }
    char line[512]; int n=snprintf(line,sizeof(line),"par/264 own fluid: %u shapes; shapes with each flag bit:",total);
    for (unsigned b=0;b<16;++b) if (bits[b]) n+=snprintf(line+n,sizeof(line)-n," %u:%u",b,bits[b]);
    n+=snprintf(line+n,sizeof(line)-n,"; actors with each flag bit:"); for (unsigned b=0;b<8;++b) if (abits[b]) n+=snprintf(line+n,sizeof(line)-n," %u:%u",b,abits[b]);
    logf_("%s",line);
}
bool seh_rebuild(scene_link::Link* l) { __try { l->rebuild(); return true; } __except(EXCEPTION_EXECUTE_HANDLER) { return false; } }

void take(Own& o) {
    o.pd=read_pd(o.core); if (!o.pd.count || !o.pd.pos) { o.skip=true; logf_("par/264 own fluid: fluid %p has no position buffer - left to the core",o.core); return; }
    o.cfg=read_config(o.scene,o.core,o.pd);
    if (!o.link || o.link->scene()!=o.scene || o.link->group()!=o.cfg.group) {
        delete o.link; o.link=new scene_link::Link(o.scene,slots264(),o.cfg.group); o.link->build_threads=o.cfg.threads;
        LARGE_INTEGER t0; QueryPerformanceCounter(&t0);
        if (!seh_rebuild(o.link)) { delete o.link; o.link=nullptr; o.failed=true; logf_("par/264 own fluid: reading the scene's shapes failed - left to the core"); return; }
        const scene_link::Stats& s=o.link->stats;
        logf_("par/264 own fluid: level read in %.0f ms: %u actors, %u shapes: %u planes, %u spheres, %u boxes, %u capsules, %u meshes, %u convexes, %u triangles; %u dynamic, %u drains; left out %u by flags, %u by group, %u of other kinds, %u kinematic meshes",
              ms_since(t0),s.actors,s.shapes,s.planes,s.spheres,s.boxes,s.capsules,s.meshes,s.convexes,s.triangles,s.dynamic,s.drains,s.skipped_flags,s.skipped_group,s.skipped_type,s.dynamic_meshes);
        log_shapes(o.scene);
        float step=0; unsigned iter=0,method=~0u; o.link->timing(step,iter,method);
        if (method==scene_link::TIMESTEP_FIXED && step>=.001f && step<=1) o.cfg.visual.limit_step=step;
        logf_("par/264 own fluid: scene timing: step %.4f s, at most %u substeps, method %u",step,iter,method);
    }
    if (!(o.cfg.visual.limit_step>0)) o.cfg.visual.limit_step=1/60.f;   // unreadable timing: the 60 Hz step
    if (!g_pool) g_pool=new uf::Pool(o.cfg.threads);
    uf::Config c=o.cfg; set_acceleration(o,c);
    o.ours=uf::Fluid::create(c,&o.link->world,o.scene,g_pool);
    vcall<void>(o.core,FLUID_SET_FLAG,(unsigned)FF_ENABLED,false); vcall<void>(o.core,FLUID_REMOVE_ALL); *o.pd.count=0;
    refresh_emitters(o); o.last_em=o.last_log=GetTickCount(); o.carry=0; o.active=true; ++o.takeovers;
    o.frames=o.emitted=0; o.step_ms=o.dens_ms=o.max_ms=0;
    logf_("par/264 own fluid: fluid %p taken over (UnhobbleX+ experiment, not the PhysX solver): %u particles at most, method %u, collision %u, flags 0x%X, %.2f per metre, density %.1f, kernel %.2f, motion %.2f, collision distance %.3f, restitution %.2f / %.2f, friction %.2f / %.2f, acceleration (%.2f %.2f %.2f), %u emitters, %u threads; core fluid switched off (getFlag ENABLED %d)",
          o.core,c.max_particles,c.method,c.collision_method,o.cfg.flags,c.rest_ppm,c.rest_density,c.kernel_mult,c.motion_mult,c.coll_dist_mult,
          c.rest_static,c.rest_dyn,c.dfric_static,c.dfric_dyn,c.gravity.x,c.gravity.y,c.gravity.z,(unsigned)o.ems.size(),c.threads,
          vcall<int>(o.core,FLUID_GET_FLAG,(unsigned)FF_ENABLED)&0xFF);
}

bool seh_step(uf::Fluid* f,float dt) { __try { f->step(dt); return true; } __except(EXCEPTION_EXECUTE_HANDLER) { return false; } }

void step(Own& o,float dt) {
    const DWORD now=GetTickCount();
    const PD264 pd=read_pd(o.core);
    if (!pd.count || !pd.pos) { give_back(o,"the game's buffer is gone"); o.skip=true; return; }
    if (memcmp(&pd,&o.pd,sizeof(pd))) { o.pd=pd; o.ours->cfg.write=write_of(pd); }
    if (now-o.last_em>=250) { refresh_emitters(o); o.last_em=now; }
    if (!(dt>0)) return;                                           // a fetch without a simulate: the rows stay as they are
    LARGE_INTEGER t0; QueryPerformanceCounter(&t0);
    set_acceleration(o,o.ours->cfg);
    if (g_nodyn!=o.nodyn) { o.nodyn=g_nodyn; o.ours->cfg.collision_method=o.nodyn?o.cfg.collision_method&~(uint32_t)uf::COLLIDE_DYNAMIC:o.cfg.collision_method;
        logf_("par/264 own fluid: SWITCH nodyn %s: moving shapes %s",o.nodyn?"on":"off",o.nodyn?"not read, ours ignores them":"read every frame again"); }
    if (!o.nodyn && o.link->update(dt)==scene_link::Link::static_reread) logf_("par/264 own fluid: the level's static actors changed - read again (%u triangles)",o.link->stats.triangles);
    if (!seh_step(o.ours,dt)) { o.ours=nullptr; o.failed=true; give_back(o,"our step faulted; ours is left alone"); return; }   // (not destroyed: it may be half-way through)
    o.emitted+=emit(o,dt);
    o.ours->publish();
    LARGE_INTEGER t1; QueryPerformanceCounter(&t1);
    const unsigned n=*o.pd.count;
    const bool zero=o.core_dens_zero && o.core_dens_seen && !g_realdens;   // as the core: Eastern Weapons' fluid gets no densities
    if (n && o.pd.density && zero) for (unsigned i=0;i<n;++i) *(float*)((char*)o.pd.density+(size_t)i*o.pd.strides[3])=0;
    else if (n && o.pd.density) densities(o.pd.pos,o.pd.strides[0],n,o.cfg.kernel_mult/o.cfg.rest_ppm,o.cfg.rest_density/(o.cfg.rest_ppm*o.cfg.rest_ppm*o.cfg.rest_ppm),o.pd.density,o.pd.strides[3]);
    bounds_of(o);
    const double all=ms_since(t0),dens=ms_since(t1); o.step_ms+=all; o.dens_ms+=dens; o.max_ms=std::max(o.max_ms,all); ++o.frames;
    if (now-o.last_log>=5000 && o.frames) {
        const uf::Fluid::VisualStats& v=o.ours->visual_stats; double dsum=0; unsigned dn=0;
        if (o.pd.density) for (unsigned i=0;i<n;i+=std::max(1u,n/256)) { dsum+=*(const float*)((const char*)o.pd.density+(size_t)i*o.pd.strides[3]); ++dn; }
        logf_("par/264 own fluid: %u particles, %u emitted and %llu left the level in %.1f s; %.2f ms a frame (most %.2f), density pass %.2f ms; %u asleep, mean density %.1f; acceleration (%.2f %.2f %.2f); bounds %.0f x %.0f x %.0f m; switches%s%s%s%s",
              n,o.emitted,(unsigned long long)(v.lost-o.lost_seen),(now-o.last_log)/1000.0,o.step_ms/o.frames,o.max_ms,o.dens_ms/o.frames,v.sleeping,dn?dsum/dn:0.0,
              o.ours->cfg.gravity.x,o.ours->cfg.gravity.y,o.ours->cfg.gravity.z,o.bounds[3]-o.bounds[0],o.bounds[4]-o.bounds[1],o.bounds[5]-o.bounds[2],
              o.nodyn?" nodyn":"",g_corebounds?" corebounds":"",zero?" zero-density":" sph-density",g_realdens?" realdens":"");
        o.lost_seen=v.lost; o.last_log=now; o.frames=o.emitted=0; o.step_ms=o.dens_ms=o.max_ms=0;
    }
}

// Before taking over: the density formula on the core's own particles against the densities the core wrote for them.
void sample_core(Own& o) {
    const DWORD now=GetTickCount(); if (now<o.next_sample || o.samples>=15) return; o.next_sample=now+1000;
    const PD264 pd=read_pd(o.core); const unsigned n=pd.count?*pd.count:0; if (!n || !pd.pos || !pd.density) return;
    const float ppm=vcall<float>(o.core,FLUID_PPM),rho=vcall<float>(o.core,FLUID_DENSITY),kern=vcall<float>(o.core,FLUID_KERNEL);
    static std::vector<float> mine; mine.resize(n);
    densities(pd.pos,pd.strides[0],n,kern/ppm,rho/(ppm*ppm*ppm),mine.data(),4);
    double sc=0,sm=0,dev=0,worst=0; unsigned used=0;
    for (unsigned i=0;i<n;++i) {
        const float c=*(const float*)((const char*)pd.density+(size_t)i*pd.strides[3]); if (!(c>0)) continue;
        const double r=fabs(mine[i]/c-1); sc+=c; sm+=mine[i]; dev+=r; worst=std::max(worst,r); ++used;
    }
    ++o.samples; o.core_dens_seen=true; if (used) o.core_dens_zero=false;
    logf_("par/264 own fluid: density check on the core's %u particles (%u with a density): core mean %.1f, ours %.1f, mean difference %.1f%%, largest %.1f%%",
          n,used,used?sc/used:0.0,used?sm/used:0.0,used?100*dev/used:0.0,100*worst);
}

void install_fluid(void* f);
float take_dt(void* scene) { for (Acc& a:g_acc) if (a.scene==scene) { const float d=a.dt; a.dt=0; return d; } return 0; }

void frame(void* scene) {
    const float dt=std::min(take_dt(scene),.1f);
    for (unsigned i=0;i<g_own_n;++i) { Own& o=g_own[i]; if (o.core && o.scene==scene && !fluid_listed(scene,o.core)) forget(o,"was released by the game"); }
    const unsigned nf=vcall<unsigned>(scene,SCENE_NB_FLUIDS); if (!nf || nf>8) return;
    void** fl=vcall<void**>(scene,SCENE_FLUIDS); if (!fl) return;
    const bool want=g_ctl->enabled!=0 && !g_pause && g_file_present; const DWORD now=GetTickCount();
    for (unsigned k=0;k<nf;++k) {
        void* f=fl[k]; if (!f) continue;
        Own* o=nullptr; for (unsigned i=0;i<g_own_n;++i) if (g_own[i].core==f) o=&g_own[i];
        if (!o) {
            for (unsigned i=0;i<g_own_n && !o;++i) if (!g_own[i].core) o=&g_own[i];
            if (!o) { if (g_own_n>=4) continue; o=&g_own[g_own_n++]; }
            install_fluid(f); if (!g_on) return;
            o->core_dens_zero=true; o->core_dens_seen=false; o->nodyn=false;
            o->core=f; o->scene=scene; o->seen=now; o->next_sample=now+std::min<DWORD>(2000,g_sample_ms/3); o->samples=0; o->active=false; o->failed=false;
            o->skip=(vcall<unsigned>(f,FLUID_METHOD)&uf::NO_INTERACTION)==0;
            logf_(o->skip?"par/264 own fluid: fluid %p interacts (SPH): left to the core":"par/264 own fluid: fluid %p seen; the core runs it for the first %lu s while its densities are compared",f,g_sample_ms/1000);
        }
        if (o->skip || o->failed) continue;
        if (!o->active) { if (now-o->seen<g_sample_ms) { sample_core(*o); continue; } if (want) take(*o); continue; }
        if (!want) { give_back(*o,!g_ctl->enabled?"UnhobbleX switched off":!g_file_present?"par_264_fluid.txt removed":"SWITCH pause"); continue; }
        step(*o,dt);
    }
}
void fail_all() {
    for (unsigned i=0;i<g_own_n;++i) { Own& o=g_own[i]; o.failed=true; o.ours=nullptr; if (o.active) __try { give_back(o,"a fault"); } __except(EXCEPTION_EXECUTE_HANDLER) {} }
}
bool seh_frame(void* scene,DWORD* code) { __try { frame(scene); return true; } __except(*code=GetExceptionCode(),EXCEPTION_EXECUTE_HANDLER) { return false; } }
void guarded_frame(void* scene) {
    DWORD code=0; if (seh_frame(scene,&code)) return;
    if (code==0xE0264001) logf_("par/264 own fluid: method %ld popped %ld arguments, not the number passed - own fluid off",g_bad_slot/100,g_bad_slot%100);
    else logf_("par/264 own fluid: exception %08lX - own fluid off, the core's fluid is back",code);
    g_on=false; fail_all();
}

void __fastcall hook_sim(void* scene,void* edx,float dt) {
    if (dt>0 && dt<1) { Acc* a=nullptr; for (Acc& x:g_acc) if (x.scene==scene) a=&x; if (!a) for (Acc& x:g_acc) if (!x.scene) { x.scene=scene; a=&x; break; } if (a) a->dt+=dt; }
    g_orig_sim(scene,edx,dt);
}
void __fastcall hook_bounds(void* f,void* edx,float* b) {
    if (!g_corebounds) for (unsigned i=0;i<g_own_n;++i) { const Own& o=g_own[i]; if (o.core==f && o.active && o.have_bounds) { memcpy(b,o.bounds,24); return; } }
    g_orig_bounds(f,edx,b);
}
bool wrap(void** vt,unsigned slot,void* hook,void** orig) {
    void* cur=vt[slot]; DWORD old; if (!VirtualProtect(&vt[slot],sizeof(void*),PAGE_READWRITE,&old)) return false;
    *orig=cur; const bool ok=InterlockedCompareExchangePointer(&vt[slot],hook,cur)==cur; VirtualProtect(&vt[slot],sizeof(void*),old,&old); return ok;
}
// With the fetch: simulate (for the time it gives) on the scene's table. The fluid's table is wrapped when the first fluid is seen.
bool install_scene(void** svt) {
    if (!wrap(svt,SCENE_SIMULATE,(void*)hook_sim,(void**)&g_orig_sim)) { logf_("par/264 own fluid: cannot wrap simulate - own fluid off"); g_on=false; return false; }
    logf_("par/264 own fluid: requested (UnhobbleX+ experiment: our own fluid instead of the core's while UnhobbleX is on), simulate wrapped");
    return true;
}
void install_fluid(void* f) {
    void** vt=*(void***)f; if (g_fluid_vt) return; g_fluid_vt=vt;
    if (!wrap(vt,FLUID_BOUNDS,(void*)hook_bounds,(void**)&g_orig_bounds)) { logf_("par/264 own fluid: cannot wrap getWorldBounds - own fluid off"); g_on=false; }
}
// From the fps thread every 2 s while "own" is on: the switches above.
void live_read(const char* dir) {
    static DWORD last; const DWORD now=GetTickCount(); if (now-last<2000) return; last=now;
    char p[MAX_PATH*2]; snprintf(p,sizeof(p),"%spar_264_fluid.txt",dir);
    bool nodyn=false,cb=false,pause=false,rd=false,present=false;
    if (FILE* fp=fopen(p,"r")) { present=true; char line[64]; while (fgets(line,sizeof(line),fp)) {
        if (!strncmp(line,"nodyn",5)) nodyn=true; else if (!strncmp(line,"corebounds",10)) cb=true; else if (!strncmp(line,"pause",5)) pause=true; else if (!strncmp(line,"realdens",8)) rd=true; } fclose(fp); }
    if (present!=g_file_present || nodyn!=g_nodyn || cb!=g_corebounds || pause!=g_pause || rd!=g_realdens)
        logf_("par/264 own fluid: SWITCHES now:%s%s%s%s%s%s",present?"":" (file gone: ours off)",nodyn?" nodyn":"",cb?" corebounds":"",pause?" pause":"",rd?" realdens":"",(!nodyn&&!cb&&!pause&&!rd&&present)?" none":"");
    g_file_present=present; g_nodyn=nodyn; g_corebounds=cb; g_pause=pause; g_realdens=rd;
}
} // namespace own

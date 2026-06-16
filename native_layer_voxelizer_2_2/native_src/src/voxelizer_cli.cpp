// voxelizer_cli.cpp
// Native voxelizer core for Blender add-on.
// Version 2.2.0. C++20. Optional CGAL backend for constrained Delaunay triangulation.
// The geometry path is exact in grid topology: voxel faces are merged by layer and triangulated using CGAL when enabled.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cctype>
#include <fstream>
#include <iostream>
#include <limits>
#include <list>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef VOXELIZER_USE_CGAL
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Constrained_Delaunay_triangulation_2.h>
#include <CGAL/Triangulation_vertex_base_2.h>
#include <CGAL/Triangulation_face_base_with_info_2.h>
#include <CGAL/Constrained_triangulation_face_base_2.h>
#include <CGAL/Triangulation_data_structure_2.h>
#endif

static constexpr double EPS = 1e-9;
static constexpr int MAX_HITS_PER_VOXEL = 48;

struct Vec2 { double x = 0, y = 0; };
struct Vec3 { double x = 0, y = 0, z = 0; };
struct Color4 { float r=0.8f, g=0.8f, b=0.8f, a=1.0f; };

static Vec3 operator+(const Vec3&a,const Vec3&b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
static Vec3 operator-(const Vec3&a,const Vec3&b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
static Vec3 operator*(const Vec3&a,double s){return {a.x*s,a.y*s,a.z*s};}
static Vec3 operator/(const Vec3&a,double s){return {a.x/s,a.y/s,a.z/s};}
static double dot(const Vec3&a,const Vec3&b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static Vec3 cross(const Vec3&a,const Vec3&b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
static double len2(const Vec3&a){return dot(a,a);} 
static double len(const Vec3&a){return std::sqrt(len2(a));}
static Vec3 normalize(const Vec3&a){ double l=len(a); return l<EPS?Vec3{0,0,0}:a/l; }

struct IVec3 { int x=0,y=0,z=0; };
struct IVec2 { int x=0,y=0; };
struct Edge2 { IVec2 a,b; };

static bool operator==(const IVec3&a,const IVec3&b){return a.x==b.x&&a.y==b.y&&a.z==b.z;}
static bool operator==(const IVec2&a,const IVec2&b){return a.x==b.x&&a.y==b.y;}
static bool operator<(const IVec2&a,const IVec2&b){ if(a.x!=b.x) return a.x<b.x; return a.y<b.y; }
static bool operator<(const IVec3&a,const IVec3&b){ if(a.x!=b.x) return a.x<b.x; if(a.y!=b.y)return a.y<b.y; return a.z<b.z; }

struct HashIVec3 {
    size_t operator()(const IVec3&v) const noexcept {
        uint64_t x = static_cast<uint32_t>(v.x);
        uint64_t y = static_cast<uint32_t>(v.y);
        uint64_t z = static_cast<uint32_t>(v.z);
        uint64_t h = x * 0x9E3779B185EBCA87ull ^ y * 0xC2B2AE3D27D4EB4Full ^ z * 0x165667B19E3779F9ull;
        h ^= (h >> 33); h *= 0xff51afd7ed558ccdull; h ^= (h >> 33); h *= 0xc4ceb9fe1a85ec53ull; h ^= (h >> 33);
        return static_cast<size_t>(h);
    }
};
struct HashIVec2 {
    size_t operator()(const IVec2&v) const noexcept {
        uint64_t x = static_cast<uint32_t>(v.x);
        uint64_t y = static_cast<uint32_t>(v.y);
        uint64_t h = x * 0x9E3779B185EBCA87ull ^ y * 0xC2B2AE3D27D4EB4Full;
        h ^= (h >> 33); h *= 0xff51afd7ed558ccdull; h ^= (h >> 33);
        return static_cast<size_t>(h);
    }
};

struct ImageData {
    uint32_t width=0, height=0;
    std::vector<float> pixels; // RGBA float linear-ish from Blender
};
struct MaterialData {
    Color4 base;
    int32_t image_id=-1;
};
struct SourceTri {
    Vec3 p0w,p1w,p2w;
    Vec3 p0,p1,p2; // grid
    Vec3 normal;
    Vec2 uv0,uv1,uv2;
    int32_t material_id=-1;
};

struct JobSettings {
    double voxel_size=0.25;
    Vec3 grid_origin{0,0,0};
    double area_threshold=0.01;
    int32_t max_voxels=300000;
    int32_t thread_count=0;
    int32_t reduction_mode=1; // 0 raw, 1 contour with fallback, 2 greedy
    int32_t color_mode=1; // 0 none, 1 atlas
    int32_t texels_per_voxel=8;
    int32_t tile_padding=2;
    int32_t dilate_pixels=4;
    int32_t max_texture_size=8192;
    int32_t material_voxelized=0; // 0 continuous texture sampling, 1 one color per exposed voxel face cell
};

struct JobData {
    JobSettings s;
    std::vector<SourceTri> tris;
    std::vector<MaterialData> materials;
    std::vector<ImageData> images;
};

// ---------------- binary IO ----------------
template<typename T>
static void read_exact(std::istream&is,T&v){ if(!is.read(reinterpret_cast<char*>(&v),sizeof(T))) throw std::runtime_error("Unexpected end of file"); }
template<typename T>
static void write_exact(std::ostream&os,const T&v){ if(!os.write(reinterpret_cast<const char*>(&v),sizeof(T))) throw std::runtime_error("Write failed"); }
static std::string read_magic_string(std::istream& is) {
    char m[8];
    if(!is.read(m, 8)) throw std::runtime_error("Missing magic");
    return std::string(m, m + 8);
}
static void write_magic(std::ostream&os,const char* m){ if(!os.write(m,8)) throw std::runtime_error("Write failed"); }

static JobData read_job(const std::string& path) {
    std::ifstream is(path, std::ios::binary);
    if(!is) throw std::runtime_error("Cannot open input job: " + path);
    std::string magic = read_magic_string(is);
    bool job_v11 = (magic == std::string("VXJOB11\0", 8));
    bool job_v10 = (magic == std::string("VXJOB10\0", 8));
    if(!job_v11 && !job_v10) throw std::runtime_error("Bad job file magic; expected VXJOB11 or VXJOB10");
    JobData job;
    read_exact(is, job.s.voxel_size);
    read_exact(is, job.s.grid_origin.x); read_exact(is, job.s.grid_origin.y); read_exact(is, job.s.grid_origin.z);
    read_exact(is, job.s.area_threshold);
    read_exact(is, job.s.max_voxels);
    read_exact(is, job.s.thread_count);
    read_exact(is, job.s.reduction_mode);
    read_exact(is, job.s.color_mode);
    read_exact(is, job.s.texels_per_voxel);
    read_exact(is, job.s.tile_padding);
    read_exact(is, job.s.dilate_pixels);
    read_exact(is, job.s.max_texture_size);
    if(job_v11) read_exact(is, job.s.material_voxelized);
    uint32_t tri_count=0, mat_count=0, img_count=0;
    read_exact(is, tri_count); read_exact(is, mat_count); read_exact(is, img_count);
    job.materials.resize(mat_count);
    for(auto& m: job.materials) {
        read_exact(is,m.base.r); read_exact(is,m.base.g); read_exact(is,m.base.b); read_exact(is,m.base.a); read_exact(is,m.image_id);
    }
    job.images.resize(img_count);
    for(auto& img: job.images) {
        read_exact(is,img.width); read_exact(is,img.height);
        uint64_t count = static_cast<uint64_t>(img.width) * static_cast<uint64_t>(img.height) * 4ull;
        if(count > 1024ull*1024ull*1024ull) throw std::runtime_error("Image too large");
        img.pixels.resize(static_cast<size_t>(count));
        if(count) is.read(reinterpret_cast<char*>(img.pixels.data()), static_cast<std::streamsize>(count*sizeof(float)));
        if(!is) throw std::runtime_error("Image read failed");
    }
    job.tris.resize(tri_count);
    for(auto& t: job.tris) {
        read_exact(is,t.p0w.x); read_exact(is,t.p0w.y); read_exact(is,t.p0w.z);
        read_exact(is,t.p1w.x); read_exact(is,t.p1w.y); read_exact(is,t.p1w.z);
        read_exact(is,t.p2w.x); read_exact(is,t.p2w.y); read_exact(is,t.p2w.z);
        read_exact(is,t.normal.x); read_exact(is,t.normal.y); read_exact(is,t.normal.z);
        read_exact(is,t.uv0.x); read_exact(is,t.uv0.y);
        read_exact(is,t.uv1.x); read_exact(is,t.uv1.y);
        read_exact(is,t.uv2.x); read_exact(is,t.uv2.y);
        read_exact(is,t.material_id);
        auto to_grid=[&](const Vec3&w)->Vec3{return {(w.x-job.s.grid_origin.x)/job.s.voxel_size,(w.y-job.s.grid_origin.y)/job.s.voxel_size,(w.z-job.s.grid_origin.z)/job.s.voxel_size};};
        t.p0=to_grid(t.p0w); t.p1=to_grid(t.p1w); t.p2=to_grid(t.p2w);
    }
    return job;
}

// ---------------- triangle/box overlap ----------------
static bool plane_box_overlap(const Vec3& normal, const Vec3& vert, const Vec3& maxbox) {
    Vec3 vmin, vmax;
    const double* n=&normal.x; const double* v=&vert.x; const double* m=&maxbox.x; double* vminp=&vmin.x; double* vmaxp=&vmax.x;
    for(int q=0;q<3;q++) {
        if(n[q] > 0.0) { vminp[q] = -m[q] - v[q]; vmaxp[q] = m[q] - v[q]; }
        else { vminp[q] = m[q] - v[q]; vmaxp[q] = -m[q] - v[q]; }
    }
    if(dot(normal,vmin) > 0.0) return false;
    return dot(normal,vmax) >= 0.0;
}
static bool axis_overlap(const Vec3& axis, const Vec3& v0,const Vec3&v1,const Vec3&v2,const Vec3& half) {
    if(len2(axis)<EPS) return true;
    double p0=dot(v0,axis), p1=dot(v1,axis), p2=dot(v2,axis);
    double mn=std::min({p0,p1,p2}), mx=std::max({p0,p1,p2});
    double r=half.x*std::abs(axis.x)+half.y*std::abs(axis.y)+half.z*std::abs(axis.z);
    return !(mn>r || mx<-r);
}
static bool tri_box_overlap(const Vec3& center, const Vec3& half, const std::array<Vec3,3>& tri) {
    Vec3 v0=tri[0]-center, v1=tri[1]-center, v2=tri[2]-center;
    Vec3 e0=v1-v0, e1=v2-v1, e2=v0-v2;
    const Vec3 axes[3]={{1,0,0},{0,1,0},{0,0,1}};
    for(const auto&e:{e0,e1,e2}) for(const auto&a:axes) if(!axis_overlap(cross(e,a),v0,v1,v2,half)) return false;
    const double* p0=&v0.x; const double* p1=&v1.x; const double* p2=&v2.x; const double* h=&half.x;
    for(int i=0;i<3;i++){ double mn=std::min({p0[i],p1[i],p2[i]}); double mx=std::max({p0[i],p1[i],p2[i]}); if(mn>h[i] || mx<-h[i]) return false; }
    Vec3 n=cross(e0,e1); if(len2(n)<EPS) return false;
    return plane_box_overlap(n,v0,half);
}

static std::vector<Vec3> clip_poly_axis(const std::vector<Vec3>& poly,int axis,double limit,bool keep_greater) {
    std::vector<Vec3> out; if(poly.empty()) return out;
    auto coord=[](const Vec3&p,int a)->double{return a==0?p.x:(a==1?p.y:p.z);};
    auto inside=[&](const Vec3&p){ return keep_greater? coord(p,axis)>=limit-EPS : coord(p,axis)<=limit+EPS; };
    Vec3 prev=poly.back(); bool pin=inside(prev);
    for(const Vec3&cur:poly){ bool cin=inside(cur); if(cin!=pin){ double denom=coord(cur,axis)-coord(prev,axis); if(std::abs(denom)>EPS){ double t=(limit-coord(prev,axis))/denom; t=std::max(0.0,std::min(1.0,t)); out.push_back(prev+(cur-prev)*t);} } if(cin) out.push_back(cur); prev=cur; pin=cin; }
    return out;
}
static double poly_projected_area(const std::vector<Vec3>& poly,int a,int b){
    if(poly.size()<3) return 0; double acc=0; auto coord=[](const Vec3&p,int ax){return ax==0?p.x:(ax==1?p.y:p.z);};
    Vec3 prev=poly.back(); for(const Vec3&cur:poly){ acc += coord(prev,a)*coord(cur,b)-coord(cur,a)*coord(prev,b); prev=cur; } return std::abs(acc)*0.5;
}
static double clipped_tri_area_ratio(const std::array<Vec3,3>& tri,const Vec3& center,const Vec3& half) {
    std::vector<Vec3> poly{tri[0],tri[1],tri[2]}; Vec3 mn=center-half, mx=center+half;
    for(int ax=0;ax<3;ax++){ poly=clip_poly_axis(poly,ax, (&mn.x)[ax], true); if(poly.size()<3) return 0; poly=clip_poly_axis(poly,ax, (&mx.x)[ax], false); if(poly.size()<3) return 0; }
    return std::max({poly_projected_area(poly,0,1),poly_projected_area(poly,0,2),poly_projected_area(poly,1,2)}); // voxel face area = 1 in grid space
}

// ---------------- voxelization ----------------
using VoxelSet = std::unordered_set<IVec3,HashIVec3>;
using HitMap = std::unordered_map<IVec3,std::vector<int>,HashIVec3>;

static void add_hit(HitMap& hits, const IVec3& v, int tid){ auto& list=hits[v]; if((int)list.size()<MAX_HITS_PER_VOXEL) list.push_back(tid); }

struct VoxelBuildResult { VoxelSet occupied; HitMap hits; };

static VoxelBuildResult voxelize(const JobData& job) {
    int tc = job.s.thread_count > 0 ? job.s.thread_count : (int)std::thread::hardware_concurrency();
    tc = std::max(1, std::min(tc, 64));
    if(job.tris.size()<128) tc=1;
    std::vector<VoxelSet> local_occ(tc);
    std::vector<HitMap> local_hits(tc);
    std::atomic<size_t> next{0};
    auto worker = [&](int tid){
        size_t idx;
        while((idx=next.fetch_add(1)) < job.tris.size()){
            const auto& tr = job.tris[idx];
            std::array<Vec3,3> tri{tr.p0,tr.p1,tr.p2};
            double mnx=std::min({tr.p0.x,tr.p1.x,tr.p2.x})-1e-6, mxx=std::max({tr.p0.x,tr.p1.x,tr.p2.x})+1e-6;
            double mny=std::min({tr.p0.y,tr.p1.y,tr.p2.y})-1e-6, mxy=std::max({tr.p0.y,tr.p1.y,tr.p2.y})+1e-6;
            double mnz=std::min({tr.p0.z,tr.p1.z,tr.p2.z})-1e-6, mxz=std::max({tr.p0.z,tr.p1.z,tr.p2.z})+1e-6;
            int i0=(int)std::floor(mnx), i1=(int)std::floor(mxx);
            int j0=(int)std::floor(mny), j1=(int)std::floor(mxy);
            int k0=(int)std::floor(mnz), k1=(int)std::floor(mxz);
            Vec3 half{0.5,0.5,0.5};
            for(int i=i0;i<=i1;i++) for(int j=j0;j<=j1;j++) for(int k=k0;k<=k1;k++){
                Vec3 center{i+0.5,j+0.5,k+0.5};
                if(!tri_box_overlap(center,half,tri)) continue;
                if(job.s.area_threshold > EPS) {
                    double ratio = clipped_tri_area_ratio(tri,center,half);
                    if(ratio < job.s.area_threshold) continue;
                }
                IVec3 v{i,j,k}; local_occ[tid].insert(v); add_hit(local_hits[tid],v,(int)idx);
            }
        }
    };
    std::vector<std::thread> threads;
    for(int i=0;i<tc;i++) threads.emplace_back(worker,i);
    for(auto& t:threads) t.join();
    VoxelBuildResult out;
    size_t reserve=0; for(auto&s:local_occ) reserve+=s.size(); out.occupied.reserve(reserve);
    for(auto& s:local_occ) for(auto& v:s) out.occupied.insert(v);
    if(job.s.max_voxels>0 && (int64_t)out.occupied.size() > job.s.max_voxels) throw std::runtime_error("Voxel count exceeds Max Voxels");
    for(auto& hm: local_hits) for(auto& kv: hm) { auto& dst=out.hits[kv.first]; for(int id:kv.second) if((int)dst.size()<MAX_HITS_PER_VOXEL) dst.push_back(id); }
    return out;
}

// ---------------- face extraction ----------------
enum Axis:int { AXIS_X=0, AXIS_Y=1, AXIS_Z=2 };
struct FaceLayerKey { int axis=0; int sign=1; int plane=0; };
static bool operator<(const FaceLayerKey&a,const FaceLayerKey&b){ if(a.axis!=b.axis) return a.axis<b.axis; if(a.sign!=b.sign)return a.sign<b.sign; return a.plane<b.plane; }
struct CellInfo { int u=0,v=0; IVec3 voxel; };
struct FaceLayer { FaceLayerKey key; std::vector<CellInfo> cells; };

static std::map<FaceLayerKey,std::vector<CellInfo>> extract_layers(const VoxelSet& occ) {
    std::map<FaceLayerKey,std::vector<CellInfo>> groups;
    auto has=[&](int x,int y,int z){ return occ.find(IVec3{x,y,z})!=occ.end(); };
    for(const auto& q: occ){
        int i=q.x,j=q.y,k=q.z;
        if(!has(i-1,j,k)) groups[{AXIS_X,-1,i}].push_back({j,k,q});
        if(!has(i+1,j,k)) groups[{AXIS_X, 1,i+1}].push_back({j,k,q});
        if(!has(i,j-1,k)) groups[{AXIS_Y,-1,j}].push_back({i,k,q});
        if(!has(i,j+1,k)) groups[{AXIS_Y, 1,j+1}].push_back({i,k,q});
        if(!has(i,j,k-1)) groups[{AXIS_Z,-1,k}].push_back({i,j,q});
        if(!has(i,j,k+1)) groups[{AXIS_Z, 1,k+1}].push_back({i,j,q});
    }
    return groups;
}

// ---------------- output structures ----------------
struct OutTri {
    Vec3 g0,g1,g2; // grid coords
    Vec2 l0,l1,l2; // local layer coords
    FaceLayerKey key;
};
struct MeshOut {
    std::vector<Vec3> vertices_world;
    std::vector<std::array<uint32_t,3>> indices;
    std::vector<std::array<Vec2,3>> uvs;
    uint32_t atlas_w=0, atlas_h=0;
    std::vector<float> atlas_pixels;
};

// ---------------- 2D boundary loops ----------------
struct EdgeKey { IVec2 a,b; };
static bool operator==(const EdgeKey&a,const EdgeKey&b){return a.a==b.a && a.b==b.b;}
struct HashEdgeKey { size_t operator()(const EdgeKey&e) const noexcept { HashIVec2 h; return h(e.a) ^ (h(e.b)<<1); } };
static EdgeKey canonical(const IVec2&a,const IVec2&b){ return (b<a)?EdgeKey{b,a}:EdgeKey{a,b}; }
static double signed_area(const std::vector<IVec2>& loop){ double acc=0; if(loop.size()<3)return 0; auto prev=loop.back(); for(auto&c:loop){ acc += (double)prev.x*c.y - (double)c.x*prev.y; prev=c;} return acc*0.5; }
static double signed_area2d(const std::vector<Vec2>& loop){ double acc=0; if(loop.size()<3)return 0; auto prev=loop.back(); for(auto&c:loop){ acc += prev.x*c.y - c.x*prev.y; prev=c;} return acc*0.5; }

static std::vector<IVec2> simplify_collinear(std::vector<IVec2> loop){
    if(loop.size()<3) return {};
    std::vector<IVec2> clean; clean.reserve(loop.size());
    for(auto&p:loop) if(clean.empty() || !(clean.back()==p)) clean.push_back(p);
    if(clean.size()>1 && clean.front()==clean.back()) clean.pop_back();
    bool changed=true;
    while(changed && clean.size()>=3){ changed=false; std::vector<IVec2> out; int n=(int)clean.size();
        for(int i=0;i<n;i++){ auto a=clean[(i+n-1)%n], p=clean[i], b=clean[(i+1)%n]; long long ax=p.x-a.x, ay=p.y-a.y, bx=b.x-p.x, by=b.y-p.y; if(ax*by-ay*bx==0){changed=true; continue;} out.push_back(p);} clean.swap(out); }
    if(clean.size()<3 || std::abs(signed_area(clean))<EPS) return {};
    return clean;
}

static std::vector<std::vector<IVec2>> trace_loops(const std::vector<CellInfo>& cells) {
    std::unordered_map<EdgeKey, Edge2, HashEdgeKey> boundary;
    auto toggle=[&](IVec2 a, IVec2 b){ EdgeKey ck=canonical(a,b); auto it=boundary.find(ck); if(it!=boundary.end()) boundary.erase(it); else boundary.emplace(ck, Edge2{a,b}); };
    for(const auto& c: cells){ int u=c.u,v=c.v; // CCW cell edge orientation
        toggle({u,v},{u+1,v}); toggle({u+1,v},{u+1,v+1}); toggle({u+1,v+1},{u,v+1}); toggle({u,v+1},{u,v});
    }
    std::multimap<IVec2, IVec2> outgoing;
    std::set<std::pair<IVec2,IVec2>> unused;
    for(auto& kv: boundary){ outgoing.emplace(kv.second.a, kv.second.b); unused.insert({kv.second.a,kv.second.b}); }
    std::vector<std::vector<IVec2>> loops;
    int guard_max = std::max(32, (int)unused.size()*4);
    while(!unused.empty()){
        auto first=*unused.begin(); unused.erase(unused.begin());
        IVec2 start=first.first, prev=start, curr=first.second;
        std::vector<IVec2> loop; loop.push_back(start);
        int guard=0;
        while(!(curr==start) && guard++<guard_max){ loop.push_back(curr); auto range=outgoing.equal_range(curr); std::optional<IVec2> next;
            std::vector<IVec2> cands; for(auto it=range.first;it!=range.second;++it) if(unused.count({curr,it->second})) cands.push_back(it->second);
            if(cands.empty()) break;
            if(cands.size()==1) next=cands[0];
            else {
                int inx=curr.x-prev.x, iny=curr.y-prev.y;
                std::sort(cands.begin(), cands.end(), [&](const IVec2&a,const IVec2&b){
                    int ax=a.x-curr.x, ay=a.y-curr.y, bx=b.x-curr.x, by=b.y-curr.y;
                    int dota=inx*ax+iny*ay, dotb=inx*bx+iny*by;
                    int crossa=inx*ay-iny*ax, crossb=inx*by-iny*bx;
                    if(-dota != -dotb) return -dota < -dotb;
                    if(std::abs(crossa)!=std::abs(crossb)) return std::abs(crossa)<std::abs(crossb);
                    return a<b;
                }); next=cands[0];
            }
            unused.erase({curr,*next}); prev=curr; curr=*next;
        }
        if(curr==start){ auto s=simplify_collinear(loop); if(!s.empty()) loops.push_back(std::move(s)); }
    }
    return loops;
}

static bool point_on_seg(Vec2 p, Vec2 a, Vec2 b){ double cross=(p.x-a.x)*(b.y-a.y)-(p.y-a.y)*(b.x-a.x); if(std::abs(cross)>1e-7)return false; double dotv=(p.x-a.x)*(p.x-b.x)+(p.y-a.y)*(p.y-b.y); return dotv<=1e-7; }
static bool point_in_poly(Vec2 p, const std::vector<Vec2>& poly){
    bool inside=false; int n=(int)poly.size(); if(n<3)return false;
    for(int i=0,j=n-1;i<n;j=i++){
        if(point_on_seg(p,poly[j],poly[i])) return true;
        if(((poly[i].y>p.y)!=(poly[j].y>p.y))){ double xint=(poly[j].x-poly[i].x)*(p.y-poly[i].y)/(poly[j].y-poly[i].y)+poly[i].x; if(p.x<xint) inside=!inside; }
    }
    return inside;
}

static Vec3 grid_from_layer_point(const FaceLayerKey& k, Vec2 p){
    if(k.axis==AXIS_X) return {(double)k.plane, p.x, p.y};
    if(k.axis==AXIS_Y) return {p.x, (double)k.plane, p.y};
    return {p.x,p.y,(double)k.plane};
}
static Vec3 layer_normal(const FaceLayerKey& k){ if(k.axis==AXIS_X) return {(double)k.sign,0,0}; if(k.axis==AXIS_Y) return {0,(double)k.sign,0}; return {0,0,(double)k.sign}; }
static double tri_area2(Vec2 a,Vec2 b,Vec2 c){ return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x); }
static bool point_in_tri2(Vec2 p,Vec2 a,Vec2 b,Vec2 c){ double a1=tri_area2(p,a,b), a2=tri_area2(p,b,c), a3=tri_area2(p,c,a); bool neg=(a1< -EPS)||(a2< -EPS)||(a3< -EPS); bool pos=(a1> EPS)||(a2> EPS)||(a3> EPS); return !(neg&&pos); }


#ifdef VOXELIZER_USE_CGAL
struct CgalFaceInfo2 {
    int nesting_level = -1;
    bool in_domain() const { return nesting_level % 2 == 1; }
};

using CgalKernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using CgalVb = CGAL::Triangulation_vertex_base_2<CgalKernel>;
using CgalFbInfo = CGAL::Triangulation_face_base_with_info_2<CgalFaceInfo2, CgalKernel>;
using CgalFb = CGAL::Constrained_triangulation_face_base_2<CgalKernel, CgalFbInfo>;
using CgalTDS = CGAL::Triangulation_data_structure_2<CgalVb, CgalFb>;
using CgalCDT = CGAL::Constrained_Delaunay_triangulation_2<CgalKernel, CgalTDS, CGAL::Exact_predicates_tag>;
using CgalPoint = CgalCDT::Point;
using CgalEdge = CgalCDT::Edge;
using CgalFaceHandle = CgalCDT::Face_handle;

static void cgal_mark_domains(CgalCDT& cdt, CgalFaceHandle start, int index, std::list<CgalEdge>& border) {
    if (start->info().nesting_level != -1) return;
    std::list<CgalFaceHandle> queue;
    queue.push_back(start);
    while (!queue.empty()) {
        CgalFaceHandle fh = queue.front();
        queue.pop_front();
        if (fh->info().nesting_level != -1) continue;
        fh->info().nesting_level = index;
        for (int i = 0; i < 3; ++i) {
            CgalEdge e(fh, i);
            CgalFaceHandle n = fh->neighbor(i);
            if (n->info().nesting_level == -1) {
                if (cdt.is_constrained(e)) border.push_back(e);
                else queue.push_back(n);
            }
        }
    }
}

static void cgal_mark_domains(CgalCDT& cdt) {
    for (auto fit = cdt.all_faces_begin(); fit != cdt.all_faces_end(); ++fit) {
        fit->info().nesting_level = -1;
    }
    std::list<CgalEdge> border;
    cgal_mark_domains(cdt, cdt.infinite_face(), 0, border);
    while (!border.empty()) {
        CgalEdge e = border.front();
        border.pop_front();
        CgalFaceHandle n = e.first->neighbor(e.second);
        if (n->info().nesting_level == -1) {
            cgal_mark_domains(cdt, n, e.first->info().nesting_level + 1, border);
        }
    }
}

static std::optional<std::vector<OutTri>> make_cgal_faces(const FaceLayer& layer) {
    auto loops_i = trace_loops(layer.cells);
    if (loops_i.empty()) return std::nullopt;

    CgalCDT cdt;
    size_t inserted_edges = 0;
    for (const auto& loop : loops_i) {
        if (loop.size() < 3) continue;
        for (size_t i = 0, n = loop.size(); i < n; ++i) {
            const IVec2& a = loop[i];
            const IVec2& b = loop[(i + 1) % n];
            if (a == b) continue;
            cdt.insert_constraint(CgalPoint((double)a.x, (double)a.y), CgalPoint((double)b.x, (double)b.y));
            ++inserted_edges;
        }
    }
    if (inserted_edges < 3 || cdt.number_of_vertices() < 3) return std::nullopt;

    cgal_mark_domains(cdt);
    std::vector<OutTri> out;
    out.reserve((size_t)std::max<std::ptrdiff_t>(0, cdt.number_of_faces()));

    for (auto fit = cdt.finite_faces_begin(); fit != cdt.finite_faces_end(); ++fit) {
        if (!fit->info().in_domain()) continue;
        Vec2 p[3];
        bool bad = false;
        for (int i = 0; i < 3; ++i) {
            const auto& cp = fit->vertex(i)->point();
            double x = CGAL::to_double(cp.x());
            double y = CGAL::to_double(cp.y());
            if (!std::isfinite(x) || !std::isfinite(y)) { bad = true; break; }
            p[i] = {x, y};
        }
        if (bad || std::abs(tri_area2(p[0], p[1], p[2])) < EPS) continue;
        OutTri ot;
        ot.key = layer.key;
        ot.l0 = p[0]; ot.l1 = p[1]; ot.l2 = p[2];
        ot.g0 = grid_from_layer_point(layer.key, ot.l0);
        ot.g1 = grid_from_layer_point(layer.key, ot.l1);
        ot.g2 = grid_from_layer_point(layer.key, ot.l2);
        out.push_back(ot);
    }
    if (out.empty()) return std::nullopt;
    return out;
}
#endif

static std::vector<std::array<Vec2,3>> earclip_simple(std::vector<Vec2> poly) {
    std::vector<std::array<Vec2,3>> tris;
    int n=(int)poly.size(); if(n<3) return tris;
    if(signed_area2d(poly)<0) std::reverse(poly.begin(),poly.end());
    std::vector<int> idx(n); std::iota(idx.begin(),idx.end(),0);
    int guard=0;
    while(idx.size()>3 && guard++<n*n){ bool cut=false; int m=(int)idx.size();
        for(int ii=0;ii<m;ii++){
            int ia=idx[(ii+m-1)%m], ib=idx[ii], ic=idx[(ii+1)%m]; Vec2 a=poly[ia],b=poly[ib],c=poly[ic];
            if(tri_area2(a,b,c) <= EPS) continue;
            bool has=false;
            for(int jj=0;jj<m;jj++){ int id=idx[jj]; if(id==ia||id==ib||id==ic)continue; if(point_in_tri2(poly[id],a,b,c)){has=true;break;} }
            if(has) continue;
            tris.push_back({a,b,c}); idx.erase(idx.begin()+ii); cut=true; break;
        }
        if(!cut) break;
    }
    if(idx.size()==3){ Vec2 a=poly[idx[0]],b=poly[idx[1]],c=poly[idx[2]]; if(std::abs(tri_area2(a,b,c))>EPS) tris.push_back({a,b,c}); }
    return tris;
}

static std::vector<OutTri> make_raw_faces(const FaceLayer& layer) {
    std::vector<OutTri> out;
    for(auto& c: layer.cells){ double u=c.u,v=c.v; Vec2 p0{u,v},p1{u+1.0,v},p2{u+1.0,v+1.0},p3{u,v+1.0};
        std::array<Vec2,3> t1{p0,p1,p2}, t2{p0,p2,p3};
        for(auto& t:{t1,t2}){ OutTri ot; ot.key=layer.key; ot.l0=t[0];ot.l1=t[1];ot.l2=t[2]; ot.g0=grid_from_layer_point(layer.key,ot.l0); ot.g1=grid_from_layer_point(layer.key,ot.l1); ot.g2=grid_from_layer_point(layer.key,ot.l2); out.push_back(ot); }
    }
    return out;
}

static std::vector<OutTri> make_greedy_faces(const FaceLayer& layer) {
    std::unordered_set<IVec2,HashIVec2> cells; cells.reserve(layer.cells.size()*2);
    for(auto& c: layer.cells) cells.insert({c.u,c.v});
    std::vector<IVec2> sorted; sorted.reserve(cells.size()); for(auto& c:cells) sorted.push_back(c); std::sort(sorted.begin(),sorted.end());
    std::unordered_set<IVec2,HashIVec2> used;
    std::vector<OutTri> out;
    for(auto& start: sorted){ if(used.count(start)) continue; int u0=start.x,v0=start.y; int w=1; while(cells.count({u0+w,v0}) && !used.count({u0+w,v0})) w++;
        int h=1; bool ok=true; while(ok){ for(int du=0;du<w;du++) if(!cells.count({u0+du,v0+h}) || used.count({u0+du,v0+h})) {ok=false;break;} if(ok) h++; }
        for(int du=0;du<w;du++) for(int dv=0;dv<h;dv++) used.insert({u0+du,v0+dv});
        Vec2 p0{(double)u0,(double)v0},p1{(double)(u0+w),(double)v0},p2{(double)(u0+w),(double)(v0+h)},p3{(double)u0,(double)(v0+h)};
        std::array<Vec2,3> ts[2] = {{{p0,p1,p2}},{{p0,p2,p3}}};
        for(auto& t:ts){ OutTri ot; ot.key=layer.key; ot.l0=t[0]; ot.l1=t[1]; ot.l2=t[2]; ot.g0=grid_from_layer_point(layer.key,ot.l0); ot.g1=grid_from_layer_point(layer.key,ot.l1); ot.g2=grid_from_layer_point(layer.key,ot.l2); out.push_back(ot); }
    }
    return out;
}

static std::vector<OutTri> make_contour_faces(const FaceLayer& layer) {
#ifdef VOXELIZER_USE_CGAL
    try {
        auto cgal_out = make_cgal_faces(layer);
        if (cgal_out && !cgal_out->empty()) return *cgal_out;
    } catch (const std::exception&) {
        // Keep the CLI robust. Invalid self-touching layers fall back below.
    }
#endif

    // Fallback kept only for builds without CGAL or for pathological self-touching layers.
    // Use raw faces rather than greedy rectangles so the fallback does not create large internal rectangle diagonals.
    auto loops_i = trace_loops(layer.cells);
    if(loops_i.empty()) return make_raw_faces(layer);
    std::vector<std::vector<Vec2>> outers, holes;
    for(auto& li: loops_i){ std::vector<Vec2> l; for(auto&p:li) l.push_back({(double)p.x,(double)p.y}); double a=signed_area2d(l); if(a>0) outers.push_back(l); else { std::reverse(l.begin(),l.end()); holes.push_back(l); } }
    if(!holes.empty()) return make_raw_faces(layer);
    std::vector<OutTri> out;
    for(auto& outer: outers){ auto tris=earclip_simple(outer); if(tris.empty()) return make_raw_faces(layer); for(auto& t: tris){ OutTri ot; ot.key=layer.key; ot.l0=t[0];ot.l1=t[1];ot.l2=t[2]; ot.g0=grid_from_layer_point(layer.key,ot.l0);ot.g1=grid_from_layer_point(layer.key,ot.l1);ot.g2=grid_from_layer_point(layer.key,ot.l2); out.push_back(ot);} }
    if(out.empty()) return make_raw_faces(layer);
    return out;
}

static std::vector<OutTri> build_output_tris(const std::map<FaceLayerKey,std::vector<CellInfo>>& groups, int reduction_mode) {
    std::vector<OutTri> out;
    for(auto& kv: groups){ FaceLayer layer{kv.first,kv.second}; std::vector<OutTri> part;
        if(reduction_mode==0) part=make_raw_faces(layer); else if(reduction_mode==2) part=make_greedy_faces(layer); else part=make_contour_faces(layer);
        out.insert(out.end(),part.begin(),part.end());
    }
    // Winding correction by layer normal in grid space.
    for(auto& t: out){ Vec3 n=cross(t.g1-t.g0,t.g2-t.g0); if(dot(n,layer_normal(t.key))<0){ std::swap(t.g1,t.g2); std::swap(t.l1,t.l2); } }
    return out;
}

// ---------------- texture sampling ----------------
static Vec3 closest_point_on_tri(const Vec3&p,const Vec3&a,const Vec3&b,const Vec3&c){
    Vec3 ab=b-a, ac=c-a, ap=p-a; double d1=dot(ab,ap), d2=dot(ac,ap); if(d1<=0&&d2<=0)return a;
    Vec3 bp=p-b; double d3=dot(ab,bp), d4=dot(ac,bp); if(d3>=0&&d4<=d3)return b;
    double vc=d1*d4-d3*d2; if(vc<=0&&d1>=0&&d3<=0){ double v=d1/(d1-d3); return a+ab*v; }
    Vec3 cp=p-c; double d5=dot(ab,cp), d6=dot(ac,cp); if(d6>=0&&d5<=d6)return c;
    double vb=d5*d2-d1*d6; if(vb<=0&&d2>=0&&d6<=0){ double w=d2/(d2-d6); return a+ac*w; }
    double va=d3*d6-d5*d4; if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){ double w=(d4-d3)/((d4-d3)+(d5-d6)); return b+(c-b)*w; }
    double denom=1.0/(va+vb+vc); double v=vb*denom, w=vc*denom; return a+ab*v+ac*w;
}
static std::array<double,3> bary(const Vec3&p,const Vec3&a,const Vec3&b,const Vec3&c){ Vec3 v0=b-a,v1=c-a,v2=p-a; double d00=dot(v0,v0),d01=dot(v0,v1),d11=dot(v1,v1),d20=dot(v2,v0),d21=dot(v2,v1); double den=d00*d11-d01*d01; if(std::abs(den)<EPS)return {1,0,0}; double v=(d11*d20-d01*d21)/den; double w=(d00*d21-d01*d20)/den; return {1-v-w,v,w}; }
static Color4 sample_image(const ImageData& img, Vec2 uv){ if(img.width==0||img.height==0||img.pixels.empty())return {}; double u=uv.x-std::floor(uv.x), v=uv.y-std::floor(uv.y); int x=(int)std::llround(u*(img.width-1)); int y=(int)std::llround(v*(img.height-1)); x=std::max(0,std::min((int)img.width-1,x)); y=std::max(0,std::min((int)img.height-1,y)); size_t idx=((size_t)y*img.width+x)*4; return {img.pixels[idx],img.pixels[idx+1],img.pixels[idx+2],img.pixels[idx+3]}; }
static Color4 mul(Color4 a, Color4 b){return {a.r*b.r,a.g*b.g,a.b*b.b,a.a*b.a};}

static IVec3 voxel_for_face_sample(const FaceLayerKey& key, Vec2 local){ int u=(int)std::floor(local.x), v=(int)std::floor(local.y); if(key.axis==AXIS_X) return key.sign>0?IVec3{key.plane-1,u,v}:IVec3{key.plane,u,v}; if(key.axis==AXIS_Y) return key.sign>0?IVec3{u,key.plane-1,v}:IVec3{u,key.plane,v}; return key.sign>0?IVec3{u,v,key.plane-1}:IVec3{u,v,key.plane}; }

static Color4 sample_source_color(const JobData& job, const HitMap& hits, const FaceLayerKey& key, Vec2 local, const Vec3& grid_p){
    Vec3 n=layer_normal(key); IVec3 vox=voxel_for_face_sample(key,local);
    std::vector<int> candidates;
    for(int r=0;r<=2 && candidates.empty();r++) for(int dx=-r;dx<=r;dx++) for(int dy=-r;dy<=r;dy++) for(int dz=-r;dz<=r;dz++){ auto it=hits.find({vox.x+dx,vox.y+dy,vox.z+dz}); if(it!=hits.end()) candidates.insert(candidates.end(),it->second.begin(),it->second.end()); }
    if(candidates.empty()) return {0.8f,0.8f,0.8f,1.0f};
    int best=-1; double best_score=-1e100;
    for(int tid: candidates){ if(tid<0||tid>=(int)job.tris.size())continue; auto& tr=job.tris[tid]; Vec3 tri_n=normalize(cross(tr.p1-tr.p0,tr.p2-tr.p0)); Vec3 cp=closest_point_on_tri(grid_p,tr.p0,tr.p1,tr.p2); double dist2=len2(cp-grid_p); double align=std::abs(dot(tri_n,n)); double score=align*8.0-dist2; if(score>best_score){best_score=score;best=tid;} }
    if(best<0) return {0.8f,0.8f,0.8f,1.0f};
    auto& tr=job.tris[best]; Vec3 cp=closest_point_on_tri(grid_p,tr.p0,tr.p1,tr.p2); auto bc=bary(cp,tr.p0,tr.p1,tr.p2); Vec2 uv{tr.uv0.x*bc[0]+tr.uv1.x*bc[1]+tr.uv2.x*bc[2], tr.uv0.y*bc[0]+tr.uv1.y*bc[1]+tr.uv2.y*bc[2]};
    Color4 base{0.8f,0.8f,0.8f,1.0f}; int img_id=-1; if(tr.material_id>=0 && tr.material_id<(int)job.materials.size()){ base=job.materials[tr.material_id].base; img_id=job.materials[tr.material_id].image_id; }
    if(img_id>=0 && img_id<(int)job.images.size()) return mul(base, sample_image(job.images[img_id],uv));
    return base;
}

// ---------------- atlas packing and mesh build ----------------
struct Tile { int x=0,y=0,w=1,h=1,pad=0,iw=1,ih=1; Vec2 minl,maxl; };
static int next_pow2(int v){ v=std::max(1,v); int p=1; while(p<v) p<<=1; return p; }

static MeshOut build_mesh_and_bake(const JobData& job, const HitMap& hits, const std::vector<OutTri>& tris) {
    MeshOut out;
    std::map<IVec3,uint32_t> vert_map;
    auto world_from_grid=[&](const Vec3&g)->Vec3{return {job.s.grid_origin.x+g.x*job.s.voxel_size, job.s.grid_origin.y+g.y*job.s.voxel_size, job.s.grid_origin.z+g.z*job.s.voxel_size};};
    auto getv=[&](const Vec3&g)->uint32_t{ IVec3 key{(int)std::llround(g.x),(int)std::llround(g.y),(int)std::llround(g.z)}; auto it=vert_map.find(key); if(it!=vert_map.end()) return it->second; uint32_t id=(uint32_t)out.vertices_world.size(); vert_map[key]=id; out.vertices_world.push_back(world_from_grid(g)); return id; };
    out.indices.reserve(tris.size());
    for(auto& t: tris) out.indices.push_back({getv(t.g0),getv(t.g1),getv(t.g2)});

    if(job.s.color_mode==0 || tris.empty()) return out;
    std::vector<Tile> tiles(tris.size());
    int max_tex=std::max(64,job.s.max_texture_size); int tpv=std::max(1,job.s.texels_per_voxel); int pad=std::max(0,job.s.tile_padding);
    for(size_t i=0;i<tris.size();++i){ auto& t=tris[i]; double minx=std::min({t.l0.x,t.l1.x,t.l2.x}), maxx=std::max({t.l0.x,t.l1.x,t.l2.x}); double miny=std::min({t.l0.y,t.l1.y,t.l2.y}), maxy=std::max({t.l0.y,t.l1.y,t.l2.y}); int iw=std::max(2,(int)std::ceil(std::max(1e-6,maxx-minx)*tpv)); int ih=std::max(2,(int)std::ceil(std::max(1e-6,maxy-miny)*tpv)); tiles[i].iw=iw; tiles[i].ih=ih; tiles[i].pad=pad; tiles[i].w=iw+pad*2; tiles[i].h=ih+pad*2; tiles[i].minl={minx,miny}; tiles[i].maxl={maxx,maxy}; }
    int area=0,maxw=0; for(auto&t:tiles){area+=t.w*t.h;maxw=std::max(maxw,t.w);} int atlas_w=std::min(max_tex,std::max(64,next_pow2(std::max(maxw,(int)std::sqrt((double)area)))));
    std::vector<int> order(tiles.size()); std::iota(order.begin(),order.end(),0); std::sort(order.begin(),order.end(),[&](int a,int b){ if(tiles[a].h!=tiles[b].h)return tiles[a].h>tiles[b].h; return tiles[a].w>tiles[b].w; });
    int x=0,y=0,shelf=0;
    for(int id:order){ auto& t=tiles[id]; if(t.w>atlas_w) atlas_w=std::min(max_tex,t.w); if(x+t.w>atlas_w){ x=0; y+=shelf; shelf=0; } if(y+t.h>max_tex){ throw std::runtime_error("Atlas exceeds Max Texture Size; lower Texels Per Voxel or increase Max Texture Size"); } t.x=x; t.y=y; x+=t.w; shelf=std::max(shelf,t.h); }
    int atlas_h=std::min(max_tex,next_pow2(std::max(64,y+shelf)));
    out.atlas_w=atlas_w; out.atlas_h=atlas_h; out.atlas_pixels.assign((size_t)atlas_w*atlas_h*4, 0.0f);
    auto setpx=[&](int px,int py,Color4 c){ if(px<0||py<0||px>=atlas_w||py>=atlas_h)return; size_t idx=((size_t)py*atlas_w+px)*4; out.atlas_pixels[idx]=c.r; out.atlas_pixels[idx+1]=c.g; out.atlas_pixels[idx+2]=c.b; out.atlas_pixels[idx+3]=c.a; };
    out.uvs.resize(tris.size());
    for(size_t ti=0;ti<tris.size();++ti){ const auto& tr=tris[ti]; const auto& tile=tiles[ti]; double spanx=std::max(1e-6,tile.maxl.x-tile.minl.x), spany=std::max(1e-6,tile.maxl.y-tile.minl.y);
        auto uv_of=[&](Vec2 l)->Vec2{ return {(tile.x+tile.pad+(l.x-tile.minl.x)/spanx*tile.iw)/(double)atlas_w, (tile.y+tile.pad+(l.y-tile.minl.y)/spany*tile.ih)/(double)atlas_h}; };
        out.uvs[ti]={uv_of(tr.l0),uv_of(tr.l1),uv_of(tr.l2)};
    }
    // bake interior. Kept separate to keep compiler messages clearer.
    for(size_t ti=0; ti<tris.size(); ++ti){ const auto& tr=tris[ti]; const auto& tile=tiles[ti]; double spanx=std::max(1e-6,tile.maxl.x-tile.minl.x), spany=std::max(1e-6,tile.maxl.y-tile.minl.y); Color4 tri_fallback=sample_source_color(job,hits,tr.key,{(tr.l0.x+tr.l1.x+tr.l2.x)/3.0,(tr.l0.y+tr.l1.y+tr.l2.y)/3.0}, (tr.g0+tr.g1+tr.g2)/3.0);
        for(int py=0;py<tile.h;py++) for(int px=0;px<tile.w;px++) setpx(tile.x+px,tile.y+py,tri_fallback);
        for(int py=0;py<tile.ih;py++) for(int px=0;px<tile.iw;px++){
            double lx=tile.minl.x+(px+0.5)/std::max(1,tile.iw)*spanx;
            double ly=tile.minl.y+(py+0.5)/std::max(1,tile.ih)*spany;
            Vec2 lp{lx,ly};
            if(point_in_tri2(lp,tr.l0,tr.l1,tr.l2)){
                Vec2 sample_lp = lp;
                Vec3 gp;
                if(job.s.material_voxelized){
                    // Pixel-art / voxelized material mode:
                    // Every exposed unit voxel face cell samples one representative color at its cell center.
                    // CGAL may split a large layer polygon into triangles, but both triangles touching the same
                    // grid cell will still resolve to the same cell-center color.
                    sample_lp = {std::floor(lp.x) + 0.5, std::floor(lp.y) + 0.5};
                    gp = grid_from_layer_point(tr.key, sample_lp);
                } else {
                    gp = grid_from_layer_point(tr.key, lp);
                }
                Color4 c=sample_source_color(job,hits,tr.key,sample_lp,gp);
                setpx(tile.x+tile.pad+px,tile.y+tile.pad+py,c);
            }
        }
    }
    // simple alpha/color dilation: copy nearest nonzero alpha neighbor iteratively into transparent pixels.
    int dil=std::max(0,job.s.dilate_pixels);
    for(int it=0;it<dil;it++){ auto old=out.atlas_pixels; for(int yy=0;yy<atlas_h;yy++) for(int xx=0;xx<atlas_w;xx++){ size_t idx=((size_t)yy*atlas_w+xx)*4; if(old[idx+3]>0.0f) continue; bool found=false; Color4 c; for(int oy=-1;oy<=1 && !found;oy++) for(int ox=-1;ox<=1 && !found;ox++){ if(!ox&&!oy)continue; int nx=xx+ox,ny=yy+oy; if(nx<0||ny<0||nx>=atlas_w||ny>=atlas_h)continue; size_t ni=((size_t)ny*atlas_w+nx)*4; if(old[ni+3]>0){ c={old[ni],old[ni+1],old[ni+2],old[ni+3]}; found=true; }} if(found){ out.atlas_pixels[idx]=c.r;out.atlas_pixels[idx+1]=c.g;out.atlas_pixels[idx+2]=c.b;out.atlas_pixels[idx+3]=c.a; } } }
    return out;
}


// ---------------- runtime options ----------------
static std::string trim_copy(std::string s) {
    auto not_space = [](unsigned char c){ return !std::isspace(c); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
    s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
    return s;
}
static std::string lower_copy(std::string s) {
    for(char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}
static bool parse_bool_value(const std::string& raw) {
    std::string v = lower_copy(trim_copy(raw));
    return v == "1" || v == "true" || v == "yes" || v == "on" || v == "voxel" || v == "voxelized" || v == "pixel" || v == "pixelated";
}
static void load_options_file(const std::string& path, JobSettings& s) {
    std::ifstream is(path);
    if(!is) return;
    std::string line;
    while(std::getline(is,line)) {
        line = trim_copy(line);
        if(line.empty() || line[0]=='#' || line[0]==';') continue;
        auto pos = line.find('=');
        if(pos == std::string::npos) continue;
        std::string key = lower_copy(trim_copy(line.substr(0,pos)));
        std::string val = trim_copy(line.substr(pos+1));
        if(key == "material_voxelized" || key == "voxelized_material" || key == "pixelated_material" || key == "texture_voxelized" || key == "voxelized_texture") {
            s.material_voxelized = parse_bool_value(val) ? 1 : 0;
        }
    }
}
static std::string dirname_of(const std::string& path) {
    size_t p = path.find_last_of("/\\");
    if(p == std::string::npos) return std::string();
    return path.substr(0,p);
}
static void apply_runtime_options(JobSettings& s, int argc, char** argv) {
    // Optional config files keep the Blender addon shell unchanged:
    //   voxelizer_cli.cfg next to the exe
    //   input.vxjob.cfg next to the job file
    std::string exe_dir = argc > 0 ? dirname_of(argv[0]) : std::string();
    if(!exe_dir.empty()) load_options_file(exe_dir + "/voxelizer_cli.cfg", s);
    if(argc > 1) load_options_file(std::string(argv[1]) + ".cfg", s);

    for(int i=3; i<argc; ++i) {
        std::string a = argv[i];
        auto consume_value = [&](int& idx)->std::string {
            auto eq = a.find('=');
            if(eq != std::string::npos) return a.substr(eq+1);
            if(idx + 1 < argc) return argv[++idx];
            return "1";
        };
        std::string low = lower_copy(a);
        if(low.rfind("--material-voxelized",0)==0 || low.rfind("--voxelized-material",0)==0 || low.rfind("--pixelated-material",0)==0 || low.rfind("--texture-voxelized",0)==0) {
            s.material_voxelized = parse_bool_value(consume_value(i)) ? 1 : 0;
        }
    }
}

static void write_mesh(const std::string& path, const MeshOut& out){
    std::ofstream os(path,std::ios::binary); if(!os) throw std::runtime_error("Cannot open output mesh: "+path); write_magic(os,"VXMESH10");
    uint32_t vc=(uint32_t)out.vertices_world.size(), tc=(uint32_t)out.indices.size(), hasuv=out.uvs.empty()?0u:1u;
    write_exact(os,vc); write_exact(os,tc); write_exact(os,hasuv); write_exact(os,out.atlas_w); write_exact(os,out.atlas_h);
    for(auto& v: out.vertices_world){ float x=(float)v.x,y=(float)v.y,z=(float)v.z; write_exact(os,x); write_exact(os,y); write_exact(os,z); }
    for(size_t i=0;i<out.indices.size();++i){ auto ind=out.indices[i]; write_exact(os,ind[0]); write_exact(os,ind[1]); write_exact(os,ind[2]); if(hasuv){ for(int k=0;k<3;k++){ float u=(float)out.uvs[i][k].x, v=(float)out.uvs[i][k].y; write_exact(os,u); write_exact(os,v); } } }
    uint64_t pix=(uint64_t)out.atlas_pixels.size(); write_exact(os,pix); if(pix) os.write(reinterpret_cast<const char*>(out.atlas_pixels.data()), (std::streamsize)(pix*sizeof(float)));
}

int main(int argc, char** argv){
    try{
        if(argc<3){ std::cerr << "Usage: voxelizer_cli <input.vxjob> <output.vxmesh> [--material-voxelized 0|1]\n"; return 2; }
        std::cerr << "PROGRESS read 0.02\n";
        JobData job=read_job(argv[1]);
        apply_runtime_options(job.s, argc, argv);
        if(job.tris.empty()) throw std::runtime_error("No input triangles");
        #ifdef VOXELIZER_USE_CGAL
        std::cerr << "INFO native_core_version 2.2.0\n";
        std::cerr << "INFO triangulation_backend CGAL_CDT\n";
#else
        std::cerr << "INFO native_core_version 2.2.0\n";
        std::cerr << "INFO triangulation_backend builtin_fallback\n";
#endif
        std::cerr << "INFO material_voxelized " << job.s.material_voxelized << "\n";
        std::cerr << "PROGRESS voxelize 0.10\n";
        auto vb=voxelize(job);
        std::cerr << "INFO voxels " << vb.occupied.size() << "\n";
        std::cerr << "PROGRESS faces 0.50\n";
        auto groups=extract_layers(vb.occupied);
        std::cerr << "INFO layers " << groups.size() << "\n";
        std::cerr << "PROGRESS triangulate 0.65\n";
        auto outtris=build_output_tris(groups,job.s.reduction_mode);
        std::cerr << "INFO triangles " << outtris.size() << "\n";
        std::cerr << "PROGRESS bake 0.80\n";
        auto mesh=build_mesh_and_bake(job,vb.hits,outtris);
        std::cerr << "PROGRESS write 0.95\n";
        write_mesh(argv[2],mesh);
        std::cerr << "PROGRESS done 1.0\n";
        return 0;
    } catch(const std::exception& e){ std::cerr << "ERROR " << e.what() << "\n"; return 1; }
}

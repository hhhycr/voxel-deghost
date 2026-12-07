#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace voxel_deghost {

struct Point { float x, y, z; std::uint32_t rgb = 0; };
using Origin = std::array<double, 3>;
using VoxelMap = std::unordered_map<std::uint64_t, Point>;

namespace detail {
using std::uint32_t;
using std::uint64_t;
inline void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
constexpr uint64_t coord_mask=(1ull<<21)-1;
constexpr int coord_bias=1<<20;
inline uint64_t key(int x,int y,int z) {
  return (uint64_t(x+coord_bias)&coord_mask) | ((uint64_t(y+coord_bias)&coord_mask)<<21) | ((uint64_t(z+coord_bias)&coord_mask)<<42);
}
inline std::array<int,3> unkey(uint64_t k) {
  return {int(k&coord_mask)-coord_bias,int((k>>21)&coord_mask)-coord_bias,int((k>>42)&coord_mask)-coord_bias};
}
struct Bits {
  using Block=std::array<uint64_t,64>;
  std::unordered_map<uint64_t,Block> blocks;
  uint64_t cells=0;
  static std::pair<uint64_t,int> address(uint64_t k) {
    auto v=unkey(k);
    int bx=int(std::floor(v[0]/16.0)), by=int(std::floor(v[1]/16.0)), bz=int(std::floor(v[2]/16.0));
    int b=(v[0]&15)|((v[1]&15)<<4)|((v[2]&15)<<8);
    return {key(bx,by,bz),b};
  }
  bool has(uint64_t k) const {
    auto a=address(k); auto it=blocks.find(a.first);
    return it!=blocks.end() && (it->second[a.second>>6] & (1ull<<(a.second&63)));
  }
  bool set(uint64_t k) {
    auto a=address(k); auto& b=blocks[a.first]; auto& w=b[a.second>>6]; uint64_t bit=1ull<<(a.second&63);
    if(w&bit) return false;
    w|=bit; ++cells; return true;
  }
};
struct Cell {
  uint64_t key=0;
  float since=0;
  uint32_t last=0,seen=0,hit=0;
};
struct Engine {
  double voxel,radius;
  static constexpr double seconds=0.5;
  int side=1,shift=0,side_mask=0;
  uint32_t frame=0;
  std::vector<Cell> local;
  std::vector<uint32_t> touched;
  VoxelMap map;
  Bits permanent;
  uint64_t input_points=0,valid_points=0,ray_steps=0,blocked_points=0,erased_points=0;
  uint64_t observed_free=0,hit_conflicts=0,locks_without_old_point=0;
  double first_time=0, last_time=-std::numeric_limits<double>::infinity();
  Engine(double v,double r):voxel(v),radius(r) {
    require(std::isfinite(v) && v>=0.01 && v<=1.0 && std::isfinite(r) && r>0 && r<=10, "Invalid free-space configuration");
    require(2*std::ceil(r/v)+3<=256, "Free-space rolling state exceeds bounded memory");
    while(side<2*std::ceil(r/v)+3) {side*=2;++shift;} side_mask=side-1;
    local.resize(std::size_t(side)*side*side);
    map.reserve(262144);
  }
  std::array<int,3> voxel_of(const Point& p) const {
    return {int(std::floor(p.x/voxel)),int(std::floor(p.y/voxel)),int(std::floor(p.z/voxel))};
  }
  uint32_t index(int x,int y,int z) const {
    return uint32_t(x&side_mask)|(uint32_t(y&side_mask)<<shift)|(uint32_t(z&side_mask)<<(2*shift));
  }
  Cell& locate(int x,int y,int z) {
    auto& c=local[index(x,y,z)]; auto k=key(x,y,z);
    if(c.key!=k) {c=Cell{};c.key=k;} return c;
  }
  bool valid(const Point& p) const {
    return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&std::abs(p.x)<=200&&std::abs(p.y)<=200&&std::abs(p.z)<=200;
  }
  void ray(const std::array<double,3>& origin,const Point& p) {
    std::array<double,3> d{p.x-origin[0],p.y-origin[1],p.z-origin[2]};
    double len=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]); if(len<1e-9) return;
    double limit=std::min(1.0,radius/len);
    std::array<int,3> pos{int(std::floor(origin[0]/voxel)),int(std::floor(origin[1]/voxel)),int(std::floor(origin[2]/voxel))};
    auto endpoint=voxel_of(p); std::array<int,3> step{};
    std::array<double,3> next{},delta{};
    for(int k=0;k<3;++k) {
      step[k]=d[k]>0?1:d[k]<0?-1:0;
      if(step[k]) {next[k]=((pos[k]+(step[k]>0))*voxel-origin[k])/d[k];delta[k]=voxel/std::abs(d[k]);}
      else {next[k]=delta[k]=std::numeric_limits<double>::infinity();}
    }
    while(true) {
      if(pos==endpoint) break; // the return cell is occupied, never cleared by its own ray
      ++ray_steps;
      uint32_t idx=index(pos[0],pos[1],pos[2]); auto& c=local[idx];
      if(c.seen!=frame) {
        auto k=key(pos[0],pos[1],pos[2]); if(c.key!=k) {c=Cell{};c.key=k;}
        c.seen=frame;touched.push_back(idx);
      }
      double t=std::min({next[0],next[1],next[2]}); if(t>=limit) break;
      // Simultaneous boundary crossings enter the diagonal cell, not zero-length side cells.
      for(int k=0;k<3;++k) if(next[k]<=t+1e-12) {pos[k]+=step[k];next[k]+=delta[k];}
    }
  }
  void process(double time,const std::array<double,3>& origin,const std::vector<Point>& points,bool discontinuity) {
    require(std::isfinite(time) && time>last_time, "Non-monotonic acquisition time");
    for(double x:origin) require(std::isfinite(x) && std::abs(x)<=200, "Invalid lidar origin");
    require(frame<std::numeric_limits<uint32_t>::max(), "Frame counter exhausted");
    last_time=time;
    ++frame; if(frame==1) first_time=time;
    float relative=float(time-first_time); input_points+=points.size();
    if(discontinuity) {
      for(auto& c:local) c.last=0;
    }
    touched.clear();
    // All original valid returns participate, including returns in permanent-free cells.
    // Hits win over free observations within the same unconfirmed frame.
    for(const auto& p:points) {
      if(!valid(p)) continue;
      ++valid_points; auto v=voxel_of(p); auto k=key(v[0],v[1],v[2]);
      double dx=p.x-origin[0],dy=p.y-origin[1],dz=p.z-origin[2];
      if(dx*dx+dy*dy+dz*dz<=std::pow(radius+2*voxel,2)) {
        auto& c=locate(v[0],v[1],v[2]);c.hit=frame;c.last=0;
      }
      if(permanent.has(k)) ++blocked_points; else map[k]=p;
    }
    for(const auto& p:points) if(valid(p)) ray(origin,p);
    for(auto idx:touched) {
      auto& c=local[idx];
      if(c.hit==frame) {c.last=0;++hit_conflicts;continue;}
      ++observed_free;
      if(permanent.has(c.key)) continue;
      if(c.last!=frame-1 || c.last==0) c.since=relative;
      c.last=frame;
      if(double(relative-c.since)+1e-6>=seconds && permanent.set(c.key)) {
        auto n=map.erase(c.key);erased_points+=n;locks_without_old_point+=(n==0);
      }
    }
  }
};

} // namespace detail

class Cleaner {
public:
  static constexpr double continuous_free_seconds = detail::Engine::seconds;
  static constexpr std::int64_t max_frame_gap_ns = 150'000'000;

  explicit Cleaner(double voxel_size_m = 0.05, double ray_radius_m = 3.0)
      : engine_(voxel_size_m, ray_radius_m) {}

  // A source discontinuity also breaks a run if the timestamp gap is small.
  void process(std::int64_t timestamp_ns, const Origin& origin,
               const std::vector<Point>& returns, bool source_discontinuity = false) {
    detail::require(timestamp_ns >= 0, "Negative acquisition timestamp");
    detail::require(timestamp_ns > last_stamp_ns_, "Non-monotonic acquisition timestamp");
    const bool gap = last_stamp_ns_ >= 0 && timestamp_ns - last_stamp_ns_ >= max_frame_gap_ns;
    engine_.process(timestamp_ns * 1e-9, origin, returns, gap || source_discontinuity);
    last_stamp_ns_ = timestamp_ns;
  }

  const VoxelMap& voxel_points() const noexcept { return engine_.map; }
  std::uint64_t confirmed_free_voxels() const noexcept { return engine_.permanent.cells; }
  std::uint64_t erased_points() const noexcept { return engine_.erased_points; }
  std::uint64_t blocked_points() const noexcept { return engine_.blocked_points; }
  std::uint32_t processed_frames() const noexcept { return engine_.frame; }

private:
  detail::Engine engine_;
  std::int64_t last_stamp_ns_ = -1;
};

} // namespace voxel_deghost

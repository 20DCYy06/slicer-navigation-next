// Standalone Noetic replay of the mapper core. Read only serialized local bag records.
#include "observed_map_core.cpp"
#include <fstream>
#include <filesystem>
#include <chrono>

namespace fs=std::filesystem;
using Clock=std::chrono::steady_clock;
constexpr int N=200*200;

template<typename T> void wire(std::istream& in, T& msg) {
    uint32_t n;
    in.read(reinterpret_cast<char*>(&n),sizeof(n));
    if (n>16*1024*1024 || !in) throw std::runtime_error("bad input");
    std::vector<uint8_t> bytes(n);
    in.read(reinterpret_cast<char*>(bytes.data()),n);
    ros::serialization::IStream s(bytes.data(),n);
    ros::serialization::deserialize(s,msg);
    if (!in || s.getLength()) throw std::runtime_error("short or extra data");
}
geometry_msgs::TransformStamped transform(const double *d) {
    geometry_msgs::TransformStamped t;
    auto &u=t.transform;
    u.translation.x=d[0];u.translation.y=d[1];u.translation.z=d[2];
    u.rotation.x=d[3];u.rotation.y=d[4];u.rotation.z=d[5];u.rotation.w=d[6];
    return t;
}

// Store only persistent mapper state, avoiding the need to replay earlier blocks.
// The tree is read exclusively for cells whose hit bit is set.
class Checkpoint {
public:
    static void state(ObservationGrid& g, std::fstream& f, bool save) {
        auto io=[&](auto& v) {
            auto p=reinterpret_cast<char*>(&v);
            if (save) f.write(p,sizeof(v)); else f.read(p,sizeof(v));
            if (!f) throw std::runtime_error("bad checkpoint");
        };
        auto& o=g.grid.info.origin.position;
        io(o.x);io(o.y);io(g.grid.header.stamp.sec);io(g.grid.header.stamp.nsec);
        g.initialized=true;
        for (int k=0;k<N;++k) {
            bool hit=g.hit[k];io(hit);g.hit[k]=hit;
            if (hit) {
                octomap::point3d p(o.x+(k%200+.5)*.05,o.y+(k/200+.5)*.05,.025f);
                float v=save?g.tree.search(p)->getLogOdds():0.f;
                io(v);
                if (!save) g.tree.setNodeValue(p,v);
            }
        }
        for (auto& b:g.planning_belief) {
            float v=b.getLogOdds();io(v);if (!save) b.setLogOdds(v);
        }
    }
    static void record(ObservationGrid& g,std::ostream& out) {
        out.write(reinterpret_cast<const char*>(g.grid.data.data()),N);
        if (!g.history.data.empty()) {
            out.write(reinterpret_cast<const char*>(g.history.data.data()),N);
            // Distinguish measured traversals from current footprint-based free labels.
            std::vector<int8_t> ev(N);
            for (int k=0;k<N;++k) ev[k]=g.traversed[k] ? 1 : 0;
            out.write(reinterpret_cast<const char*>(ev.data()),N);
        }
    }
};
int main(int argc,char**argv) {
    if (argc<3) return 2;
    const auto pause = fs::path(argv[1]).parent_path().parent_path()/"STOP";
    ObservationGrid map("map",true),odom("odom",false);
    const indoor::Bounds footprint{-.175,.105,-.18,.18};
    indoor::CandidateNearFilter filter;
    fs::path resume;
    for(int i=2;i<argc;++i) {
        const fs::path src(argv[i]),dest=fs::path(argv[1])/src.parent_path().filename();
        fs::create_directories(dest);
        if (fs::exists(dest/"state.bin") && fs::exists(dest/"grids.bin")) {
            resume=dest/"state.bin";continue;
        }
        if (!resume.empty()) {
            std::fstream f(resume,std::ios::in|std::ios::binary);
            Checkpoint::state(map,f,false);Checkpoint::state(odom,f,false);resume.clear();
        }
        std::ifstream in(src,std::ios::binary);
        std::ofstream out(dest/"grids.tmp",std::ios::binary);
        if (!in || !out) return 3;
        uint64_t ts;
        size_t rows=0;
        auto start=Clock::now();
        while(in.read(reinterpret_cast<char*>(&ts),8)) {
            if (rows%10==0 && fs::exists(pause)) {
                std::cerr<<"Paused before committing "<<dest.filename()<<std::endl;
                return 9;
            }
            double values[49];in.read(reinterpret_cast<char*>(values),sizeof(values));
            sensor_msgs::LaserScan scan,raw;
            sensor_msgs::PointCloud2 cloud;
            wire(in,scan);wire(in,raw);wire(in,cloud);
            if (scan.header.stamp.toNSec()!=ts || raw.header.stamp!=scan.header.stamp ||
                cloud.header.stamp!=scan.header.stamp) return 4;
            tf2::Transform mount,laser;
            tf2::fromMsg(transform(values+28).transform,mount);
            tf2::fromMsg(transform(values+35).transform,laser);
            if (!filter.compute(cloud,mount,laser.getOrigin(),scan,raw)) return 5;
            if (!map.integrate(scan,raw,transform(values),transform(values+7),footprint,filter) ||
                !odom.integrate(scan,raw,transform(values+14),transform(values+21),footprint,filter)) return 6;
            out.write(reinterpret_cast<char*>(&ts),8);
            Checkpoint::record(map,out);Checkpoint::record(odom,out);
            ++rows;
        }
        out.close();
        if (!out || !rows || !in.eof() || in.gcount()!=0) return 7;
        std::fstream f(dest/"state.tmp",std::ios::out|std::ios::binary);
        Checkpoint::state(map,f,true);Checkpoint::state(odom,f,true);f.close();
        if (!f) return 8;
        fs::rename(dest/"grids.tmp",dest/"grids.bin");
        fs::rename(dest/"state.tmp",dest/"state.bin");
        std::cout<<dest.filename()<<" "<<rows<<" "<<std::chrono::duration<double>(Clock::now()-start).count()<<std::endl;
    }
}

// Feed simulated first echoes through the research mapper core.
#include "observed_map_core.cpp"
#include <memory>
#include <map>

extern "C" void* new_map() { return new ObservationGrid("map",true); }
extern "C" void delete_map(ObservationGrid* p) { delete p; }

// Lab-only paging to assess missions larger than the field node's 10 m grid.
// Preserve the same world lattice, protection tree, hit flags and planning log odds.
// Untouched positions are unknown. The caller supplies no obstacle labels.
class Checkpoint {
    std::map<std::pair<int,int>,std::pair<bool,float>> storage;
public:
    void slide(ObservationGrid& g,double x,double y) {
        if (!g.initialized) return;
        auto& o=g.grid.info.origin.position;
        if (std::abs(x-o.x-5.)<1.5 && std::abs(y-o.y-5.)<1.5) return;
        const int ox=std::lround(o.x/.05), oy=std::lround(o.y/.05);
        const int nx=int(std::floor(x/.05))-100, ny=int(std::floor(y/.05))-100;
        for (int k=0;k<40000;++k)
            storage[{ox+k%200,oy+k/200}]={g.hit[k],g.planning_belief[k].getLogOdds()};
        o.x=nx*.05;o.y=ny*.05;
        for (int k=0;k<40000;++k) {
            auto v=storage.find({nx+k%200,ny+k/200});
            g.hit[k]=v!=storage.end() && v->second.first;
            g.planning_belief[k].setLogOdds(v==storage.end()?0.f:v->second.second);
        }
    }
};

extern "C" void* new_cache() { return new Checkpoint; }
extern "C" void delete_cache(Checkpoint* p) { delete p; }
extern "C" void slide(Checkpoint* p,ObservationGrid* g,double x,double y) {p->slide(*g,x,y);}

static int frame(ObservationGrid* p, unsigned seq, const double* pose,
                 int n, const float* samples, int8_t* now, int8_t* belief, double* origin, int stride) {
    const indoor::Bounds body{-.175,.105,-.18,.18};
    const tf2::Vector3 optical(.06,0.,.115);
    sensor_msgs::LaserScan scan;
    scan.header.stamp.fromNSec((uint64_t(seq)+1)*100000000);
    scan.angle_min=-M_PI;scan.angle_max=M_PI;scan.angle_increment=M_PI/360.;
    scan.range_min=.05;scan.range_max=20.;scan.ranges.assign(720,INFINITY);
    sensor_msgs::PointCloud2 points;
    points.width=n;points.height=1;points.row_step=12*n;
    points.point_step=12;points.data.resize(12*n);
    for (std::string s:{"x","y","z"}) {
        sensor_msgs::PointField c;c.name=s;c.offset=4*points.fields.size();
        c.datatype=c.FLOAT32;c.count=1;points.fields.push_back(c);
    }
    for (int i=0;i<n;++i) {
        const float q[3]={samples[stride*i],samples[stride*i+1],stride==3?samples[stride*i+2]:.115f};
        std::memcpy(points.data.data()+12*i,q,12);
        if (q[2]<.05f || q[2]>.50f) continue;
        if (q[0]>=-.10f && q[0]<=.17f && std::abs(q[1])<=.11f && q[2]>=.23f) continue;
        const auto a=std::atan2(double(q[1]),double(q[0]));
        const float r=std::hypot(q[0],q[1]);
        auto j=size_t((a-scan.angle_min)/scan.angle_increment);
        if (j<720 && r>=scan.range_min && r<scan.range_max) scan.ranges[j]=std::min(scan.ranges[j],r);
    }
    const auto raw=scan;
    if (stride==3) for (int i=0;i<720;++i) {
        const double a=scan.angle_min+double(scan.angle_increment)*i;
        const float d=raw.ranges[i];
        if (std::abs(d*std::cos(a))<=.125 && std::abs(d*std::sin(a))<=.113) scan.ranges[i]=NAN;
    }
    indoor::CandidateNearFilter filter;
    if (!filter.compute(points,tf2::Transform::getIdentity(),optical,scan,raw)) return 1;
    geometry_msgs::TransformStamped base,sensor;
    base.transform.rotation.z=std::sin(pose[2]/2.);base.transform.rotation.w=std::cos(pose[2]/2.);
    base.transform.translation.x=pose[0];base.transform.translation.y=pose[1];
    sensor=base;
    sensor.transform.translation.x+=.06*std::cos(pose[2]);
    sensor.transform.translation.y+=.06*std::sin(pose[2]);
    sensor.transform.translation.z=.115;
    if (!p->integrate(scan,raw,base,sensor,body,filter)) return 2;
    origin[0]=p->grid.info.origin.position.x;origin[1]=p->grid.info.origin.position.y;
    std::memcpy(now,p->grid.data.data(),p->grid.data.size());
    std::memcpy(belief,p->history.data.data(),p->history.data.size());
    return 0;
}

extern "C" int virtual_frame(ObservationGrid* p, unsigned seq, const double* pose,
                            int n, const float* xy, int8_t* now, int8_t* belief, double* origin) {
    return frame(p,seq,pose,n,xy,now,belief,origin,2);
}
extern "C" int virtual_xyz_frame(ObservationGrid* p, unsigned seq, const double* pose,
                                int n, const float* xyz, int8_t* now, int8_t* belief, double* origin) {
    return frame(p,seq,pose,n,xyz,now,belief,origin,3);
}

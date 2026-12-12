// Feed simulated, horizontal first echoes through the research mapper core.
#include "observed_map_core.cpp"
#include <memory>

extern "C" void* new_map() { return new ObservationGrid("map",true); }
extern "C" void delete_map(ObservationGrid* p) { delete p; }

extern "C" int virtual_frame(ObservationGrid* p, unsigned seq, const double* pose,
                            int n, const float* xy, int8_t* now, int8_t* belief, double* origin) {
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
        const float q[3]={xy[2*i],xy[2*i+1],.115f};
        std::memcpy(points.data.data()+12*i,q,12);
        const auto a=std::atan2(double(q[1]),double(q[0]));
        const float r=std::hypot(q[0],q[1]);
        auto j=size_t((a-scan.angle_min)/scan.angle_increment);
        if (j<720 && r>=scan.range_min && r<scan.range_max) scan.ranges[j]=std::min(scan.ranges[j],r);
    }
    // No self returns or overhead arm points in this synthetic scene.
    const auto raw=scan;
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

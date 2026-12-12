#include "observed_map_core.cpp"

#include <initializer_list>
#include <iostream>

namespace {
constexpr indoor::Bounds body{-.175,.105,-.180,.180};
const tf2::Vector3 optical(.060,0.,.115);
const double deg=std::acos(-1.)/180.;
constexpr int front_cell=102*200+102;

struct ScanBin { int angle_deg_times_two; float range; };

class Run {
    unsigned sequence=0;

public:
    ObservationGrid map{"map",true}, odom{"odom",false};

    void scan(std::initializer_list<ScanBin> bins, double x=0., double y=0., double yaw_deg=0.,
              bool extra_hit=false) {
        sensor_msgs::LaserScan s;
        s.header.stamp=ros::Time(++sequence,0);
        s.angle_min=-180*deg;
        s.angle_max=180*deg;
        s.angle_increment=.5*deg;
        s.range_min=.05;
        s.range_max=20.;
        s.ranges.assign(720,std::numeric_limits<float>::infinity());
        for (const auto& bin : bins) s.ranges.at(360+bin.angle_deg_times_two)=bin.range;

        // The distant background point permits real scan/cloud validation while
        // leaving the cell under test to 2-D rays. The optional near returns
        // exercise same-frame 3-D hit priority through the real PCL filter.
        const float points[][3]={{-.82f,.31f,.115f},
                                {.125f,.125f,.109f},{.125f,.125f,.113f},
                                {.125f,.125f,.117f},{.125f,.125f,.121f}};
        sensor_msgs::PointCloud2 cloud;
        cloud.width=extra_hit ? 5 : 1;
        cloud.height=1;
        cloud.point_step=sizeof(points[0]);
        cloud.row_step=cloud.width*cloud.point_step;
        cloud.data.resize(cloud.row_step);
        std::memcpy(cloud.data.data(),points,cloud.row_step);
        for (const char* name : {"x","y","z"}) {
            sensor_msgs::PointField field;
            field.name=name;
            field.offset=sizeof(float)*cloud.fields.size();
            field.datatype=sensor_msgs::PointField::FLOAT32;
            field.count=1;
            cloud.fields.push_back(field);
        }

        tf2::Quaternion rotation;
        rotation.setRPY(0.,0.,yaw_deg*deg);
        const tf2::Transform pose(rotation,tf2::Vector3(x,y,0.));
        geometry_msgs::TransformStamped base, laser;
        base.transform=tf2::toMsg(pose);
        laser.transform=tf2::toMsg(tf2::Transform(rotation,pose*optical));
        indoor::CandidateNearFilter filter;
        if (!filter.compute(cloud,tf2::Transform::getIdentity(),optical,s,s) ||
            !map.integrate(s,s,base,laser,body,filter) || !odom.integrate(s,s,base,laser,body,filter)) {
            throw std::runtime_error("synthetic frame rejected");
        }
    }
};

int failures=0;

void check(const char* name, const Run& run, int cell, int protection, int planning) {
    const int map=run.map.grid.data.at(cell), odom=run.odom.grid.data.at(cell);
    const int history=run.map.history.data.at(cell);
    const bool pass=map==protection && odom==protection && history==planning;
    failures+=!pass;
    std::cout << (pass ? "PASS " : "FAIL ") << name << ": map/odom/history="
              << map << '/' << odom << '/' << history << " expected "
              << protection << '/' << protection << '/' << planning << '\n';
}
} // namespace

int main() {
    Run inside_only;
    inside_only.scan({{139,.70f}});
    check("69.5 deg has no external segment",inside_only,front_cell,-1,-1);

    Run external;
    external.scan({{132,.70f}});
    check("66 deg has an external segment",external,front_cell,0,0);

    Run mixed;
    mixed.scan({{132,.70f},{139,.70f}});
    check("one external ray qualifies the cell",mixed,front_cell,0,0);

    Run multiple;
    for (int i=0;i<4;++i) multiple.scan({{90,.175f}});
    for (int i=0;i<3;++i) multiple.scan({{132,.70f},{134,.70f}});
    check("several external rays contribute one miss per frame",multiple,front_cell,100,100);

    Run shifted_inside, shifted_external;
    constexpr int shifted_cell=102*200+103;
    shifted_inside.scan({{139,.70f}},.016,.038,-17.);
    check("69.5 deg at shifted and rotated pose",shifted_inside,shifted_cell,-1,-1);
    shifted_external.scan({{132,.70f}},.016,.038,-17.);
    check("66 deg at shifted and rotated pose",shifted_external,shifted_cell,0,0);

    Run occupied;
    // A second bin terminates at (.124,.124) in the same grid cell.
    for (int i=0;i<2;++i) occupied.scan({{90,.175f},{132,.70f},{139,.70f}});
    check("same-frame 2-D endpoint wins",occupied,front_cell,100,100);
    for (int i=0;i<30;++i) occupied.scan({{139,.70f}});
    check("inside-only traversals preserve old occupancy",occupied,front_cell,100,100);
    for (int i=0;i<30;++i) occupied.scan({{132,.70f}});
    check("external traversals clear old occupancy",occupied,front_cell,0,0);

    Run extra_hit;
    for (int i=0;i<2;++i) extra_hit.scan({{132,.70f}},0.,0.,0.,true);
    check("same-frame supplementary 3-D endpoint wins",extra_hit,front_cell,100,100);

    Run inferred;
    constexpr int inner_cell=102*200+101;
    inferred.scan({{-360,.7f}});
    check("fully covered cell can infer current free",inferred,inner_cell,0,0);
    inferred.scan({{-360,.7f}},-.30,0.);
    check("interior inference leaves no historic miss",inferred,inner_cell,-1,-1);
    return failures ? 1 : 0;
}

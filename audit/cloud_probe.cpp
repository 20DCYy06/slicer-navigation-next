// Reuse the same near-field PCL code on unthinned and registered samples.
#include "candidate_near_filter.hpp"

extern "C" int near_mask(const float* xyz, unsigned n, uint8_t* rejected) {
    sensor_msgs::LaserScan scan;
    scan.ranges.assign(720, INFINITY);
    scan.angle_min=-M_PI; scan.angle_max=M_PI; scan.angle_increment=M_PI/360.;
    scan.range_min=.05; scan.range_max=20.;
    sensor_msgs::PointCloud2 cloud;
    cloud.width=n; cloud.height=1; cloud.row_step=n*12; cloud.point_step=12;
    cloud.data.resize(cloud.row_step);
    if(n) std::memcpy(cloud.data.data(),xyz,cloud.row_step);
    for (const std::string key:{"x","y","z"}) {
        sensor_msgs::PointField field;
        field.name=key;field.offset=4*cloud.fields.size();
        field.datatype=sensor_msgs::PointField::FLOAT32;field.count=1;cloud.fields.push_back(field);
    }
    indoor::CandidateNearFilter filter;
    tf2::Vector3 origin(.06,0.,.115);
    if(!filter.compute(cloud,tf2::Transform(tf2::Quaternion::getIdentity(),origin),
                       origin,scan,scan)) return 1;
    std::copy(filter.rejected().begin(),filter.rejected().end(),rejected);
    return 0;
}

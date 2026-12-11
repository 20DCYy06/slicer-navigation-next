// A short-range evidence grid for the first indoor run. Use OctoMap's ray traversal
// on one horizontal slice. Nav2's two native costmaps add their own inflation.
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>
#include <octomap/OcTree.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>
#include "lidar_slice.hpp"

class ObservedMap {
    static constexpr double res = .05;
    static constexpr int width = 200;
    ros::NodeHandle node, priv{"~"};
    tf2_ros::Buffer tf;
    tf2_ros::TransformListener listener{tf};
    octomap::OcTree tree{res};
    nav_msgs::OccupancyGrid grid;
    std::vector<bool> traversed;
    std::vector<bool> hit;
    std::vector<octomap::OcTreeNode> planning_belief;
    std::vector<std::int8_t> planning_memory;
    ros::Publisher out, map_out;
    message_filters::Subscriber<sensor_msgs::LaserScan> scan, raw;
    message_filters::Subscriber<sensor_msgs::PointCloud2> cloud;
    message_filters::TimeSynchronizer<sensor_msgs::LaserScan,sensor_msgs::LaserScan,
                                      sensor_msgs::PointCloud2> triple{scan,raw,cloud,8};
    double xmin=0, xmax=0, ymin=0, ymax=0;
    bool initialized=false;

    int index(const octomap::OcTreeKey& key) const {
        const auto p=tree.keyToCoord(key);
        const int x=std::floor((p.x()-grid.info.origin.position.x)/res);
        const int y=std::floor((p.y()-grid.info.origin.position.y)/res);
        return x>=0 && x<width && y>=0 && y<width ? y*width+x : -1;
    }
    void update(const sensor_msgs::LaserScan::ConstPtr& s,const sensor_msgs::LaserScan::ConstPtr& original,
                const sensor_msgs::PointCloud2::ConstPtr& points) {
        if (s->header.frame_id!=original->header.frame_id || s->ranges.size()!=original->ranges.size() ||
            s->angle_min!=original->angle_min || s->angle_increment!=original->angle_increment) return;
        if (s->header.frame_id!="base_link" || s->header.stamp.isZero() ||
            s->header.stamp<=grid.header.stamp || !std::isfinite(s->angle_min) || !std::isfinite(s->angle_increment) ||
            s->angle_increment<=0) return;
        const double age=(ros::Time::now()-s->header.stamp).toSec();
        if (age<0 || age>.45) return;
        geometry_msgs::TransformStamped base, laser, cloud_mount;
        try {
            base=tf.lookupTransform("map","base_link",s->header.stamp,ros::Duration(.12));
            laser=tf.lookupTransform("map","laser_link",s->header.stamp,ros::Duration(.02));
            cloud_mount=tf.lookupTransform("base_link",points->header.frame_id,s->header.stamp,ros::Duration(.02));
        } catch (const tf2::TransformException& e) {
            ROS_WARN_THROTTLE(2,"scan-time transform: %s",e.what()); return;
        }
        const double x=base.transform.translation.x, y=base.transform.translation.y;
        const double yaw=tf2::getYaw(base.transform.rotation), c=std::cos(yaw), sn=std::sin(yaw);
        const auto& origin=laser.transform.translation;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
            !std::isfinite(origin.x) || !std::isfinite(origin.y)) return;
        if (!initialized) {
            grid.info.origin.position.x=std::floor(x/res)*res-width*res*.5;
            grid.info.origin.position.y=std::floor(y/res)*res-width*res*.5;
            initialized=true;
        }
        octomap::Pointcloud ends;
        for (size_t i=0;i<s->ranges.size();++i) {
            double r=s->ranges[i];
            const double angle=s->angle_min+i*s->angle_increment;
            // A body-masked return may be replaced by a farther wall on /scan.
            // Use the nearer unmasked external hit, including when /scan has no hit.
            const double raw_r=original->ranges[i];
            if (std::isfinite(raw_r) && raw_r>=s->range_min && raw_r<s->range_max) {
                const double bx=raw_r*std::cos(angle), by=raw_r*std::sin(angle);
                if ((bx<xmin || bx>xmax || by<ymin || by>ymax) &&
                    (!std::isfinite(r) || r<s->range_min || raw_r<r)) r=raw_r;
            }
            const double a=yaw+angle;
            if (std::isfinite(r) && r>=s->range_min && r<s->range_max)
                ends.push_back(x+r*std::cos(a),y+r*std::sin(a),.025);
        }
        // No valid rays means no fresh obstacle evidence for the Guard.
        if (ends.size()==0) return;
        octomap::KeySet free, occupied;
        tree.computeUpdate(ends,{float(origin.x),float(origin.y),.025f},free,occupied,7.0);
        std::fill(traversed.begin(),traversed.end(),false);
        std::vector<bool> frame_hit(width*width,false);
        for (const auto& k : free) {
            const int i=index(k);
            if (i<0 || occupied.count(k)) continue;
            traversed[i]=true;
            // A single return marks immediately. Several observed traversals
            // extinguish it. Missing rays never clear previously seen obstacles.
            if (hit[i]) {
                auto* n=tree.updateNode(k,false);
                hit[i]=tree.isNodeOccupied(n);
            }
        }
        for (const auto& k : occupied) {
            int i=index(k);
            if (i>=0) {
                frame_hit[i]=true;
                hit[i]=true;
                // The Guard retains a new obstacle until repeated measured clears.
                tree.setNodeValue(k,tree.getClampingThresMaxLog());
            }
        }
        tf2::Transform map_from_base, map_from_laser, base_from_cloud;
        tf2::fromMsg(base.transform,map_from_base);
        tf2::fromMsg(laser.transform,map_from_laser);
        tf2::fromMsg(cloud_mount.transform,base_from_cloud);
        std::vector<size_t> extra_hits;
        indoor::addLidarSlice(*points,base_from_cloud,map_from_base,
            map_from_base.inverse()*map_from_laser.getOrigin(),{xmin,xmax,ymin,ymax},.50,
            grid,hit,traversed,extra_hits);
        for (const auto k : extra_hits) {
            frame_hit[k]=true;
            hit[k]=true;
            const auto x=grid.info.origin.position.x+(k%width+.5)*res;
            const auto y=grid.info.origin.position.y+(k/width+.5)*res;
            tree.setNodeValue(octomap::point3d(x,y,.025),tree.getClampingThresMaxLog());
        }
        grid.header.stamp=s->header.stamp;
        nav_msgs::OccupancyGrid history=grid;
        // OctoMap's default 0.7 hit cannot confirm a persistent obstacle from
        // an unknown prior in one frame. Two consistent hits reach 0.845.
        const float confirmed=octomap::logodds(.8);
        const double half=res*(std::abs(c)+std::abs(sn))/2;
        for (int j=0;j<width;++j) for (int i=0;i<width;++i) {
            const double dx=grid.info.origin.position.x+(i+.5)*res-x;
            const double dy=grid.info.origin.position.y+(j+.5)*res-y;
            const double bx=c*dx+sn*dy, by=-sn*dx+c*dy;
            const bool inside=bx-half>=xmin && bx+half<=xmax && by-half>=ymin && by+half<=ymax;
            int k=j*width+i;
            grid.data[k]=hit[k] ? 100 : ((traversed[k] || inside) ? 0 : -1);
            // Fuse at most once per scan and cell, even where 2D and 3D agree.
            // Losing sight of a weak hit supplies no evidence of free space.
            auto& belief=planning_belief[k];
            if (frame_hit[k]) {
                tree.integrateHit(&belief);
                planning_memory[k]=belief.getLogOdds()>=confirmed ? 100 : -1;
            } else if (traversed[k]) {
                tree.integrateMiss(&belief);
                if (belief.getLogOdds()>=confirmed) planning_memory[k]=100;
                else planning_memory[k]=tree.isNodeOccupied(belief) ? -1 : 0;
            } else if (inside && !hit[k] && belief.getLogOdds()==0.f) {
                // The footprint can initialize its interior without adding ray evidence.
                planning_memory[k]=0;
            }
            history.data[k]=frame_hit[k] ? 100 : planning_memory[k];
        }
        out.publish(grid);
        map_out.publish(history);
    }
public:
    ObservedMap() : traversed(width*width,false),hit(width*width,false),
                    planning_belief(width*width),planning_memory(width*width,-1) {
        const auto ns=priv.param<std::string>("motion_ns","/ugv/motion");
        XmlRpc::XmlRpcValue corners;
        if (!node.getParam(ns+"/footprint",corners) || corners.size()!=4)
            throw std::runtime_error("four measured footprint corners required");
        xmin=ymin=std::numeric_limits<double>::infinity(); xmax=ymax=-xmin;
        for (int i=0;i<4;++i) {
            double x=corners[i][0], y=corners[i][1];
            xmin=std::min(xmin,x); xmax=std::max(xmax,x); ymin=std::min(ymin,y); ymax=std::max(ymax,y);
        }
        if (std::abs(xmin+.175)>1e-6 || std::abs(xmax-.105)>1e-6 ||
            std::abs(ymin+.180)>1e-6 || std::abs(ymax-.180)>1e-6)
            throw std::runtime_error("expected measured indoor footprint in configured namespace");
        grid.header.frame_id="map"; grid.info.width=grid.info.height=width; grid.info.resolution=res;
        grid.info.origin.orientation.w=1; grid.data.resize(width*width,-1);
        out=node.advertise<nav_msgs::OccupancyGrid>("/ugv/research/observed",1,false);
        map_out=node.advertise<nav_msgs::OccupancyGrid>("/ugv/research/map",1,false);
        scan.subscribe(node,"/scan",2);
        raw.subscribe(node,"/scan_raw",2);
        cloud.subscribe(node,"/cloud_registered_body",2);
        triple.registerCallback(boost::bind(&ObservedMap::update,this,_1,_2,_3));
    }
};

int main(int argc,char** argv) {
    ros::init(argc,argv,"slicer_indoor_observed_map");
    ObservedMap mapper;
    ros::spin();
}

// A rolling observation window in each frame and a growing planning map.
// Nav2's two native costmaps add their own inflation.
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
#include "candidate_near_filter.hpp"
#include "lidar_slice.hpp"
#include "planning_belief.hpp"

namespace {
struct RayInterval {
    double enter=0., leave=1.;

    bool clipAxis(double start,double delta,double lo,double hi) {
        if (delta==0.) return lo<=start && start<=hi;
        double first=(lo-start)/delta, last=(hi-start)/delta;
        if (first>last) std::swap(first,last);
        enter=std::max(enter,first);
        leave=std::min(leave,last);
        return enter<leave;
    }

    bool clip(const tf2::Vector3& start,const tf2::Vector3& delta,const indoor::Bounds& bounds) {
        return clipAxis(start.x(),delta.x(),bounds.xmin,bounds.xmax) &&
               clipAxis(start.y(),delta.y(),bounds.ymin,bounds.ymax);
    }
};

bool cellInsideBody(double bx,double by,double half,const indoor::Bounds& body) {
    return bx-half>=body.xmin && bx+half<=body.xmax && by-half>=body.ymin && by+half<=body.ymax;
}
} // namespace

// Both frames integrate the same rays independently on their own 5 cm lattice.
class ObservationGrid {
    static constexpr double res = .05;
    static constexpr double max_range = 7.;
    static constexpr int width = 200;
    octomap::OcTree tree{res};
    octomap::KeyRay scan_keys;
    std::vector<bool> traversed, hit;
    std::vector<octomap::OcTreeNode> planning_belief;
    const bool rolling;
    bool initialized=false;

    int first_x=0, first_y=0;
    size_t history_offset=0;

    // Enlarge only the planner's published map. The two short-range maps
    // remain fixed-size, with cell boundaries on the OctoMap lattice.
    void includeWindow(int x, int y) {
        auto& info=history.info;
        auto& p=info.origin.position;
        const int ox=std::lround(p.x/res), oy=std::lround(p.y/res);
        const int w=info.width, h=info.height;
        const int left=std::min(x,ox), bottom=std::min(y,oy);
        const int nw=std::max(x+width,ox+w)-left, nh=std::max(y+width,oy+h)-bottom;
        if (nw!=w || nh!=h) {
            std::vector<int8_t> data(size_t(nw)*nh,-1);
            std::vector<octomap::OcTreeNode> belief(data.size());
            for (int j=0;j<h;++j) {
                const size_t dest=size_t(j+oy-bottom)*nw+(ox-left);
                std::copy_n(history.data.begin()+size_t(j)*w,w,data.begin()+dest);
                for (int i=0;i<w;++i)
                    belief[dest+i].setLogOdds(planning_belief[size_t(j)*w+i].getLogOdds());
            }
            history.data.swap(data);
            planning_belief.swap(belief);
            p.x=left*res; p.y=bottom*res;
            info.width=nw; info.height=nh;
        }
        history_offset=size_t(y-bottom)*nw+(x-left);
    }

    bool centerWindow(double x,double y) {
        auto& p=grid.info.origin.position;
        if (initialized && !rolling) {
            // The fixed-size replay ABI supplies its own origin and pages.
            first_x=tree.coordToKey(p.x+res/2);
            first_y=tree.coordToKey(p.y+res/2);
            if (!planning_belief.empty()) history.info=grid.info;
            return true;
        }
        const double dx=x-p.x-width*res/2, dy=y-p.y-width*res/2;
        if (initialized && std::max(std::abs(dx),std::abs(dy))<1.5) return true;
        // Never allocate a rectangle between disjoint localization frames.
        if (initialized && std::max(std::abs(dx),std::abs(dy))>=width*res) return false;
        const double extent=((1u << (tree.getTreeDepth()-1))-width/2)*res;
        if (std::max(std::abs(x),std::abs(y))>=extent) return false;
        const int nx=int(std::floor(x/res))-width/2;
        const int ny=int(std::floor(y/res))-width/2;
        p.x=nx*res; p.y=ny*res;
        first_x=tree.coordToKey(p.x+res/2);
        first_y=tree.coordToKey(p.y+res/2);
        if (!initialized) {
            if (!planning_belief.empty()) history.info=grid.info;
            initialized=true;
            return true;
        }
        if (!planning_belief.empty()) includeWindow(nx,ny);
        const auto z=tree.coordToKey(res/2);
        for (int j=0;j<width;++j) for (int i=0;i<width;++i) {
            const auto* node=tree.search(octomap::OcTreeKey(first_x+i,first_y+j,z));
            hit[j*width+i]=node && tree.isNodeOccupied(node);
        }
        return true;
    }

    int index(const octomap::OcTreeKey& key) const {
        const int x=key[0]-first_x, y=key[1]-first_y;
        return x>=0 && x<width && y>=0 && y<width ? y*width+x : -1;
    }

    void scanEvidence(const std::vector<tf2::Vector3>& ends,const tf2::Vector3& origin,
                      double x,double y,double c,double sn,const indoor::Bounds& body,
                      const octomap::KeySet& occluded,
                      std::vector<octomap::OcTreeKey>& clears,octomap::KeySet& occupied) {
        const auto to_body = [&](const tf2::Vector3& v) {
            return tf2::Vector3(c*v.x()+sn*v.y(),-sn*v.x()+c*v.y(),0.);
        };
        const tf2::Vector3 base_position(x,y,0.);
        const auto start_in_body=to_body(origin-base_position);
        const double half=res*(std::abs(c)+std::abs(sn))/2;
        const double mx=(body.xmin+body.xmax)/2, my=(body.ymin+body.ymax)/2;
        const double body_x=x+c*mx-sn*my, body_y=y+sn*mx+c*my;
        const double hx=(body.xmax-body.xmin)/2, hy=(body.ymax-body.ymin)/2;
        const double extent_x=std::abs(c)*hx+std::abs(sn)*hy+res/2;
        const double extent_y=std::abs(sn)*hx+std::abs(c)*hy+res/2;
        const octomap::point3d start(origin.x(),origin.y(),.025f);
        for (const auto& end : ends) {
            // Keep OctoMap's original endpoint, range cap and endpoint exclusion.
            octomap::point3d stop(end.x(),end.y(),.025f);
            const auto displacement=stop-start;
            if (displacement.norm()<=max_range) {
                octomap::OcTreeKey k;
                if (tree.coordToKeyChecked(stop,k)) occupied.insert(k);
            } else {
                stop=start+displacement.normalized()*float(max_range);
            }
            if (!tree.computeRayKeys(start,stop,scan_keys)) continue;

            const auto delta=end-origin;
            const double length=std::hypot(delta.x(),delta.y());
            const double limit=length>max_range ? max_range/length : 1.;
            RayInterval in_body{0.,limit};
            const bool crosses_body=in_body.clip(start_in_body,to_body(delta),body);
            for (const auto& k : scan_keys) {
                // A refused near return is neither a hit nor permission for an adjacent
                // beam in the same projected cell to clear this column or its shadow.
                if (occluded.count(k)) break;
                const int i=index(k);
                if (i<0 || traversed[i]) continue;
                const double cx=tree.keyToCoord(k[0]), cy=tree.keyToCoord(k[1]);
                // Check overlap along the axes of both rectangles.
                if (std::abs(cx-body_x)<extent_x && std::abs(cy-body_y)<extent_y) {
                    const auto center=to_body(tf2::Vector3(cx,cy,0.)-base_position);
                    const double bx=center.x(), by=center.y();
                    const bool overlaps_body=bx+half>body.xmin && bx-half<body.xmax &&
                                             by+half>body.ymin && by-half<body.ymax;
                    if (overlaps_body && !cellInsideBody(bx,by,half,body)) {
                        // Qualify each ray before combining evidence across beams.
                        const indoor::Bounds cell{cx-res/2,cx+res/2,cy-res/2,cy+res/2};
                        RayInterval in_cell{0.,limit};
                        if (!in_cell.clip(origin,delta,cell)) continue;
                        const double before=std::min(in_cell.leave,in_body.enter)-in_cell.enter;
                        const double after=in_cell.leave-std::max(in_cell.enter,in_body.leave);
                        const double outside=crosses_body ? std::max(before,after) : in_cell.leave-in_cell.enter;
                        if (outside*length<=1e-7) continue;
                    }
                }
                traversed[i]=true;
                if (hit[i]) clears.push_back(k);
            }
        }
    }
public:
    nav_msgs::OccupancyGrid grid, history;

    ObservationGrid(const char* frame,bool build_history,bool move_window=false)
        : traversed(width*width,false),hit(width*width,false),
          planning_belief(build_history ? width*width : 0),rolling(move_window) {
        grid.header.frame_id=frame;
        grid.info.width=grid.info.height=width;
        grid.info.resolution=res;
        grid.info.origin.orientation.w=1;
        grid.data.resize(width*width,-1);
        if (build_history) history=grid;
    }

    bool integrate(const sensor_msgs::LaserScan& scan,const sensor_msgs::LaserScan& raw,
                   const geometry_msgs::TransformStamped& base,const geometry_msgs::TransformStamped& laser,
                   const indoor::Bounds& body,const indoor::CandidateNearFilter& filter) {
        if (scan.header.stamp<=grid.header.stamp) return false;
        const double x=base.transform.translation.x, y=base.transform.translation.y;
        const double yaw=tf2::getYaw(base.transform.rotation), c=std::cos(yaw), sn=std::sin(yaw);
        const auto& origin=laser.transform.translation;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
            !std::isfinite(origin.x) || !std::isfinite(origin.y)) return false;
        std::vector<tf2::Vector3> ends;
        ends.reserve(scan.ranges.size());
        const auto bins=filter.scanBins(scan.ranges.size(),body);
        tf2::Transform grid_from_base, grid_from_laser;
        tf2::fromMsg(base.transform,grid_from_base);
        tf2::fromMsg(laser.transform,grid_from_laser);
        for (size_t i=0;i<scan.ranges.size();++i) {
            // Both legacy scans share this bearing. A rejected return supplies
            // neither a mark nor a ray to a more distant endpoint.
            if (bins[i].blocked) continue;
            double r=scan.ranges[i];
            const double angle=scan.angle_min+i*scan.angle_increment;
            // A body-masked return may be replaced by a farther wall on /scan.
            // Use the nearer unmasked external hit, including when /scan has no hit.
            const double raw_r=raw.ranges[i];
            if (std::isfinite(raw_r) && raw_r>=scan.range_min && raw_r<scan.range_max) {
                const double bx=raw_r*std::cos(angle), by=raw_r*std::sin(angle);
                if ((bx<body.xmin || bx>body.xmax || by<body.ymin || by>body.ymax) &&
                    (!std::isfinite(r) || r<scan.range_min || raw_r<r)) r=raw_r;
            }
            if (!std::isfinite(r) || r<scan.range_min || r>=scan.range_max) continue;
            // A scan-bin edge can cut through a grazing wall several cm before
            // the true endpoint. Restore the bearing only for a unique match.
            if (bins[i].matches==1) {
                const auto& p=*bins[i].point;
                if (std::abs(std::hypot(p.x(),p.y())-r)<=1e-4) {
                    const auto q=grid_from_base*p;
                    ends.emplace_back(q.x(),q.y(),0.);
                    continue;
                }
            }
            const double a=yaw+angle;
            ends.emplace_back(x+r*std::cos(a),y+r*std::sin(a),0.);
        }
        // No valid rays means no fresh obstacle evidence for the Guard.
        if (ends.empty()) return false;
        // This grid shares the OctoMap lattice. Use its existing traversal
        // mask to deduplicate free cells, even after the window moves.
        if (!centerWindow(x,y)) return false;
        std::fill(traversed.begin(),traversed.end(),false);
        std::vector<octomap::OcTreeKey> clears;
        octomap::KeySet occupied, occluded;
        for (const auto& sample:filter.points()) {
            if (!filter.rejected()[sample.row]) continue;
            const auto& p=sample.base;
            if (p.z()<.05 || p.z()>.50 || body.contains(p)) continue;
            const auto q=grid_from_base*p;
            octomap::OcTreeKey k;
            if (tree.coordToKeyChecked(octomap::point3d(q.x(),q.y(),.025f),k)) occluded.insert(k);
        }
        scanEvidence(ends,tf2::Vector3(origin.x,origin.y,0.),x,y,c,sn,body,occluded,clears,occupied);
        std::vector<bool> frame_hit(width*width,false);
        // Only prior hits need an OctoMap miss. A hit on any beam wins.
        for (const auto& k : clears) {
            if (!occupied.count(k))
                hit[index(k)]=tree.isNodeOccupied(tree.updateNode(k,false));
        }
        for (const auto& k : occupied) {
            int i=index(k);
            if (i>=0) {
                traversed[i]=false;
                frame_hit[i]=true;
                hit[i]=true;
                // The Guard retains a new obstacle until repeated measured clears.
                tree.setNodeValue(k,tree.getClampingThresMaxLog());
            }
        }
        std::vector<size_t> extra_hits;
        indoor::addLidarSlice(filter,grid_from_base,
            grid_from_base.inverse()*grid_from_laser.getOrigin(),body,.50,max_range,
            grid,hit,traversed,extra_hits);
        for (const auto k : extra_hits) {
            frame_hit[k]=true;
            hit[k]=true;
            const auto x=grid.info.origin.position.x+(k%width+.5)*res;
            const auto y=grid.info.origin.position.y+(k/width+.5)*res;
            tree.setNodeValue(octomap::point3d(x,y,.025),tree.getClampingThresMaxLog());
        }
        grid.header.stamp=scan.header.stamp;
        if (!planning_belief.empty()) history.header=grid.header;
        const double half=res*(std::abs(c)+std::abs(sn))/2;
        for (int j=0;j<width;++j) for (int i=0;i<width;++i) {
            const double dx=grid.info.origin.position.x+(i+.5)*res-x;
            const double dy=grid.info.origin.position.y+(j+.5)*res-y;
            const double bx=c*dx+sn*dy, by=-sn*dx+c*dy;
            const bool inside=cellInsideBody(bx,by,half,body);
            int k=j*width+i;
            grid.data[k]=hit[k] ? 100 : ((traversed[k] || inside) ? 0 : -1);
            if (!planning_belief.empty()) {
                const size_t pos=history_offset+size_t(j)*history.info.width+i;
                history.data[pos]=indoor::planningCell(tree,planning_belief[pos],frame_hit[k],
                                                      traversed[k],inside && !hit[k]);
            }
        }
        // Only the private map-frame observation carries the neutral (50%)
        // observation. It invalidates visibility, not a positive obstacle or
        // the planning posterior. Both Nav2 inputs remain trinary.
        if (grid.header.frame_id=="map") {
            for (const auto& key : occluded) {
                const int i=index(key);
                if (i>=0 && grid.data[i]<0) grid.data[i]=50;
            }
        }
        return true;
    }
};

class ObservedMap {
    ros::NodeHandle node, priv{"~"};
    tf2_ros::Buffer tf;
    tf2_ros::TransformListener listener{tf};
    ObservationGrid map{"map",true,true}, odom{"odom",false,true};
    ros::Publisher out, map_out, odom_out;
    message_filters::Subscriber<sensor_msgs::LaserScan> scan, raw;
    message_filters::Subscriber<sensor_msgs::PointCloud2> cloud;
    message_filters::TimeSynchronizer<sensor_msgs::LaserScan,sensor_msgs::LaserScan,
                                      sensor_msgs::PointCloud2> triple{scan,raw,cloud,8};
    indoor::Bounds body;
    indoor::CandidateNearFilter filter;

    bool updateGrid(ObservationGrid& state,const sensor_msgs::LaserScan& scan,
                    const sensor_msgs::LaserScan& raw,ros::Duration wait) {
        const auto& frame=state.grid.header.frame_id;
        try {
            const auto base=tf.lookupTransform(frame,"base_link",scan.header.stamp,wait);
            const auto laser=tf.lookupTransform(frame,"laser_link",scan.header.stamp,ros::Duration(.02));
            return state.integrate(scan,raw,base,laser,body,filter);
        } catch (const tf2::TransformException& e) {
            ROS_WARN_THROTTLE(2,"scan-time transform into %s: %s",frame.c_str(),e.what());
            return false;
        }
    }

    void update(const sensor_msgs::LaserScan::ConstPtr& s,const sensor_msgs::LaserScan::ConstPtr& original,
                const sensor_msgs::PointCloud2::ConstPtr& points) {
        if (s->header.frame_id!=original->header.frame_id || s->ranges.size()!=original->ranges.size() ||
            s->angle_min!=original->angle_min || s->angle_increment!=original->angle_increment) return;
        if (s->header.frame_id!="base_link" || s->header.stamp.isZero() ||
            !std::isfinite(s->angle_min) || !std::isfinite(s->angle_increment) || s->angle_increment<=0) return;
        const double age=(ros::Time::now()-s->header.stamp).toSec();
        if (age<0 || age>.45) return;
        tf2::Transform base_from_cloud,base_from_laser;
        try {
            const auto mount=tf.lookupTransform("base_link",points->header.frame_id,s->header.stamp,ros::Duration(.02));
            tf2::fromMsg(mount.transform,base_from_cloud);
            const auto optical=tf.lookupTransform("base_link","laser_link",s->header.stamp,ros::Duration(.02));
            tf2::fromMsg(optical.transform,base_from_laser);
        } catch (const tf2::TransformException& e) {
            ROS_WARN_THROTTLE(2,"scan-time cloud mount: %s",e.what());
            return;
        }
        if (!filter.compute(*points,base_from_cloud,base_from_laser.getOrigin(),*s,*original)) {
            ROS_WARN_THROTTLE(2,"Near-field ROR requires synchronized XYZ and scan geometry");
            return;
        }
        ROS_INFO_ONCE("Research navigation ROR active: 0.50 m from laser_link, 0.03 m radius, 3 other neighbors");
        if (updateGrid(map,*s,*original,ros::Duration(.12))) {
            out.publish(map.grid);
            map_out.publish(map.history);
        }
        // The Guard receives its original map even when the odom transform is unavailable.
        if (updateGrid(odom,*s,*original,ros::Duration(0)))
            odom_out.publish(odom.grid);
    }

public:
    ObservedMap() {
        const auto ns=priv.param<std::string>("motion_ns","/ugv/motion");
        XmlRpc::XmlRpcValue corners;
        if (!node.getParam(ns+"/footprint",corners) || corners.size()!=4)
            throw std::runtime_error("four measured footprint corners required");
        body.xmin=body.ymin=std::numeric_limits<double>::infinity(); body.xmax=body.ymax=-body.xmin;
        for (int i=0;i<4;++i) {
            double x=corners[i][0], y=corners[i][1];
            body.xmin=std::min(body.xmin,x); body.xmax=std::max(body.xmax,x); body.ymin=std::min(body.ymin,y); body.ymax=std::max(body.ymax,y);
        }
        if (std::abs(body.xmin+.175)>1e-6 || std::abs(body.xmax-.105)>1e-6 ||
            std::abs(body.ymin+.180)>1e-6 || std::abs(body.ymax-.180)>1e-6)
            throw std::runtime_error("expected measured indoor footprint in configured namespace");
        out=node.advertise<nav_msgs::OccupancyGrid>("/ugv/research/observed",1,false);
        map_out=node.advertise<nav_msgs::OccupancyGrid>("/ugv/research/map",1,false);
        odom_out=node.advertise<nav_msgs::OccupancyGrid>("/ugv/research/observed_odom",1,false);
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

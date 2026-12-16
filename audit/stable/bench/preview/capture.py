"""Build observational copies for isolated simulation. No in-place edits."""
from pathlib import Path
import os, shlex, subprocess
cr=Path(os.environ['CR'])
plugins=cr/'src/slicer_navigation/plugins'

def make(source, name, library):
    f=Path(name+'.cpp')
    f.write_text(source)
    d=cr/'build/slicer_navigation/CMakeFiles'/('slicer_'+library+'.dir')
    flags=[s for line in (d/'flags.make').read_text().splitlines()
           if line.startswith('CXX_') for s in shlex.split(line.split(' = ')[1])]
    subprocess.run(['/usr/bin/c++',*flags,'-c',f,'-o',name+'.o'],check=True)
    args=shlex.split((d/'link.txt').read_text())
    idx=args.index('-o')
    args[idx+1:idx+3]=[name+'.so',name+'.o']
    subprocess.run(args,check=True)

if __name__=='__main__':
    g=(plugins/'global_planner_goal_stamp.cpp').read_text()
    # Use the lock already covering target conversion. One map before each
    # requested departure, capped to avoid filling disk on fast retries.
    assert g.count('if (!withinWindow(*costmap_')==1
    g='#include <fstream>\n#include <iomanip>\n'+g
    g=g.replace('if (!withinWindow(*costmap_',r'''static int seq=0;
        static double previous=-1.;
        const double now=ros::Time::now().toSec();
        if (seq<72 && now-previous>.75 && std::getenv("ST_RESULT")) {
          previous=now;
          const auto& src=*costmap_;
          std::ofstream f(std::string(std::getenv("ST_RESULT"))+"/cost"+std::to_string(seq++)+".raw",std::ios::binary);
          f<<std::setprecision(17)<<now<<" "<<src.getSizeInCellsX()<<" "<<src.getSizeInCellsY()<<" "
           <<src.getResolution()<<" "<<src.getOriginX()<<" "<<src.getOriginY()<<" "
           <<start.pose.position.x<<" "<<start.pose.position.y<<" "<<point.x<<" "<<point.y<<"\n";
          f.write((char*)src.getCharMap(),src.getSizeInCellsX()*src.getSizeInCellsY());
        }
        if (!withinWindow(*costmap_''')
    make(g,'cost','global_planner_goal_stamp')
    t=(plugins/'native_teb_planner.cpp').read_text()
    t=t.replace('    if (!valid && tracking_',r'''    int check = valid ? 0 : (tracking_ ? 2 : 1);
    if (!valid && tracking_''')
    t=t.replace('      // TEB needs a positive',r'''      check = valid ? 4 : 3;
      // TEB needs a positive''')
    t=t.replace('    if (valid) {\n      if (wheel_speed',r'''    if (std::getenv("ST_RESULT")) {
      static std::ofstream f(std::string(std::getenv("ST_RESULT"))+"/solver.csv");
      f << stamped.header.stamp.toNSec() << "," << check << "," << valid << ","
        << candidate.linear.x << "," << candidate.angular.z << ","
        << tracking_goal_.pose.position.x << "," << tracking_goal_.pose.position.y << std::endl;
    }
    if (valid) {
      if (wheel_speed''')
    assert 'solver.csv' in t
    make('#include <fstream>\n'+t,'solve','native_teb_planner')

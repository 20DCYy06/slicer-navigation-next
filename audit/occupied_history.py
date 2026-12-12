"""Offline bound only. How much would freshly vacated whole cells buy?"""
import math
from turn_replay import g,lim

class BodyHistory(g.LocalFreeSpaceMemory):
    def __init__(self,inset):
        super().__init__(lim.free_memory_s,lim.footprint)
        self.inset=inset
    def observe(self,grid,stamp_s,received_s,laser_xy,base_pose,alignment=None):
        super().observe(grid,stamp_s,received_s,laser_xy,base_pose,alignment)
        scan=self.scans[-1]
        x,y,a=base_pose
        c=math.cos(a);s=math.sin(a)
        res=grid['resolution']
        x0,y0,_=grid['origin']
        h=res*.5*(abs(c)+abs(s))+self.inset
        w=grid['width']
        for j in range(max(0,int((y-y0-.26)/res)), min(grid['height'],int((y-y0+.26)/res)+1)):
            dy=y0+(j+.5)*res-y
            for i in range(max(0,int((x-x0-.26)/res)),min(w,int((x-x0+.26)/res)+1)):
                dx=x0+(i+.5)*res-x
                if -.175+h<=dx*c+dy*s<=.105-h and abs(dy*c-dx*s)<=.18-h:
                    k=j*w+i
                    if grid['data'][k]==0 and scan.near(i,j):
                        scan.free.add(k)  # already completely occupied then, never updates this grid

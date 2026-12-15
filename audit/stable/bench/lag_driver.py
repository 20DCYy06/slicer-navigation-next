#!/usr/bin/env python3
"""Exercise the same mock feedback and stop observation under delayed motion."""
import os,sys,time
from pathlib import Path
import yaml,rospy
from coast import update
from driver_node import BaseDriver

class CoastDriver(BaseDriver):
    v=w=0.
    then=None
    previous=(0.,0.)
    one_tick=os.getenv('TEST_YAW_TICK')=='1'
    extra_tick=os.getenv('TEST_EXTRA_TICK')=='1'
    roll_down=os.getenv('TEST_ROLL_DOWN')=='1'
    queued=(0.,0.)
    def output(self,now,online):
        u=super().output(now,online)
        dt=min(.12,max(.0,now-self.then)) if self.then is not None else .05
        before=self.v
        self.v,self.w=update(self.v,self.w,*self.previous,dt)
        # Stress only. Never credit an extra burst of deceleration when
        # a small nonzero setpoint interrupts forward coasting.
        if self.roll_down and before>0 and self.previous[0]>=0:
            self.v=max(self.v,before-dt*(.24+.25*before))
        if self.one_tick:
            self.w=self.previous[1]
        self.previous,self.queued=(self.queued if self.extra_tick else u),u
        self.then=now
        return self.v,self.w

if __name__=='__main__':
    assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:12130'
    assert not Path('/dev/c30d').exists() and not Path('/dev/input').exists()
    rospy.init_node('slicer_base_driver')
    rospy.set_param('~mock',True)
    with open(sys.argv[1]) as f:cfg=yaml.safe_load(f)
    CoastDriver(cfg,rospy.get_param('/ugv/motion'),True).run()

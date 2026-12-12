// Uses the offline probe's Run and synthetic legacy scan projection.
int main() {
    const XYZ above{.84f,.052f,.480f}; // ray is in a different height slab at the old hit
    const XYZ high{.425f,.025f,.315f};
    const XYZ low{.84f,.052f,.115f};
    const XYZ adjacent{.90f,.040f,.115f};
    const XYZ ahead{.13f,.01f,.31f}; // outside vehicle, overhead arm mask in projected scan
    Run self,front,side_test;
    self.step("inside",dense(inner),96,96);
    front.step("arm_external",dense(ahead),102,100);
    side_test.step("near_side",dense(side),97,95);
    auto ageing=[](const char* name,XYZ old,const Cloud& later) {
        Run s;
        for(int i=0;i<2;++i) s.step(name,dense(old),108,100);
        for(int i=0;i<15;++i) s.step(name,later,108,100);
    };
    ageing("same_height",wall,{bg,low});
    ageing("same_slice_only",wall,{bg,beyond});
    ageing("no_view",wall,{bg});
    ageing("higher_beam",wall,{bg,above});
    ageing("lower_beam",high,{bg,low});
    ageing("sparse_and_adjacent",wall,{bg,wall,adjacent});
    ageing("sparse_alone",wall,{bg,wall});
    ageing("independent_clear",wall,{bg,adjacent});
    auto mixed=dense(wall);mixed.push_back(low);
    ageing("obstacle_priority",wall,mixed);
    Run s;
    s.step("conflict", {bg,wall,adjacent},108,100);
    s.step("shadow", {bg,wall,adjacent},109,100);
    s.step("later", {bg,adjacent},108,100);
}

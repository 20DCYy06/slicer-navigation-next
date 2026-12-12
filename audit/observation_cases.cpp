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
    const XYZ behind_high{.745f,.047f,.490f}; // crosses x=.425 near z=.315
    ageing("through_high",high,{bg,behind_high});
    auto both=dense(wall);
    const auto upper=dense(high);
    both.insert(both.end(),upper.begin()+1,upper.end());
    for(bool alternate:{false,true}) {
        Run s;
        const char *name=alternate ? "alternating_heights":"lower_only";
        for(int i=0;i<2;++i) s.step(name,both,108,100);
        for(int i=0;i<30;++i)
            s.step(name,{bg,alternate && i%2 ? behind_high : low},108,100);
    }
    ageing("sparse_and_adjacent",wall,{bg,wall,adjacent});
    ageing("sparse_alone",wall,{bg,wall});
    ageing("independent_clear",wall,{bg,adjacent});
    auto mixed=dense(wall);mixed.push_back(low);
    ageing("obstacle_priority",wall,mixed);
    Run s;
    s.step("conflict", {bg,wall,adjacent},108,100);
    s.step("shadow", {bg,wall,adjacent},109,100);
    s.step("later", {bg,adjacent},108,100);
    // Outside the near-field mark radius, only the actual part inside the optical
    // height layer is eligible. A missing, high, or occluded ray is not evidence.
    const XYZ far_floor{8.f,.20f,.02f};
    Run level,tilt,shadow,missing,endpoint;
    level.step("slice_valid",{bg,far_floor},120,100);
    tilt.step("slice_left_layer",{bg,{8.f,.20f,.9f}},120,100);
    shadow.step("slice_conflict",{bg,{.425f,.009f,.115f},far_floor},120,100);
    missing.step("slice_missing",{bg},120,100);
    endpoint.step("slice_clipped",{bg,far_floor},130,100);
    // The lower edge of a -1 to -0.5 degree scan bin enters the adjacent
    // row. The measured ray to y=-.049 m never crosses y=-.05 m.
    Run tangent,history,face;
    const XYZ distant{4.675f,-.049f,.115f};
    tangent.step("grazing_unseen",{bg,distant},182,98);
    face.step("grazing_face",{bg,distant},193,99);
    for(int i=0;i<2;++i) history.step("grazing_old",{bg,{4.125f,-.060f,.115f}},182,98);
    for(int i=0;i<15;++i) history.step("grazing_old",{bg,distant},182,98);
}

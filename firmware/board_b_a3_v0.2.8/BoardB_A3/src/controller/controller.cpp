#include "controller.hpp"
namespace a3 {
bool Controller::fail(){
    failed_=true;
    a.fail_closed();
    // Latch through the generated lifecycle transition, not an independent mode assignment.
    Guards r{}; r.H=true; r.boot_terminal=true; r.boot_ok=false;
    auto f=advance(Graph::A34_Lifecycle,life,r);
    if (!f.conflict && f.fired) {
        life=f.next;
        for(unsigned i=0;i<TRANSITION_COUNT;++i)
            if(f.fired & (Mask(1)<<i)) a.transition(static_cast<Transition>(i));
        if(f.entered & step_bit(Step::X3436)) a.enter(Step::X3436,r);
    }
    return false;
}
bool Controller::fire(Graph g, Mask& x, Guards const& r, Mask& entered){
    auto f=advance(g,x,r);
    if(f.conflict || !f.fired) return false;
    x=f.next; entered=f.entered;
    for(unsigned i=0;i<TRANSITION_COUNT;++i)
        if(f.fired & (Mask(1)<<i)) a.transition(static_cast<Transition>(i));
    return true;
}
bool Controller::child(Graph g){
    Mask x=initial(g), entered=x;
    Guards r{};
    for(unsigned micro=0;micro<16;++micro){
        for(unsigned i=0;i<STEP_COUNT;++i)
            if(entered & (Mask(1)<<i)) a.enter(static_cast<Step>(i),r);
        if(x==terminal(g)) return true; // final entry has returned
        if(!fire(g,x,r,entered)) return false;
    }
    return false;
}
bool Controller::lifecycle(bool boot){
    Guards r=a.lifecycle_guards(boot);
    auto f=advance(Graph::A34_Lifecycle,life,r);
    if(f.conflict) return false;
    life=f.next;
    for(unsigned i=0;i<TRANSITION_COUNT;++i)
        if(f.fired & (Mask(1)<<i)) a.transition(static_cast<Transition>(i));
    for(unsigned i=0;i<STEP_COUNT;++i)
        if(f.entered & (Mask(1)<<i)) a.enter(static_cast<Step>(i),r);
    return true; // hold is a valid result; no re-entry action
}
bool Controller::parent_entry(Step s, Guards& r){
    a.enter(s,r);
    switch(s){
        case Step::X300: return lifecycle(true);
        case Step::X302: return (r.meas_service_terminal=child(Graph::A31));
        case Step::X303: return (r.rx_service_terminal=child(Graph::A34_RX));
        case Step::X304: return (r.protect_terminal=child(Graph::A33));
        case Step::X305: return (r.mode_commit_terminal=lifecycle(false));
        case Step::X307: return (r.drive_service_terminal=child(Graph::A32));
        case Step::X308: return (r.tx_service_terminal=child(Graph::A34_TX));
        default: return true;
    }
}
bool Controller::tick(){
    if(failed_) {a.fail_closed(); return false;}
    Guards r{}; Mask entered=parent;
    for(unsigned micro=0;micro<16;++micro){
        // AND branches use the old round context; both service returns precede join.
        for(unsigned i=0;i<STEP_COUNT;++i)
            if(entered & (Mask(1)<<i))
                if(!parent_entry(static_cast<Step>(i),r)) return fail();
        if(!fire(Graph::A3,parent,r,entered)) return fail();
        if(parent==step_bit(Step::X301) && r.tx_service_terminal) return true;
    }
    return fail();
}
}

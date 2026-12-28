#pragma once
#include "generated_grafcet.hpp"
namespace a3 {
// Only event/step orchestration. No arithmetic, protocol bytes, GPIO or policy implementation.
class ActionPort {
public:
    virtual ~ActionPort() = default;
    virtual void enter(Step step, Guards& r) = 0;
    virtual Guards lifecycle_guards(bool boot) = 0;
    virtual void transition(Transition t) = 0; // observational only
    virtual void fail_closed() = 0;           // requests A324 safe disable
};
class Controller {
    ActionPort& a;
    Mask parent=initial(Graph::A3), life=initial(Graph::A34_Lifecycle);
    bool failed_=false;
    bool fire(Graph g, Mask& x, Guards const& r, Mask& entered);
    bool child(Graph g);
    bool lifecycle(bool boot);
    bool parent_entry(Step s, Guards& r);
    bool fail();
public:
    explicit Controller(ActionPort& actions):a(actions) {}
    bool tick();  // one bounded logical scan (not one fixed physical time delay)
    bool failed() const {return failed_;}
    Mask lifecycle_marking() const {return life;}
    Mask parent_marking() const {return parent;}
};
}

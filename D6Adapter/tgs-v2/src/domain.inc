// A prepared TGS group can share one immutable topology record across all
// participating joints. Compare once per previous group, without a digest
// collision or a copy of the whole world per joint.
#include <memory>
namespace btTwo {
unsigned tgsHistoryVersion();
struct TgsLayout {
    Peers members;
    std::vector<int> schedule;
    std::vector<btScalar> settings;
};
using LayoutRef=std::shared_ptr<const TgsLayout>;
struct TgsWindow {
    const btPhysXTgsDynamicsWorld* world;
    LayoutRef layout,previous;
    bool topology=false,policy=false;
    TgsWindow* parent;
    static TgsWindow*& top(){
        static thread_local TgsWindow* current=nullptr;
        return current;
    }
    TgsWindow(const btPhysXTgsDynamicsWorld* w,const LayoutRef& now)
        :world(w),layout(now),parent(top()){top()=this;}
    ~TgsWindow(){top()=parent;}
    TgsWindow(const TgsWindow&)=delete;
    TgsWindow& operator=(const TgsWindow&)=delete;
    void check(LayoutRef& old,bool& changed,bool& settingsChanged){
        if(!old || !layout){
            changed=bool(old)!=bool(layout);
        }else{
            if(previous!=old){
                previous=old;
                topology=previous->members!=layout->members;
                policy=!topology && (previous->schedule!=layout->schedule ||
                                     previous->settings!=layout->settings);
            }
            changed=topology;
            settingsChanged=policy;
        }
        old=layout;
    }
};
}

#include "tinyml_tree.h"
#include "test_vectors.h"
#include <cstdio>
int main(){
    unsigned match=0, tn=0, fp=0, fn=0, tp=0;
    for(const auto &v : kVectors){
        int p=tinyml_predict(v.x);
        match+=(p==v.expected);
        if(v.truth==0) p==0?++tn:++fp; else p==1?++tp:++fn;
    }
    constexpr unsigned n=sizeof(kVectors)/sizeof(kVectors[0]);
    std::printf("Host SELFTEST fixture: match=%u,total=%u,tn=%u,fp=%u,fn=%u,tp=%u,verdict=%s\n",match,n,tn,fp,fn,tp,match==n?"PASS":"FAIL");
    return match==n?0:1;
}

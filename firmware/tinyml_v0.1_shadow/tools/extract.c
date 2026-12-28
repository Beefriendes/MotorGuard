#include "r4_pipeline.h"
#include <stdio.h>
#include <math.h>
static SensorFrame frame;
static R4FeatureWorkspace ws;
static R4Input in;
int main(void) {
    double fs,rpm,current;
    while(scanf("%lf %lf %lf",&fs,&rpm,&current)==3) {
        frame.n_samples=512; frame.fs_hz=(float)fs; frame.quality_flags=3; frame.t_start_us=1; frame.t_end_us=512000;
        for(int i=0;i<512;i++) for(int a=0;a<3;a++){
            double v; if(scanf("%lf",&v)!=1)return 2;
            long raw=lround(v*16384.0/9.80665);
            if(raw<-32768 || raw>32767)return 3;
            frame.acc_mps2[i][a]=(float)raw/16384.0f*9.80665f;
        }
        int s=r4_extract_features(&frame,rpm,current,&ws,&in);
        printf("%d,%u",s,in.feature_present_mask);
        for(int i=0;i<19;i++) printf(",%.17g",in.features[i]);
        puts("");
    }
    return ferror(stdin)?4:0;
}

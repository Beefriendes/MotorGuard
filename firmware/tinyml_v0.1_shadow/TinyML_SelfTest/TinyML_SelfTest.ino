// Standalone USB-only model test. No MG/1, no sensor, no motor pins.
#include <Arduino.h>
#include "tinyml_tree.h"
#include "test_vectors.h"
void setup() {
    Serial.begin(115200);
    delay(1500);
    unsigned match=0, tn=0, fp=0, fn=0, tp=0;
    const unsigned n=sizeof(kVectors)/sizeof(kVectors[0]);
    Serial.println("TINYML v0.1 STANDALONE SELFTEST,NO MOTOR,NO MG1");
    for(unsigned i=0;i<n;++i) {
        int p=tinyml_predict(kVectors[i].x);
        match+=(p==kVectors[i].expected);
        if(kVectors[i].truth==0) { if(p==0) ++tn; else ++fp; }
        else { if(p==1) ++tp; else ++fn; }
    }
    volatile unsigned sink=0;
    const unsigned reps=100;
    uint32_t start=micros();
    for(unsigned r=0;r<reps;++r) for(unsigned i=0;i<n;++i)
        sink+=tinyml_predict(kVectors[i].x);
    uint32_t elapsed=micros()-start;
    Serial.printf("SELFTEST,match=%u,total=%u,tn=%u,fp=%u,fn=%u,tp=%u,elapsed_us=%lu,inferences=%u,sink=%u,verdict=%s\n",
        match,n,tn,fp,fn,tp,(unsigned long)elapsed,reps*n,(unsigned)sink,match==n?"PASS":"FAIL");
}
void loop() { delay(1000); }

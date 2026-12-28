# Board B — A3 v0.2.8 Profile 7

這個資料夾需要 A3 放入實際燒錄的原始碼（`MotorGuard_A3_H6b_v0.2.8-CANDIDATE.zip` 解壓後的 `firmware/BoardB_A3/`）。

實機燒錄時的設定（`build_profile.hpp`）：
```
#define MG_HAL_PROFILE MG_PROFILE_REAL_PI_H6B
#define MG_REAL_H6B_RELEASE 1
#define MG_REAL_PI_RELEASE 0
#define MG_REAL_TRANSITION_GRACE 0
#define MG_REAL_ENCODER_SIGN 1
```
開機應顯示 `A3 v0.2.8 REAL_PI_H6B,STRICT=1,TRIAL_MS=24000,REQUAL_MS=4000,ONE_SHOT=1` 與 `A3_BUILD,v0.2.8,profile=7,real_pi=1,h6b=1`。

放入 repo 的版本建議維持預設 LOCKED，不要提交已解鎖致動的設定。

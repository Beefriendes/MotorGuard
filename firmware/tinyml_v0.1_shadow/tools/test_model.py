import pathlib, ctypes as C, subprocess, pandas as pd, numpy as np
P=pathlib.Path(__file__).resolve().parents[1]
S=P/'BoardA_A2_R48_TinyML/src'
LIB=P/'results/tinyml.so'
subprocess.run(['gcc','-std=c11','-O2','-shared','-fPIC','-I'+str(S),*[str(S/f) for f in ('tinyml_tree.c','tinyml_shadow.c','r4_model.c','r4_profiles_data.c')],'-lm','-o',str(LIB)],check=True)
l=C.CDLL(str(LIB)); arr=C.c_double*19
l.tinyml_predict.argtypes=[C.POINTER(C.c_double)]; l.tinyml_predict.restype=C.c_int
d=pd.read_csv(P/'data/features.csv'); p=pd.read_csv(P/'results/predictions.csv')
f=[f'{v}_{a}' for v in ('rms','peak','cf','kurt','f1_high','f2_1x') for a in 'xyz']+['current_mean_ma']
assert (d[['run','window']]==p[['run','window']]).all().all()
pred=[l.tinyml_predict(arr(*v)) for v in d[f].to_numpy()]
assert np.array_equal(pred,p.prediction)
print('C vs sklearn parity:',len(pred),'/',len(pred),'PASS')
class Input(C.Structure):
    _fields_=[('key_valid',C.c_bool),('key_boot',C.c_uint32),('key_run',C.c_uint32),('window_id',C.c_uint32),('motor_state',C.c_int32),
              ('quality_flags',C.c_uint32),('n_samples',C.c_uint32),('n_valid_telemetry',C.c_uint32),
              ('fs_hz',C.c_double),('max_gap_ms',C.c_double),('rpm_mean',C.c_double),('rpm_min_present',C.c_bool),('rpm_max_present',C.c_bool),('rpm_min',C.c_double),('rpm_max',C.c_double),('feature_present_mask',C.c_uint32),('features',arr)]
l.tinyml_shadow_eval.argtypes=[C.POINTER(Input)]; l.tinyml_shadow_eval.restype=C.c_int
def inp():
    x=Input(); x.key_valid=True; x.motor_state=2; x.quality_flags=3; x.n_samples=512; x.n_valid_telemetry=10; x.fs_hz=1000; x.max_gap_ms=50
    x.rpm_mean=436.57; x.rpm_min_present=x.rpm_max_present=True;x.rpm_min=435;x.rpm_max=438; x.feature_present_mask=(1<<19)-1; x.features=arr(*d[f].iloc[0])
    return x
assert l.tinyml_shadow_eval(C.byref(inp()))==pred[0]
cases=[('bad_quality','quality_flags',1,2),('short_window','n_samples',511,2),('gap','max_gap_ms',151,2),('telemetry','n_valid_telemetry',7,2),('fs','fs_hz',1078,2),('idle','motor_state',0,3),('fault','motor_state',5,3),('H6_normal_279','rpm_mean',279.66,4),('H6_derate_203','rpm_mean',203.58,4),('unstable','rpm_min',400,4),('missing_range','rpm_min_present',False,4),('missing_features','feature_present_mask',0,5)]
for name,attr,value,expected in cases:
    x=inp(); setattr(x,attr,value); got=l.tinyml_shadow_eval(C.byref(x)); assert got==expected,(name,got,expected); print(name,'PASS',got)
x=inp(); x.features[0]=float('nan'); assert l.tinyml_shadow_eval(C.byref(x))==5; print('nan_feature PASS')
print('Shadow eligibility:',len(cases)+2,'/',len(cases)+2,'PASS')

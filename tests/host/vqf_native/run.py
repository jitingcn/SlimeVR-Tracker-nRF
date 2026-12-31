#!/usr/bin/env python3
"""Exercise native VQF lifecycle and VQF/EqF FIFO batch equivalence."""
import importlib.util
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

ROOT = Path(os.environ.get('SOURCE_ROOT', Path(__file__).resolve().parents[3]))


helper = ROOT / 'tests/host/harness/python/c_extract.py'
spec = importlib.util.spec_from_file_location('vqf_host_c_extract', helper)
extract = importlib.util.module_from_spec(spec)
spec.loader.exec_module(extract)


def fusion_wrapper(name):
    source = (ROOT / f'src/sensor/fusion/{name}/{name}.c').read_text()
    if name == 'vqf':
        debug = extract.extract_block(source, r'^void vqf_get_debug_info\([^;{}]*\)\s*\{')
        source = source.replace(debug, '', 1)
    source = re.sub(r'^#include[^\n]*\n', '', source, flags=re.M)
    interface = extract.SourceBundle([ROOT / 'src/sensor/sensor.h'])
    fusion_type = extract.extract_typedef_from_files(interface, 'sensor_fusion_t')
    preamble = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define IS_ENABLED(x) (x)
#define ARG_UNUSED(x) ((void)(x))
#define ALWAYS_INLINE inline
#define BUILD_ASSERT(c,m) _Static_assert(c,m)
#define printk(...) ((void)0)
#define CONST_EARTH_GRAVITY 9.80665f
struct retained_data { unsigned char fusion_data[904]; };
''' + fusion_type + '\n'
    if name == 'eqf':
        return preamble + '#include "util.h"\n' + source
    return preamble + r'''
#include "vqf.h"
static bool host_mag_available, host_mag_enabled;
bool sensor_get_mag_available(void) { return host_mag_available; }
bool sensor_get_mag_enabled(void) { return host_mag_enabled; }
void vqf_get_quat(float *q);
''' + source


def translation_unit():
    return fusion_wrapper('vqf') + r'''
_Static_assert(VQF_MEM_SIZE <= 904, "Persisted VQF payload exceeds retained capacity");
_Static_assert(sizeof(((struct retained_data *)0)->fusion_data) == 904,
               "Retained VQF storage capacity changed");
static void retained_motion_filter_pair(void) {
#ifdef VQF_BOUNDED_OSCILLATION_REST
    const float dt=.01f,acc[3]={.1f,0,9.8f};
    unsigned char saved[VQF_MEM_SIZE];
    for(int n=326;n<=327;n++) {
        vqf_init(dt,dt,dt);
        for(int i=0;i<n;i++) {
            if(i==n-2) setMotionBiasEstEnabled(&params,&state,false);
            updateAcc(&params,&state,&coeffs,acc);
        }
        assert(state.earth.count==(n==326 ? 326:-1) && state.motion.count==2);
        vqf_state_t expected=state;
        vqf_save(saved);
        vqf_init(dt,dt,dt);
        vqf_load(saved,dt,dt,dt);
        assert(!memcmp(&expected,&state,sizeof(state)));
    }
#else
    enum { cases=4 };
    const int samples[cases]={0,1,2,500}; /* cold, two averaging counts, running */
    const float dt=.01f,acc[3]={0,0,9.8f};
    unsigned char saved[cases][VQF_MEM_SIZE],mixed[VQF_MEM_SIZE];
    const size_t bias_lp_offset=sizeof(vqf_saved_header_t)+offsetof(vqf_state_t,motionBiasEstBiasLpState);
    const size_t bias_lp_size=sizeof(state.motionBiasEstBiasLpState);
    for(int i=0;i<cases;i++) {
        vqf_init(dt,dt,dt);
        for(int n=0;n<samples[i];n++) updateAcc(&params,&state,&coeffs,acc);
        const vqf_double_t *r=state.motionBiasEstRLpState,*b=state.motionBiasEstBiasLpState;
        if(i==0) {
            assert(vqf_double_nan(r[1]) && vqf_double_nan(b[1]));
        } else if(i<cases-1) {
            assert(vqf_double_nan(r[0]) && vqf_double_nan(b[0]));
            assert(r[1]==samples[i] && b[1]==samples[i]);
        } else {
            assert(vqf_double_finite(r[0]) && vqf_double_finite(b[0]));
            assert(r[1]!=b[1]); /* running delays are allowed to differ */
        }
        state.bias[0]=.01f; /* distinguish a successful restore from cold init */
        vqf_save(saved[i]);
    }
    for(int i=0;i<cases;i++) for(int j=0;j<cases;j++) {
        memcpy(mixed,saved[i],sizeof(mixed));
        memcpy(mixed+bias_lp_offset,saved[j]+bias_lp_offset,bias_lp_size);
        vqf_load(mixed,dt,dt,dt);
        assert(state.bias[0]==(i==j ? .01f:0.0f));
    }
#endif
}

static void scalar_filter_native(void) {
    /* Compare both rest filters with the native scalar Butterworth. */
    for(int pass=0;pass<2;pass++) {
        const float dt=pass ? .0025f:.01f,tau=pass ? 2.602f:.037f;
        vqf_params_t p;vqf_state_t s;vqf_coeffs_t c;
        init_params(&p);p.restFilterTau=tau;
        const float at=2*dt;
        initVqf(&p,&s,&c,dt,at,dt);
        struct {
            vqf_double_t before,filter_state[3],after;
        } guarded={.before=123,.after=456};
        vqf_double_t b[3],a[2],ab[3],aa[2],as[3];
        initScalarFilter(tau,dt,b,a,guarded.filter_state);
        initScalarFilter(tau,at,ab,aa,as);
        double sum=0;
        const int samples=pass ? 3200:100;
        for(int i=0;i<samples;i++) {
            float input=(i%7)*.125f+(i>=samples/2 ? .125f:0),g[3]={input,0,0};
            float output=updateScalarFilter(input,tau,dt,b,a,guarded.filter_state);
            updateGyr(&p,&s,&c,g);
            float acc[3]={0,0,9.5f+input};
            float z=updateScalarFilter(acc[2],tau,at,ab,aa,as);
            updateAcc(&p,&s,&c,acc);
#ifdef VQF_BOUNDED_OSCILLATION_REST
            assert(fabsf(output-s.restLastGyrLp[0])<2e-7f);
            assert(fabsf(z-s.restLastAccLp[2])<4e-6f);
            assert(s.restGyrLpState.count==((i+1)*(double)dt<tau ? i+1:-1));
            assert(s.restAccLpState.count==((i+1)*(double)at<tau ? i+1:-1));
#else
            assert(output==s.restLastGyrLp[0]);
            assert(z==s.restLastAccLp[2]);
#endif
            sum+=input;
            if((i+1)*dt<tau) assert(output==(float)(sum/(i+1)));
            assert(guarded.before==123 && guarded.after==456);
        }
        if(pass) {
            setRestBiasEstEnabled(&p,&s,false);
            setRestBiasEstEnabled(&p,&s,true);
        } else {
            resetState(&p,&s,&c);
        }
        assert(s.restLastGyrLp[0]==0 && s.restLastAccLp[2]==0);
        updateGyr(&p,&s,&c,(float[3]){.25f,0,0});
        updateAcc(&p,&s,&c,(float[3]){0,0,9});
        assert(s.restLastGyrLp[0]==.25f && s.restLastAccLp[2]==9);
        initScalarFilter(tau,dt,b,a,guarded.filter_state);
        assert(updateScalarFilter(7,tau,dt,b,a,guarded.filter_state)==7);
        assert(updateScalarFilter(9,tau,dt,b,a,guarded.filter_state)==8);
        assert(guarded.before==123 && guarded.after==456);
    }
}
#ifndef VQF_BOUNDED_OSCILLATION_REST
static void check_constant_history(const vqf_real_t *values,int n,
                                   const vqf_coeffs_t *c,const vqf_double_t *history) {
    for(int j=0;j<n;j++) {
        /* A constant unity-DC input must retain both delay elements, not
         * merely avoid a discontinuity in the first output sample. */
        assert(fabs(history[2*j]-values[j]*(1-c->accLpB[0]))<1e-11);
        assert(fabs(history[2*j+1]-values[j]*(c->accLpB[2]-c->accLpA[1]))<1e-11);
        vqf_double_t scalar[3]={history[2*j],history[2*j+1],0};
        for(int k=0;k<200;k++)
            assert(fabs(updateScalarFilter(values[j],1,c->accTs,c->accLpB,c->accLpA,scalar)-values[j])<2e-6);
    }
}
static void seed_constant_history(const vqf_real_t *values,int n,
                                  const vqf_coeffs_t *c,vqf_double_t *history) {
    for(int j=0;j<n;j++) {
        history[2*j]=values[j]*(1-c->accLpB[0]);
        history[2*j+1]=values[j]*(c->accLpB[2]-c->accLpA[1]);
    }
}
#endif
static void coefficient_change_constant(void) {
    const float taus[]={.5f,1,2,3.264f,4,8};
    for(int rate=0;rate<2;rate++) for(int old=0;old<6;old++) for(int next=0;next<6;next++) {
        if(old==next) continue;
        const float dt=rate ? .0025f:.01f;
        vqf_params_t p;vqf_state_t s;vqf_coeffs_t c;
        init_params(&p);p.tauAcc=taus[old];initVqf(&p,&s,&c,dt,dt,dt);
#ifdef VQF_BOUNDED_OSCILLATION_REST
        const float acc[3]={0,0,9.80665f};
        const float motion[11]={1,0,0,0,1,0,0,0,1,.003f,-.002f};
        s.earth.count=s.motion.count=-1;
        for(int j=0;j<3;j++) s.earth.axis[j].level=s.lastAccLp[j]=acc[j];
        for(int j=0;j<11;j++) s.motion.axis[j].level=s.motion.last[j]=motion[j];
        setTauAcc(&p,&s,&c,taus[next]);
        for(int k=0;k<200;k++) {
            s.bias[0]=motion[9];s.bias[1]=motion[10];
            updateAcc(&p,&s,&c,acc);
            assert(!memcmp(s.lastAccLp,acc,sizeof(acc)));
            assert(!memcmp(s.motion.last,motion,sizeof(motion)));
        }
        for(int j=0;j<3;j++) assert(s.earth.axis[j].velocity==0);
        for(int j=0;j<11;j++) assert(s.motion.axis[j].velocity==0);
#else
        const float acc[3]={.25f,-.75f,9.80665f};
        const float R[9]={.8f,-.6f,.1f,.6f,.8f,-.2f,.2f,-.1f,1};
        const float bias[2]={.003f,-.002f};
        memcpy(s.lastAccLp,acc,sizeof(acc));
        memcpy(s.motionBiasEstLastR,R,sizeof(R));
        memcpy(s.motionBiasEstLastBiasLp,bias,sizeof(bias));
        seed_constant_history(acc,3,&c,s.accLpState);
        seed_constant_history(R,9,&c,s.motionBiasEstRLpState);
        seed_constant_history(bias,2,&c,s.motionBiasEstBiasLpState);
        setTauAcc(&p,&s,&c,taus[next]);
        check_constant_history(acc,3,&c,s.accLpState);
        check_constant_history(R,9,&c,s.motionBiasEstRLpState);
        check_constant_history(bias,2,&c,s.motionBiasEstBiasLpState);
#endif
    }
}
static void rotation_for_state(vqf_state_t *s,float R[9]) {
    float q[4];getQuat6D(s,q);
    R[0]=1-2*(q[2]*q[2])-2*(q[3]*q[3]);
    R[1]=2*(q[2]*q[1]-q[0]*q[3]);
    R[2]=2*(q[0]*q[2]+q[3]*q[1]);
    R[3]=2*(q[0]*q[3]+q[2]*q[1]);
    R[4]=1-2*(q[1]*q[1])-2*(q[3]*q[3]);
    R[5]=2*(q[2]*q[3]-q[1]*q[0]);
    R[6]=2*(q[3]*q[1]-q[0]*q[2]);
    R[7]=2*(q[0]*q[1]+q[2]*q[3]);
    R[8]=1-2*(q[1]*q[1])-2*(q[2]*q[2]);
}
static void assert_motion_cache_cold(const vqf_state_t *s) {
#ifdef VQF_BOUNDED_OSCILLATION_REST
    const vqf_motion_lp_t cold={0};
    assert(!memcmp(&s->motion,&cold,sizeof(cold)));
#else
    assert(isnan(s->motionBiasEstRLpState[0]) && isnan(s->motionBiasEstBiasLpState[0]));
    for(int j=0;j<9;j++) assert(s->motionBiasEstLastR[j]==0);
    for(int j=0;j<2;j++) assert(s->motionBiasEstLastBiasLp[j]==0);
#endif
}
static void motion_output_cache(void) {
    vqf_params_t p;vqf_state_t s;vqf_coeffs_t c;
    init_params(&p);p.tauAcc=.5f;p.restMinT=0;p.restThAcc=1000;
    initVqf(&p,&s,&c,.01f,.01f,.01f);
    vqf_double_t b[3],a[2],oracle[14][3];
    float expected[14]={0};
    for(int j=0;j<14;j++) initScalarFilter(p.tauAcc,c.accTs,b,a,oracle[j]);
    float acc[3]={.04f,-.02f,9.8f};
    s.bias[0]=.003f;s.bias[1]=-.002f;s.bias[2]=.001f;
    for(int i=0;i<300;i++) {
        const float tau=i==13 ? .375f:i==120 ? 1.f:i==209 ? 0.f:i==210 ? .25f:
                        i==255 ? .001f:i==260 ? .5f:p.tauAcc;
        if(tau!=p.tauAcc) {
            vqf_double_t nb[3],na[2],unused[3];
            initScalarFilter(tau,c.accTs,nb,na,unused);
            for(int j=0;j<14;j++) if(!isnan(oracle[j][0])) {
                oracle[j][0]+=(b[0]-nb[0])*expected[j];
                oracle[j][1]+=(b[0]+b[1]-nb[0]-nb[1]-a[0]+na[0])*expected[j];
            }
            memcpy(b,nb,sizeof(b));memcpy(a,na,sizeof(a));
            setTauAcc(&p,&s,&c,tau);
        }
        /* Force a rotating attitude and a genuine RBE every sample. The
         * Kalman branch replaces its local R with identity, not the LP R. */
        float yaw=.3f+i*.002f;
        s.gyrQuat[0]=cosf(yaw/2);s.gyrQuat[1]=s.gyrQuat[2]=0;s.gyrQuat[3]=sinf(yaw/2);
        float previous_bias[3],R[14];
        memcpy(previous_bias,s.bias,sizeof(previous_bias));
        acc[2]=9.8f+.1f*sinf(.05f*i);
        const float z=s.gyrQuat[3],w=s.gyrQuat[0];
        R[11]=(1-2*z*z)*acc[0]-2*acc[1]*(w*z);
        R[12]=2*acc[0]*(w*z)+(1-2*z*z)*acc[1];
        R[13]=acc[2];
        updateAcc(&p,&s,&c,acc);
        assert(s.restDetected);
        rotation_for_state(&s,R);
        R[9]=R[0]*previous_bias[0]+R[1]*previous_bias[1]+R[2]*previous_bias[2];
        R[10]=R[3]*previous_bias[0]+R[4]*previous_bias[1]+R[5]*previous_bias[2];
        for(int j=0;j<14;j++) {
            expected[j]=updateScalarFilter(R[j],p.tauAcc,c.accTs,b,a,oracle[j]);
#ifdef VQF_BOUNDED_OSCILLATION_REST
            const float actual=j<11 ? s.motion.last[j]:s.lastAccLp[j-11];
            assert(fabsf(actual-expected[j])<(j==9 || j==10 ? 5e-7f:2e-5f));
#else
            const float actual=j<9 ? s.motionBiasEstLastR[j]:
                               j<11 ? s.motionBiasEstLastBiasLp[j-9]:s.lastAccLp[j-11];
            assert(actual==expected[j]);
#endif
        }
#ifdef VQF_BOUNDED_OSCILLATION_REST
        const int count=(i+1)*(double)c.accTs<.375f ? i+1:-1;
        assert(s.earth.count==count && s.motion.count==count);
#endif
    }
    assert(fabs(expected[1])>.1f);
    /* A second filter cannot overwrite the first instance's cached outputs. */
    vqf_state_t held=s,other;vqf_params_t other_p=p;vqf_coeffs_t other_c=c;
    initVqf(&other_p,&other,&other_c,.01f,.01f,.01f);
    updateAcc(&other_p,&other,&other_c,acc);
    assert(!memcmp(&held,&s,sizeof(s)));
    resetState(&p,&s,&c);assert_motion_cache_cold(&s);
    setTauAcc(&p,&s,&c,1);assert_motion_cache_cold(&s); /* before any ACC */
    updateAcc(&p,&s,&c,acc);
    held=s;setTauAcc(&p,&s,&c,2); /* averaging markers/sums remain untouched */
    assert(!memcmp(&held,&s,sizeof(s)));
    setMotionBiasEstEnabled(&p,&s,false);assert_motion_cache_cold(&s);
    updateAcc(&p,&s,&c,acc); /* rest-only runtime still advances both LPs */
#ifdef VQF_BOUNDED_OSCILLATION_REST
    assert(s.earth.count==2 && s.motion.count==1);
#endif
    held=s;setMotionBiasEstEnabled(&p,&s,false);
    assert(!memcmp(&held,&s,sizeof(s))); /* idempotent setter does not reset */
    setMotionBiasEstEnabled(&p,&s,true);assert_motion_cache_cold(&s);
    setTauAcc(&p,&s,&c,.5f);assert_motion_cache_cold(&s);
#ifdef VQF_BOUNDED_OSCILLATION_REST
    assert(s.earth.count==2);
    setRestBiasEstEnabled(&p,&s,false);
    setMotionBiasEstEnabled(&p,&s,false);
    updateAcc(&p,&s,&c,acc);
    assert(s.earth.count==3);assert_motion_cache_cold(&s);
#endif
}
static void retained_motion_cache(void) {
    struct {unsigned char before[16],data[VQF_MEM_SIZE],after[16];} saved;
    float acc[3]={.03f,-.04f,9.8f},gyro[3]={.01f,-.02f,.03f};
    for(int samples=0;samples<=500;samples=samples ? 500:1) {
        vqf_init(.01f,.01f,.01f);
        for(int i=0;i<samples;i++) {
            updateGyr(&params,&state,&coeffs,gyro);
            updateAcc(&params,&state,&coeffs,acc);
        }
        vqf_state_t expected=state;vqf_coeffs_t expected_c=coeffs;
        memset(&saved,0xA5,sizeof(saved));vqf_save(saved.data);
        for(int j=0;j<16;j++) assert(saved.before[j]==0xA5 && saved.after[j]==0xA5);
        vqf_saved_header_t header;memcpy(&header,saved.data,sizeof(header));
        assert(header.magic==VQF_SAVED_MAGIC && header.version==9
               && header.size==VQF_MEM_SIZE
               && header.oscillation_dwell_s==VQF_SAVED_OSCILLATION_DWELL_S);
        /* Simulate a new process, not merely another init in the old one. */
        memset(&state,0,sizeof(state));memset(&coeffs,0,sizeof(coeffs));memset(&params,0,sizeof(params));
        vqf_load(saved.data,.01f,.01f,.01f);
        assert(params.tauAcc==3.264f && !memcmp(&expected,&state,sizeof(state)));
        assert(!memcmp(&expected_c,&coeffs,sizeof(coeffs)));
        if(samples==500) break;
    }
    /* All envelope fields gate payload interpretation. Legacy identity-
     * quaternion raw blocks must be rejected without reading a new payload. */
    for(int field=0;field<4;field++) {
        vqf_saved_header_t header;memcpy(&header,saved.data,sizeof(header));
        if(field==0) header.magic^=1;
        if(field==1) header.version=8;
        if(field==2) header.size--;
        if(field==3) header.oscillation_dwell_s^=1;
        unsigned char invalid[VQF_MEM_SIZE];memcpy(invalid,saved.data,sizeof(invalid));
        memcpy(invalid,&header,sizeof(header));vqf_load(invalid,.01f,.01f,.01f);
        assert_motion_cache_cold(&state);assert(state.bias[0]==0 && params.tauAcc==3.264f);
    }
    unsigned char legacy[784]={0};float identity=1;
    memcpy(legacy,&identity,sizeof(identity));vqf_load(legacy,.01f,.01f,.01f);
    assert_motion_cache_cold(&state);assert(state.bias[0]==0);
    /* Last outputs are finite state, unlike legitimate LP NaN markers. */
    vqf_state_t poisoned;memcpy(&poisoned,saved.data+sizeof(vqf_saved_header_t),sizeof(poisoned));
#ifdef VQF_BOUNDED_OSCILLATION_REST
    poisoned.motion.last[2]=NAN;
#else
    poisoned.motionBiasEstLastR[2]=NAN;
#endif
    memcpy(saved.data+sizeof(vqf_saved_header_t),&poisoned,sizeof(poisoned));vqf_load(saved.data,.01f,.01f,.01f);
    assert_motion_cache_cold(&state);
}
#ifdef VQF_BOUNDED_OSCILLATION_REST
static void retained_invalid_controls(void) {
    unsigned char saved[VQF_MEM_SIZE], bad[VQF_MEM_SIZE];
    float g[3]={0,0,.1f}, a[3]={0,0,1};
    vqf_init(.01f,.01f,.02f);
    for(int i=0;i<500;i++) { vqf_update_gyro(g,.01f);vqf_update_accel(a,.01f); }
    vqf_save(saved);
    for(int kind=0;kind<41;kind++) {
        memcpy(bad,saved,sizeof(bad));
        unsigned char *payload=bad+sizeof(vqf_saved_header_t);
        vqf_state_t poisoned;memcpy(&poisoned,payload,sizeof(poisoned));
        switch(kind) {
        case 0: poisoned.riskAge=NAN;break;
        case 1: poisoned.riskAge=-1;break;
        case 2: poisoned.profileAge=INFINITY;break;
        case 3: poisoned.profileSinceFlip=-1;break;
        case 4: poisoned.profileFlips[0]=5;break;
        case 5: poisoned.profileSign[0]=2;break;
        case 6: poisoned.profileGyrState.level[0]=INFINITY;break;
        case 7: poisoned.profileAccState.velocity[1]=NAN;break;
        case 8: poisoned.profileGyrState.carry[2]=NAN;break;
        case 9: poisoned.profileAccState.velocityCarry[0]=INFINITY;break;
        case 10: poisoned.profileGyrState.count=-2;break;
        case 11: poisoned.profileAccState.count=1201;break;
        case 12: poisoned.turn.anchor=INFINITY;break;
        case 13: poisoned.turn.offset[2]=NAN;break;
        case 14: poisoned.turn.hold=-1;break;
        case 15: poisoned.turn.trendAge=NAN;break;
        case 21: poisoned.restGyrLpState.count=-2;break;
        case 22: poisoned.restAccLpState.count=261;break;
        case 23: poisoned.restGyrLpState.level[0]=INFINITY;break;
        case 24: poisoned.restAccLpState.velocity[1]=NAN;break;
        case 25: poisoned.restGyrLpState.carry[2]=NAN;break;
        case 26: poisoned.restAccLpState.velocityCarry[0]=INFINITY;break;
        case 27: poisoned.earth.count=-2;break;
        case 28: poisoned.earth.count=327;break;
        case 29: poisoned.motion.count=-2;break;
        case 30: poisoned.motion.count=327;break;
        case 31: poisoned.earth.axis[2].level=NAN;break;
        case 32: poisoned.earth.axis[0].carry=INFINITY;break;
        case 33: poisoned.earth.axis[1].velocity=NAN;break;
        case 34: poisoned.earth.axis[2].velocityCarry=INFINITY;break;
        case 35: poisoned.motion.axis[8].level=NAN;break;
        case 36: poisoned.motion.axis[9].carry=INFINITY;break;
        case 37: poisoned.motion.axis[10].velocity=NAN;break;
        case 38: poisoned.motion.axis[10].velocityCarry=INFINITY;break;
        case 39: poisoned.motion.last[10]=NAN;break;
        case 40: poisoned.lastAccLp[2]=INFINITY;break;
        }
        memcpy(payload,&poisoned,sizeof(poisoned));
        if(kind==16) payload[offsetof(vqf_state_t,riskActive)]=2;
        if(kind==17) payload[offsetof(vqf_state_t,profileActive)]=255;
        if(kind==18) payload[offsetof(vqf_state_t,turn.ready)]=2;
        if(kind==19) payload[offsetof(vqf_state_t,turn.armed)]=255;
        if(kind==20) { float nan=NAN;memcpy(payload+sizeof(state)+sizeof(float),&nan,sizeof(nan)); }
        vqf_load(bad,.01f,.01f,.02f);
        assert_motion_cache_cold(&state);
        assert(state.riskAge==0 && !state.riskActive && state.profileAge==0 && !state.profileActive);
        assert(state.restGyrLpState.count==0 && state.restAccLpState.count==0);
        assert(coeffs.gyrTs==.01f && coeffs.accTs==.01f && coeffs.magTs==.02f);
    }
}
#endif

static void resume_and_compare(void) {
    unsigned char saved[VQF_MEM_SIZE];
    vqf_state_t expected=state;
    vqf_params_t expected_p=params;
    vqf_coeffs_t expected_c=coeffs;
    vqf_save(saved);
    memset(&state,0,sizeof(state));memset(&params,0,sizeof(params));memset(&coeffs,0,sizeof(coeffs));
    vqf_load(saved,.01f,.01f,.02f);
    assert(!memcmp(&state,&expected,sizeof(state)));
    assert(!memcmp(&coeffs,&expected_c,sizeof(coeffs)));
    for(int i=0;i<800;i++) {
        float g[3]={.03f,-.02f,.8f*sinf(i*.0314159265f)};
        if(i==50) g[2]=4.f; /* gyro-side rest exit */
        float gr[3];for(int j=0;j<3;j++) gr[j]=g[j]*DEG_TO_RAD;
        vqf_update_gyro(g,.01f);updateGyr(&expected_p,&expected,&expected_c,gr);
        assert(!memcmp(&state,&expected,sizeof(state)));
        float a[3]={0,0,i==100 ? 1.5f:1.f}, ar[3];
        for(int j=0;j<3;j++) ar[j]=a[j]*CONST_EARTH_GRAVITY;
        vqf_update_accel(a,.01f);updateAcc(&expected_p,&expected,&expected_c,ar);
        assert(!memcmp(&state,&expected,sizeof(state)));
#if CONFIG_SENSOR_USE_MAGNETOMETER
        if(i%3==0) {
            float mag[3]={.3f,.2f,.4f},dt=i%2 ? .031f:.047f;
            uint64_t ts=expected.lastMagTsUs+(uint64_t)(dt*1e6f);
            if(!ts) ts=1;
            vqf_update_mag(mag,dt);updateMagTs(&expected_p,&expected,&expected_c,mag,ts);
            assert(!memcmp(&state,&expected,sizeof(state)));
        }
#endif
    }
}
static int snapshot_case(const char *action,const char *path) {
    unsigned char saved[904]={0};
    const float dt=.01f;
    if(!strcmp(action,"save")) {
        float acc[3]={0,0,1};
        vqf_init(dt,dt,.02f);
        for(int i=0;i<8500;i++) {
            float g[3]={0,0,.8f*sinf(i*.0314159265f)};
            vqf_update_gyro(g,dt);vqf_update_accel(acc,dt);
        }
#ifdef VQF_BOUNDED_OSCILLATION_REST
        assert(state.profileAge>84.f && state.profileAge<86.f && !state.profileActive);
#endif
        state.bias[0]=.02f; /* distinguish continuation from a cold reset */
        vqf_save(saved);
        vqf_saved_header_t header;memcpy(&header,saved,sizeof(header));
        assert(header.oscillation_dwell_s==VQF_SAVED_OSCILLATION_DWELL_S);
        FILE *f=fopen(path,"wb");assert(f);
        assert(fwrite(saved,1,sizeof(saved),f)==sizeof(saved));assert(!fclose(f));
        return 0;
    }
    FILE *f=fopen(path,"rb");assert(f);
    assert(fread(saved,1,sizeof(saved),f)==sizeof(saved));assert(!fclose(f));
    vqf_init(dt,dt,.02f);
    vqf_state_t cold;memcpy(&cold,&state,sizeof(cold));
    state.bias[0]=.2f;
    vqf_load(saved,dt,dt,.02f);
    if(!strcmp(action,"reject")) {
        assert(!memcmp(&cold,&state,sizeof(state)));
        assert(coeffs.gyrTs==dt && coeffs.accTs==dt && coeffs.magTs==.02f);
        return 0;
    }
    assert(!strcmp(action,"accept"));
    vqf_saved_header_t header;memcpy(&header,saved,sizeof(header));
    assert(header.oscillation_dwell_s==VQF_SAVED_OSCILLATION_DWELL_S);
    vqf_state_t expected;memcpy(&expected,saved+sizeof(header),sizeof(expected));
    assert(!memcmp(&expected,&state,sizeof(state)) && state.bias[0]==.02f);
    vqf_params_t expected_p=params;vqf_coeffs_t expected_c=coeffs;
    for(int i=0;i<900;i++) {
        float g[3]={0,0,.8f*sinf((i+8500)*.0314159265f)};
        float gr[3]={0,0,g[2]*DEG_TO_RAD},a[3]={0,0,1};
        float ar[3]={0,0,CONST_EARTH_GRAVITY};
        vqf_update_gyro(g,dt);updateGyr(&expected_p,&expected,&expected_c,gr);
        vqf_update_accel(a,dt);updateAcc(&expected_p,&expected,&expected_c,ar);
        assert(!memcmp(&state,&expected,sizeof(state)));
    }
#ifdef VQF_BOUNDED_OSCILLATION_REST
    if(VQF_OSCILLATION_DWELL_S==90) assert(state.profileActive);
    if(VQF_OSCILLATION_DWELL_S==120) assert(!state.profileActive);
#endif
    return 0;
}


#ifdef VQF_BOUNDED_OSCILLATION_REST
static void profile_filter_reference(void) {
    /* Compare the two independent clocks to the original double Butterworth. */
    const float gt=.0025f,at=.01f;
    vqf_double_t gb[3],ga[2],gs[3],ab[3],aa[2],as[3];
    initScalarFilter(12,gt,gb,ga,gs);
    initScalarFilter(12,at,ab,aa,as);
    vqf_init(gt,at,.02f);
    for(int i=0;i<40*400;i++) {
        float g[3]={0,i<6000 ? .001f:.004f,0};
        updateGyr(&params,&state,&coeffs,g);
        assert(fabsf(state.profileGyr[1]-updateScalarFilter(g[1],12,gt,gb,ga,gs))<1e-8f);
        if(i%4==0) {
            float a[3]={0,0,i<6000 ? 9.81f:9.84f};
            updateAcc(&params,&state,&coeffs,a);
            assert(fabsf(state.profileAcc[2]-updateScalarFilter(a[2],12,at,ab,aa,as))<4e-6f);
        }
    }
    assert(!state.profileActive && !state.turn.ready);
}

static float tilted_heading(void) {
    /* With gravity in the sensor XZ plane, sensor Y stays horizontal. */
    float q[4];getQuat6D(&state,q);
    return atan2f(2*(q[0]*q[3]-q[1]*q[2]),1-2*(q[1]*q[1]+q[3]*q[3]))/DEG_TO_RAD;
}

static void bounded_slow_turn(void) {
    float up[3]={.8f,0,.6f},delta[3]={.2f,-.1f,.15f};
    const int start=(VQF_OSCILLATION_DWELL_S+40)*100;
    vqf_init(.01f,.01f,.02f);
    float initial=0;
    for(int i=-start;i<13000;i++) {
        if(i==0) {
            assert(state.profileActive && state.turn.armed && state.restDetected);
            initial=tilted_heading();
        }
        if(i==2000) {
            assert(state.turn.hold>0);
            vqf_rebase_gyro_bias(delta);
            unsigned char saved[VQF_MEM_SIZE];
            vqf_save(saved);
            vqf_set_gyro_bias((float[3]){0,0,0});
            assert(!state.turn.ready && state.turn.hold==0 && state.turn.offset[0]==0);
            vqf_load(saved,.01f,.01f,.02f);
            assert(state.turn.hold>0 && state.turn.offset[0]==delta[0]*DEG_TO_RAD);
        }
        float rate=.8f*sinf(i*.0314159265f);
        if(i>=0 && i<1000) rate+=.6f; /* +6 degrees in ten seconds */
        float g[3];
        for(int j=0;j<3;j++) g[j]=rate*up[j]+(i>=2000 ? delta[j]:0);
        vqf_update_gyro(g,.01f);vqf_update_accel(up,.01f);
        if(i==3000) {
            assert(state.turn.hold>0 && state.restDetected);
            for(int j=0;j<3;j++) assert(fabsf(state.bias[j]/DEG_TO_RAD-delta[j])<.01f);
        }
    }
    float change=tilted_heading()-initial;
    assert(change>4.5f && change<6.5f);
    assert(state.profileActive && state.turn.hold==0 && state.turn.armed);
    vqf_update_gyro((float[3]){0,0,10},.01f);
    assert(!state.profileActive && !state.turn.ready && !state.turn.armed && state.turn.offset[0]==0);
}

static void retained_policy_resume(void) {
    float zero[3]={0,0,0},acc[3]={0,0,1},bias[3]={0,0,-2};
    vqf_init(.01f,.01f,.02f);
    vqf_set_gyro_bias(bias);
    for(int i=0;i<200 && !state.riskActive;i++) {
        vqf_update_gyro(zero,.01f);vqf_update_accel(acc,.01f);
    }
    /* First selected rest correction, with a large innovation and the
     * initial high covariance, must be inside the innovation-floor window. */
    assert(state.restDetected && state.riskActive && state.riskAge>0 && state.riskAge<.02f);
    assert(fabsf(state.restLastGyrLp[2]-state.bias[2])>DEG_TO_RAD);
    float e=state.restLastGyrLp[2]-state.bias[2],e2=e*e,th2=DEG_TO_RAD*DEG_TO_RAD;
    assert(state.biasP[8]*300.f*(e2-th2)/(e2+th2)>coeffs.biasRestW);
    /* The two-second early-rest floor actually changes the native update;
     * an otherwise identical state just past the window is the control. */
    vqf_state_t early=state,late=state;
    late.riskAge=2.f;
    const float gravity[3]={0,0,CONST_EARTH_GRAVITY};
    updateAcc(&params,&early,&coeffs,gravity);
    updateAcc(&params,&late,&coeffs,gravity);
    assert(early.riskAge<2.f && late.riskAge>2.f);
    assert(early.bias[2]>state.bias[2] && late.bias[2]>early.bias[2]);
    resume_and_compare();

    vqf_init(.01f,.01f,.02f);
    for(int i=0;i<(VQF_OSCILLATION_DWELL_S+10)*100;i++) {
        float g[3]={0,0,.8f*sinf(i*.0314159265f)};
        vqf_update_gyro(g,.01f);vqf_update_accel(acc,.01f);
    }
    assert(state.profileActive && state.profileAge==(float)VQF_OSCILLATION_DWELL_S && state.restDetected);
    resume_and_compare();
}

static void bounded_rock_step(int i) {
    float g[3]={0,0,.8f*sinf(i*.0314159265f)},a[3]={0,0,1};
    vqf_update_gyro(g,.01f);vqf_update_accel(a,.01f);
}
static void bounded_rock_until_active(void) {
    const int dwell_ticks=VQF_OSCILLATION_DWELL_S*100;
    /* The float accumulator can differ from wall time by a few ticks at
     * the alternate 120-second setting. The default must not fire early. */
    const int earliest=dwell_ticks-(VQF_OSCILLATION_DWELL_S==90 ? 0 : 5);
    int first=0;
    for(int i=0;i<dwell_ticks+200;i++) {
        bounded_rock_step(i);
        if(i+1<earliest) assert(!state.profileActive);
        if(state.profileActive) { first=i+1;break; }
    }
    assert(first>=earliest && first<=dwell_ticks+20);
    assert(state.profileAge==(float)VQF_OSCILLATION_DWELL_S && state.profileFlips[2]>=4);
}
static void bounded_oscillation_dwell(void) {
    if(VQF_OSCILLATION_DWELL_S!=90 && VQF_OSCILLATION_DWELL_S!=120) return;
    vqf_init(.01f,.01f,.02f);
    bounded_rock_until_active();
    float abort[3]={0,0,10};
    vqf_update_gyro(abort,.01f);
    assert(!state.profileActive && state.profileAge==0 && state.profileFlips[2]==0);
    for(int i=0;i<5000;i++) bounded_rock_step(i);
    assert(!state.profileActive && state.profileAge>49.f);
    vqf_update_gyro(abort,.01f);
    assert(!state.profileActive && state.profileAge==0 && state.profileFlips[2]==0);
    /* A broken 50-second run contributes nothing to the next dwell. */
    bounded_rock_until_active();
    /* A quiet pause can outlast the admission dwell without discarding
     * the verified reversals; a long absence of reversals still expires. */
    float quiet[3]={0};
    for(int i=0;i<12000;i++) vqf_update_gyro(quiet,.01f);
    assert(state.profileActive);
    for(int i=0;i<4000;i++) vqf_update_gyro(quiet,.01f);
    assert(!state.profileActive && state.profileFlips[2]==0);
}
#endif
static void native_inclination(void) {
    const float cases[][3]={
        {0,0,-1},{1e-4f,0,-1},{-1e-4f,0,-1},{0,1e-4f,-1},{0,-1e-4f,-1},
        {7e-5f,-7e-5f,-1},{-6e-5f,8e-5f,-1},{5e-7f,0,-1},{4e-4f,2e-4f,-1},
        {0,0,1},{1,0,0},{.6f,-.2f,.77f},{-.3f,.4f,-.866f}
    };
    for (unsigned i=0;i<sizeof(cases)/sizeof(*cases);i++) for (int yaw=0;yaw<2;yaw++) {
        vqf_params_t p;vqf_state_t s;vqf_coeffs_t c;
        init_params(&p);
        p.motionBiasEstEnabled=p.restBiasEstEnabled=p.magDistRejectionEnabled=false;
        initVqf(&p,&s,&c,.005f,.02f,.02f);
        if (yaw) { s.accQuat[0]=cosf(.31f);s.accQuat[3]=sinf(.31f); }
        for (int sample=0;sample<180;sample++) {
            updateAcc(&p,&s,&c,cases[i]);
            const float *q=s.accQuat, *a=cases[i];
            double norm=sqrt((double)a[0]*a[0]+(double)a[1]*a[1]+(double)a[2]*a[2]);
            double x=a[0]/norm,y=a[1]/norm,z=a[2]/norm;
            double tx=2*(q[2]*z-q[3]*y),ty=2*(q[3]*x-q[1]*z),tz=2*(q[1]*y-q[2]*x);
            double ex=x+q[0]*tx+q[2]*tz-q[3]*ty;
            double ey=y+q[0]*ty+q[3]*tx-q[1]*tz;
            double ez=z+q[0]*tz+q[1]*ty-q[2]*tx;
            double qnorm=0;
            for (int j=0;j<4;j++) { assert(vqf_float_finite(q[j]));qnorm+=(double)q[j]*q[j]; }
            assert(fabs(qnorm-1)<2e-6 && hypot(ex,ey)<6e-4 && fabs(ez-1)<2e-6);
        }
    }
}
static void public_quat_and_linear_accel(void) {
    float g[3]={15,-7,10},a[3]={.2f,-.1f,1.f};
    vqf_init(.0025f,.01f,.02f);
    for (int i=0;i<3000;i++) {
        vqf_update_gyro(g,.0025f);
        if (i%4==0) vqf_update_accel(a,.01f);
    }
    /* A restored nonzero delta must not leak into the disabled/unavailable 6D output. */
    state.delta=.7f;
    for (int available=0;available<2;available++) for (int enabled=0;enabled<2;enabled++) {
        host_mag_available=available;host_mag_enabled=enabled;
        float q[4],expected[4],linear[3];
        vqf_get_quat(q);
#if CONFIG_SENSOR_USE_MAGNETOMETER
        if (available && enabled) getQuat9D(&state,expected); else getQuat6D(&state,expected);
#else
        getQuat6D(&state,expected);
#endif
        assert(!memcmp(q,expected,sizeof(q)));
        vqf_get_lin_a(linear);
        float gravity[3]={2*(q[1]*q[3]-q[0]*q[2]),2*(q[2]*q[3]+q[0]*q[1]),
                          2*(q[0]*q[0]-.5f+q[3]*q[3])};
        for (int j=0;j<3;j++)
            assert(fabsf(linear[j]-(a[j]-gravity[j])*CONST_EARTH_GRAVITY)<3e-5f);
    }
}
static void check_covariance(void) {
    double scale=1, p[9];
    for (int j=0;j<3;j++) {
        assert(vqf_float_finite(state.bias[j]));
        for (int k=0;k<3;k++) {
            assert(vqf_float_finite(state.biasP[3*j+k]));
            scale=fmax(scale,fabs(state.biasP[3*j+k]));
        }
    }
    for (int j=0;j<9;j++) p[j]=state.biasP[j]/scale;
    for (int j=0;j<3;j++) {
        assert(p[4*j]>=-1e-6);
        for (int k=j+1;k<3;k++) {
            assert(fabs(p[3*j+k]-p[3*k+j])<5e-5);
            assert(p[4*j]*p[4*k]-p[3*j+k]*p[3*k+j]>=-1e-5);
        }
    }
    double det=p[0]*(p[4]*p[8]-p[5]*p[7])-p[1]*(p[3]*p[8]-p[5]*p[6])
        +p[2]*(p[3]*p[7]-p[4]*p[6]);
    assert(det>=-1e-5);
}
int main(int argc,char **argv) {
    if(argc!=1) {
        assert(argc==3);
        return snapshot_case(argv[1],argv[2]);
    }
    scalar_filter_native();
    coefficient_change_constant();
    motion_output_cache();
    retained_motion_cache();
    retained_motion_filter_pair();
#ifdef VQF_BOUNDED_OSCILLATION_REST
    retained_invalid_controls();
    retained_policy_resume();
    profile_filter_reference();
    bounded_oscillation_dwell();
    bounded_slow_turn();
#endif
    native_inclination();
    public_quat_and_linear_accel();
    float g[3]={0,0,80},a[3]={0,0,1},invalid[3]={NAN,0,0},zero[3]={0,0,0};
    vqf_init(.0025f,.01f,.01f);
    for (int i=0;i<12000;i++) {
        vqf_update_gyro(g,.0025f);
        if (i%4==0) vqf_update_accel(a,.01f);
        assert(params.tauAcc==3.264f);
        if (i%100==0) check_covariance();
    }
    vqf_state_t before=state;
    for (int i=0;i<100;i++) {
        vqf_update_gyro(invalid,.01f);
        vqf_update_accel(invalid,.01f);
        vqf_update_accel(zero,.01f);
    }
    assert(!memcmp(&state,&before,sizeof(state)));
    unsigned char saved[VQF_MEM_SIZE];vqf_save(saved);
    vqf_load(saved,.0025f,.01f,.01f);
    assert(!memcmp(&before,&state,sizeof(state)) && params.tauAcc==3.264f);
    float replacement[3]={.01f,.02f,.03f};
    vqf_set_gyro_bias(replacement);
    assert(!memcmp(before.biasP,state.biasP,sizeof(state.biasP)));
    assert(!memcmp(before.gyrQuat,state.gyrQuat,sizeof(state.gyrQuat)));
    assert(!memcmp(before.accQuat,state.accQuat,sizeof(state.accQuat)));
    for (int j=0;j<3;j++) assert(fabsf(state.bias[j]-replacement[j]*DEG_TO_RAD)<1e-9f);
    vqf_load(saved,.0025f,.01f,.01f);
    before.bias[0]=NAN;
    memcpy(saved+sizeof(vqf_saved_header_t),&before,sizeof(before));
    vqf_load(saved,.0025f,.01f,.01f);
    assert(state.bias[0]==0 && params.tauAcc==3.264f);
    for (int rate=100;rate<=400;rate*=2) {
        float dt=1.f/rate;
        vqf_init(dt,dt,dt);
        for (int i=0;i<40*rate;i++) { vqf_update_gyro(zero,dt);vqf_update_accel(a,dt); }
        assert(params.tauAcc==3.264f && vqf_get_rest_detected());
#ifdef VQF_BOUNDED_OSCILLATION_REST
        assert(!state.profileActive && !state.turn.ready);
#endif
    }
    puts("native VQF parameters, core LP adaptation, retained state, rates, 6D/9D and inclination passed");
    return 0;
}
'''

FAST_MATH_TEST = r'''
int main(void) {
    retained_motion_filter_pair();
    const uint32_t bad_values[]={UINT32_C(0x7fc00001),UINT32_C(0x7f800000),UINT32_C(0xff800000)};
    vqf_init(.01f,.01f,.01f);
    for (int axis=0;axis<3;axis++) for (int kind=0;kind<3;kind++) {
        float input[3]={.1f,.2f,.3f};
        memcpy(&input[axis],&bad_values[kind],sizeof(input[axis]));
        vqf_state_t before=state;
        vqf_update_gyro(input,.01f);
        vqf_update_accel(input,.01f);
        assert(!memcmp(&before,&state,sizeof(state)));
    }
    unsigned char saved[VQF_MEM_SIZE];
    state.bias[1]=.1f;vqf_save(saved);
    memcpy(saved+sizeof(vqf_saved_header_t)+offsetof(vqf_state_t,bias)+sizeof(float),
           &bad_values[0],sizeof(float));
    vqf_load(saved,.01f,.01f,.01f);
    assert(state.bias[1]==0);
#ifdef VQF_BOUNDED_OSCILLATION_REST
    vqf_init(.01f,.01f,.01f);
    state.bias[0]=.01f;vqf_save(saved);
    memcpy(saved+sizeof(vqf_saved_header_t)+offsetof(vqf_state_t,motion.axis[10].velocityCarry),
           &bad_values[0],sizeof(float));
    vqf_load(saved,.01f,.01f,.01f);
    assert(state.bias[0]==0);
    vqf_save(saved);
    memcpy(saved+sizeof(vqf_saved_header_t)+offsetof(vqf_state_t,riskAge),&bad_values[0],sizeof(float));
    vqf_load(saved,.01f,.01f,.01f);
    assert(state.riskAge==0 && !state.riskActive);
    vqf_save(saved);
    saved[sizeof(vqf_saved_header_t)+offsetof(vqf_state_t,profileActive)]=2;
    vqf_load(saved,.01f,.01f,.01f);
    assert(!state.profileActive && state.profileAge==0);
#endif
    puts("fast-math nonfinite samples and retained-state rejection passed");
    return 0;
}
'''


def check_batches(directory, cc, common, core):
    sensor = extract.sensor_sources(ROOT)
    feed = [extract.extract_block((ROOT / 'src/util.c').read_text(),
                                  r'^bool v_finite\([^;{}]*\)\s*\{')]
    feed += [extract.sensor_function(sensor, name) for name in (
        'sensor_discard_gyro_window', 'sensor_reject_gyro_sample',
        'feed_calibrated_gyro', 'feed_gyro_sample', 'feed_calibrated_accel',
        'feed_accel_sample', 'sensor_loop_process_fifo')]
    (directory / 'batch_feed.h').write_text('\n\n'.join(feed))
    test = Path(__file__).with_name('test_batch.c').read_text()
    for name in ('vqf', 'eqf'):
        source = directory / f'batch-{name}.c'
        source.write_text(fusion_wrapper(name) +
                          f'\nstatic const sensor_fusion_t *const sensor_fusion = &sensor_fusion_{name};\n'
                          + test)
        binary = directory / f'batch-{name}'
        objects = [str(core)] if name == 'vqf' else []
        subprocess.run(cc + common + ['-DCONFIG_SENSOR_GYRO_OVERSAMPLING=1',
                                      '-I' + str(ROOT / 'src'), str(source),
                                      str(ROOT / 'src/sensor/motion_state.c'),
                                      *objects, '-lm', '-o', str(binary)], check=True)
        subprocess.run(['rtk', 'proxy', str(binary), name], check=True)


def main():
    with tempfile.TemporaryDirectory(prefix='vqf-native-') as tmp:
        directory = Path(tmp)
        source = directory / 'wrapper.c'
        source.write_text(translation_unit())
        cc = ['rtk', 'proxy', *shlex.split(os.environ.get('CC') or 'cc')]
        variants = [('90-mag0', 0, 90), ('90-mag1', 1, 90),
                    ('120-mag0', 0, 120), ('off-mag0', 0, None)]
        binaries = {}
        for name, mag, dwell in variants:
            binary = directory / f'check-{name}'
            binaries[name] = binary
            common = ['-std=gnu11', '-O2', '-fsanitize=undefined', '-fno-sanitize-recover=all',
                      f'-DCONFIG_SENSOR_USE_MAGNETOMETER={mag}',
                      '-DCONFIG_CONNECTION_RAW_COLLECTION=1',
                      '-I'+str(ROOT/'vqf-c/src')]
            if dwell is not None:
                common += ['-DVQF_BOUNDED_OSCILLATION_REST',
                           f'-DVQF_OSCILLATION_DWELL_S={dwell}']
            core = directory / f'core-{name}.o'
            subprocess.run(cc + common + ['-DVQF_EXACT_LP', '-DVQF_EXACT_INV', '-DVQF_EXACT_MEAN',
                                          '-fno-fast-math', '-ffp-contract=off',
                                          '-c', str(ROOT/'vqf-c/src/vqf.c'), '-o', str(core)], check=True)
            subprocess.run(cc + common + [str(source), str(core), '-lm', '-o', str(binary)], check=True)
            subprocess.run(['rtk', 'proxy', str(binary)], check=True)
            if name == '90-mag0':
                check_batches(directory, cc, common, core)
            # Only the application uses fast-math; preserve native NaN startup arithmetic.
            fast_source = directory / 'fast-wrapper.c'
            fast_source.write_text(translation_unit().split('static void scalar_filter_native(void)', 1)[0]
                                   + FAST_MATH_TEST)
            wrapper = directory / f'fast-wrapper-{name}.o'
            fast_binary = directory / f'fast-check-{name}'
            subprocess.run(cc + common + ['-ffast-math', '-c', str(fast_source),
                                          '-o', str(wrapper)], check=True)
            subprocess.run(cc + common + [str(wrapper), str(core), '-lm', '-o', str(fast_binary)], check=True)
            subprocess.run(['rtk', 'proxy', str(fast_binary)], check=True)

        # Real snapshots move between independently compiled instances. Same
        # dwell continues exactly; changing dwell or toggling the policy must
        # cold-initialize rather than consume a different causal history.
        for source_name, _, source_dwell in variants:
            snapshot = directory / f'{source_name}.bin'
            subprocess.run(['rtk', 'proxy', str(binaries[source_name]), 'save', str(snapshot)], check=True)
            for target_name, _, target_dwell in variants:
                action = 'accept' if source_dwell == target_dwell else 'reject'
                subprocess.run(['rtk', 'proxy', str(binaries[target_name]), action, str(snapshot)], check=True)


if __name__ == '__main__':
    main()

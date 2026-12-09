/* Host-only waveform, amplitude scaling and cancellation regression. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "config.h"
#include "app_identify.h"

#if APP_IDENTIFICATION_ENABLE
static float reference[174001], candidate[174001];

static unsigned run(unsigned profile, float *values)
{
    app_identify_init();
    assert(app_identify_configure((uint8_t)profile));
    assert(!app_identify_start(77U, 100U)); /* capture must be ready */
    app_identify_recording(true);
    assert(app_identify_start(77U, 100U));
    assert(!app_identify_configure(1U)); /* cannot change active experiment */
    for (unsigned k = 0; k <= 174000; ++k) {
        uint32_t now = 100U + k*2U;
        app_identify_heartbeat(now);
        float v = app_identify_update(0, 0, 0, 0, 1.6f, false, now);
        values[k] = v;
        app_identify_snapshot_t s = app_identify_snapshot();
        assert(s.tick == k && s.reason == IDENT_OK);
        assert(isfinite(v) && fabsf(v) <= app_identify_amplitude((uint8_t)profile));
        assert(s.requested_nm == v && s.applied_nm == v);
        if (k < 5000U || s.phase == IDENT_RECOVERY || s.phase == IDENT_DONE) assert(v == 0);
        if (s.phase == IDENT_DONE) {
            assert(k == (profile <= 4 ? 25240U : profile <= 10 ? 56000U : profile <= 16 ? 76000U : profile == 21 ? 174000U : 92000U));
            assert(!app_identify_active());
            return k+1;
        }
    }
    assert(0 && "Must finish in finite time");
    return 0;
}

static uint32_t prime(unsigned profile)
{
    app_identify_init();
    assert(app_identify_configure((uint8_t)profile));
    app_identify_recording(true);
    assert(app_identify_start(77, 100));
    unsigned stop=profile==21 ? 61000 : profile>=17 ? 11000 : 6000;
    for (unsigned k = 0; k < stop; ++k) {
        app_identify_heartbeat(100+2*k);
        (void)app_identify_update(0, 0, 0, 0, 1.6f, false, 100+2*k);
    }
    assert(app_identify_snapshot().phase == IDENT_RUN);
    return 100+2*stop;
}

static void guards(unsigned profile)
{
    const app_identify_reason_t reasons[] = {IDENT_ANGLE, IDENT_RATE, IDENT_SPEED,
        IDENT_TORQUE, IDENT_REFERENCE, IDENT_NONFINITE, IDENT_HEARTBEAT, IDENT_TIMING,
        IDENT_USER, IDENT_CAPTURE};
    for (unsigned i = 0; i < sizeof(reasons)/sizeof(reasons[0]); ++i) {
        uint32_t now = prime(profile);
        float roll=0, rate=0, rpm=0, base=0;
        bool clipped=false;
        switch (reasons[i]) {
        case IDENT_ANGLE: roll=IDENT_ROLL_LIMIT_RAD; break;
        case IDENT_RATE: rate=IDENT_RATE_LIMIT_RAD_S; break;
        case IDENT_SPEED: rpm=IDENT_SPEED_LIMIT_RPM; break;
        case IDENT_TORQUE: base=IDENT_BASE_TORQUE_LIMIT_NM; break;
        case IDENT_REFERENCE: clipped=true; break;
        case IDENT_NONFINITE: rate=NAN; break;
        case IDENT_HEARTBEAT: now+=IDENT_HEARTBEAT_MS+1; break;
        case IDENT_TIMING: now+=4; break;
        case IDENT_USER: app_identify_abort(IDENT_USER); break;
        case IDENT_CAPTURE: app_identify_recording(false); break;
        default: assert(0);
        }
        assert(app_identify_update(roll, rate, rpm, base, 1.6f, clipped, now) == 0);
        assert(app_identify_snapshot().phase == IDENT_ABORTED);
        assert(app_identify_snapshot().reason == reasons[i]);
        assert(!app_identify_active());
        /* It cannot resume even after the offending input has disappeared. */
        app_identify_heartbeat(now+2);
        assert(app_identify_update(0, 0, 0, 0, 1.6f, false, now+2) == 0);
        assert(!app_identify_start(78, now+2));
    }
    uint32_t now = prime(profile);
    for (unsigned k=0; k<10000; ++k, now+=2) {
        app_identify_heartbeat(now);
        float v=app_identify_update(0, 0, 0, 0, .001f, false, now);
        assert(fabsf(v) < .001f);
        if (!app_identify_active()) break;
    }
    assert(app_identify_snapshot().reason == IDENT_TORQUE);
    assert(app_identify_snapshot().applied_nm == 0);
}
#endif

int main(int argc, char **argv)
{
#if APP_IDENTIFICATION_ENABLE
    /* Compile the pre-change generator against this harness to obtain a binary
     * reference, then compare the old ten profiles bit for bit after editing. */
    if (argc == 2) {
        FILE *f=fopen(argv[1], "wb"); assert(f);
        for (unsigned p=1; p<=10; ++p) {
            unsigned n=run(p, reference);
            assert(fwrite(reference, sizeof(float), n, f) == n);
        }
        assert(fclose(f) == 0);
        return 0;
    }
    assert(app_identify_amplitude(0) == 0 && app_identify_amplitude(IDENT_PROFILE_MAX+1) == 0);
    app_identify_init(); assert(!app_identify_configure(IDENT_PROFILE_MAX+1));
    for (unsigned p=1; p<=4; ++p) (void)run(p, reference);
    for (unsigned p=7; p<=8; ++p) {
        unsigned n=run(p, reference);
        assert(run(p+2, candidate) == n);
        double energy=0, sum=0; float peak=0;
        for (unsigned k=0; k<n; ++k) {
            assert(fabsf(candidate[k]-3*reference[k]) < 5e-9f);
            if (fabsf(candidate[k]) > peak) peak=fabsf(candidate[k]);
            if (k>=15000 && k<25000) {
                energy+=(double)candidate[k]*candidate[k]; sum+=candidate[k];
            }
        }
        double rms=sqrt(energy/10000);
        assert(rms>.00669 && rms<.00672);
        assert(fabs(sum/10000)<1e-6);
        assert(peak>.017 && peak<.020);
        printf("Profile %u: peak=%.9f Nm, full-period RMS=%.9f Nm\n", p+2, peak, rms);
        guards(p+2);
    }
    for (unsigned p=11; p<=12; ++p) {
        assert(run(p,candidate)==76001);
        const unsigned bins[3]={11,14,60};
        const double pi=3.14159265358979323846;
        const double phases[2][3]={{0,2*pi/3,4*pi/3},{pi/2,0,pi}};
        double energy=0,mean=0,max_error=0;
        float peak=0;
        for (unsigned k=0;k<=76000;++k) if (fabsf(candidate[k])>peak) peak=fabsf(candidate[k]);
        for (unsigned k=15000;k<25000;++k) {
            double exact=0;
            for (unsigned j=0;j<3;++j) exact+=.006*sin(2*pi*bins[j]*(k-15000)/10000+phases[p-11][j]);
            double error=fabs(candidate[k]-exact);
            if (error>max_error) max_error=error;
            energy+=(double)candidate[k]*candidate[k];mean+=candidate[k];
        }
        assert(peak<.018f && peak>.017f);
        assert(fabs(sqrt(energy/10000)-sqrt(3*.006*.006/2))<3e-6);
        assert(fabs(mean/10000)<1e-6 && max_error<6e-6);
        for (unsigned k=15000;k<55000;++k) assert(candidate[k]==candidate[k+10000]);
        /* Check the actual float implementation against declared tone amplitudes
         * and phases, plus absence of sizeable unintended low-frequency lines. */
        for (unsigned b=1;b<=100;++b) {
            double re=0,im=0;
            for (unsigned n=0;n<10000;++n) {
                re+=candidate[15000+n]*cos(2*pi*b*n/10000)*2/10000;
                im-=candidate[15000+n]*sin(2*pi*b*n/10000)*2/10000;
            }
            int found=-1;
            for (unsigned j=0;j<3;++j) if (b==bins[j]) found=(int)j;
            if (found>=0) {
                double phase=phases[p-11][found];
                assert(fabs(re-.006*sin(phase))<2e-6);
                assert(fabs(im+.006*cos(phase))<2e-6);
            } else assert(hypot(re,im)<2e-6);
        }
        printf("Profile %u: peak=%.9f Nm, RMS=%.9f Nm, 5 identical full periods, tones verified\n",p,peak,sqrt(energy/10000));
        guards(p);
    }
    for (unsigned p=13;p<=16;++p) {
        assert(run(p,candidate)==76001);
        unsigned target=(p==13 || p==15) ? 32U : 44U;
        double amp=p>=15 ? .009 : .006,energy=0;
        for (unsigned n=0;n<10000;++n) {
            double ph=2*3.141592653589793*n/10000;
            double exact=.006*sin(11*ph)+amp*sin(target*ph);
            assert(fabs(candidate[15000+n]-exact)<6e-6);
            energy+=(double)candidate[15000+n]*candidate[15000+n];
        }
        assert(fabs(sqrt(energy/10000)-sqrt((.006*.006+amp*amp)/2))<3e-6);
        for (unsigned n=15000;n<55000;++n) assert(candidate[n]==candidate[n+10000]);
        for (unsigned b=1;b<=100;++b) {
            double re=0,im=0;
            for (unsigned n=0;n<10000;++n) {
                double ph=2*3.141592653589793*b*n/10000;
                re+=candidate[15000+n]*cos(ph)*2/10000;
                im-=candidate[15000+n]*sin(ph)*2/10000;
            }
            assert(fabs(re)<2e-6);
            assert(fabs(im+(b==11 ? .006 : b==target ? amp : 0))<2e-6);
        }
        guards(p);printf("Profile %u: dual-tone spectrum, period and guards passed\n",p);
    }
    const unsigned phase_profiles[]={17,18,19,20,22};
    for (unsigned index=0;index<sizeof(phase_profiles)/sizeof(phase_profiles[0]);++index) {
        unsigned p=phase_profiles[index];
        assert(run(p,candidate)==92001);
        unsigned bin=(p==17 || p==19) ? 11 : 14;
        double amplitude=p==22 ? .018 : .006;
        for (unsigned k=0;k<=92000;++k) {
            bool second=k>=51000;
            unsigned start=second ? 51000 : 10000;
            bool tone=k>=start && k<start+31000;
            if (!tone) { assert(candidate[k]==0); continue; }
            unsigned n=k-start;
            double x=n<1000 ? n/1000.0 : n>=30000 ? (31000-n)/1000.0 : 1;
            double expected=amplitude/1.00001*sin(2*3.141592653589793*bin*n/10000)*x*x*(3-2*x);
            if ((p==19 || p==20)!=second) expected=-expected;
            assert(fabs(candidate[k]-expected)<6e-7);
        }
        for (unsigned n=0;n<31000;++n) assert(candidate[10000+n]==-candidate[51000+n]);
        assert(candidate[20000]==candidate[30000]);
        if (p==17 || p==22) {
            FILE *f=fopen(p==17 ? "build/phase_blocks_17.f32" : "build/phase_blocks_22.f32","wb");assert(f);
            assert(fwrite(candidate,sizeof(float),92001,f)==92001);assert(fclose(f)==0);
        }
        if (p==22) {
            assert(run(18,reference)==92001);
            double energy=0,sum=0;
            for (unsigned k=0;k<=92000;++k) {
                assert(fabs(candidate[k]-3*reference[k])<5e-9);
                if (k) assert(fabs(candidate[k]-candidate[k-1])<.000159);
            }
            for (unsigned n=0;n<10000;++n) {
                double value=candidate[20000+n];sum+=value;energy+=value*value;
                assert(candidate[20000+n]==candidate[30000+n]);
                assert(candidate[61000+n]==candidate[71000+n]);
            }
            assert(fabs(sum/10000)<1e-8);
            assert(fabs(sqrt(energy/10000)-.018/sqrt(2))<3e-7);
        }
        guards(p);
        printf("Profile %u: 184 s schedule, phase reversal, %.0f mNm bound and guards passed\n",p,amplitude*1000);
    }
    assert(run(21,candidate)==174001);
    const unsigned starts[4]={10000,51000,92000,133000};
    const double amplitudes[4]={.006,.018,.018,.006};
    for (unsigned k=0;k<=174000;++k) {
        double expected=0, bound=0;
        for (unsigned b=0;b<4;++b) if (k>=starts[b] && k<starts[b]+31000) {
            unsigned n=k-starts[b];
            double x=n<1000 ? n/1000.0 : n>=30000 ? (31000-n)/1000.0 : 1;
            expected=amplitudes[b]/1.00001*sin(2*3.141592653589793*11*n/10000)*x*x*(3-2*x)*(b<2 ? 1 : -1);
            bound=amplitudes[b];
        }
        assert(fabs(candidate[k])<=bound+2e-9);
        assert(fabs(candidate[k]-expected)<6e-7);
        if (k) assert(fabs(candidate[k]-candidate[k-1])<.000126);
    }
    for (unsigned n=0;n<31000;++n) {
        assert(candidate[10000+n]==-candidate[133000+n]);
        assert(candidate[51000+n]==-candidate[92000+n]);
        assert(fabs(candidate[51000+n]-3*candidate[10000+n])<5e-9);
    }
    for (unsigned b=0;b<4;++b) {
        double energy=0, sum=0;
        for (unsigned n=0;n<10000;++n) {
            double value=candidate[starts[b]+10000+n];
            sum+=value; energy+=value*value;
            assert(candidate[starts[b]+10000+n]==candidate[starts[b]+20000+n]);
        }
        assert(fabs(sum/10000)<1e-8);
        assert(fabs(sqrt(energy/10000)-amplitudes[b]/sqrt(2))<3e-7);
    }
    FILE *amplitude_file=fopen("build/amplitude_blocks_21.f32","wb");assert(amplitude_file);
    assert(fwrite(candidate,sizeof(float),174001,amplitude_file)==174001);assert(fclose(amplitude_file)==0);
    guards(21);
    puts("Profile 21: 348 s, 6/18/18/6 mNm, AABB phases, smooth edges, repeat periods and high-amplitude guards passed");
    puts("Identification: schedules, spectra, scaling, zero mean, and guards passed");
#else
    (void)argc; (void)argv;
    app_identify_init();
    for (unsigned p=1; p<=IDENT_PROFILE_MAX; ++p) {
        assert(!app_identify_configure((uint8_t)p));
        assert(app_identify_amplitude((uint8_t)p) == 0);
    }
    app_identify_recording(true);
    assert(!app_identify_start(1, 100));
    assert(app_identify_update(0, 0, 0, 0, 1.6f, false, 100) == 0);
    assert(!app_identify_active());
    puts("Identification disabled: all profiles blocked");
#endif
    return 0;
}

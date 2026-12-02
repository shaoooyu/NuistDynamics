#include "app_config.h"
#include "app_control.h"
#include "app_storage.h"
#include "config.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <stdio.h>
_Static_assert(sizeof(app_balance_tuning_t)==264, "Configuration layout changed");
_Static_assert(offsetof(app_balance_tuning_t,lqr_feedback_profile)==260, "Keep v16 configuration prefix");
_Static_assert(offsetof(app_balance_tuning_t,fast_profile)==256, "Keep v15 configuration prefix");
_Static_assert(offsetof(app_balance_tuning_t,fast_mode)==248, "Keep v14 configuration prefix");
_Static_assert(offsetof(app_balance_tuning_t,lqr_response_scale)==244, "Keep v13 configuration prefix");
_Static_assert(offsetof(app_balance_tuning_t,lqr_wheel_scale)==240, "Keep v12 configuration prefix");
_Static_assert(offsetof(app_balance_tuning_t,equilibrium)==216, "Keep v11 configuration prefix");
_Static_assert(offsetof(app_balance_tuning_t,momentum)==192, "Keep legacy retained fields");
_Static_assert(offsetof(app_balance_tuning_t,slow)==128, "Keep v5 prefix for migration");
_Static_assert(offsetof(app_balance_tuning_t,observer)==160, "Keep v6 prefix for migration");
const app_config_field_t app_config_fields[APP_CONFIG_FIELD_COUNT] = {
    {"pid.speed.kp","speed Kp","SI",offsetof(app_balance_tuning_t,loop[0].kp),0,1,1,0.001,0},
    {"pid.speed.ki","speed Ki","SI/s",offsetof(app_balance_tuning_t,loop[0].ki),0,100,1,0.001,0},
    {"pid.speed.kd","speed Kd","SI*s",offsetof(app_balance_tuning_t,loop[0].kd),0,100,1,0.001,0},
    {"limit.speed_trim_rad","speed Limit","rad",offsetof(app_balance_tuning_t,loop[0].output_limit),1e-06,0.26,1,0.001,0},
    {"pid.speed.integral_limit","speed I max","rad",offsetof(app_balance_tuning_t,loop[0].integral_limit),0,0.26,1,0.001,0},
    {"pid.speed.d_cutoff_hz","speed D filter","Hz",offsetof(app_balance_tuning_t,loop[0].d_cutoff_hz),0,100,1,0.1,0},
    {"pid.speed.terms","speed PID bits","P1_I2_D4",offsetof(app_balance_tuning_t,loop[0].terms),0,7,1,1,1},
    {"pid.angle.kp","angle Kp","SI",offsetof(app_balance_tuning_t,loop[1].kp),0,500,1,0.001,0},
    {"pid.angle.ki","angle Ki","SI/s",offsetof(app_balance_tuning_t,loop[1].ki),0,100,1,0.001,0},
    {"pid.angle.kd","angle Kd","SI*s",offsetof(app_balance_tuning_t,loop[1].kd),0,100,1,0.001,0},
    {"limit.rate_ref_rad_s","angle Limit","rad/s",offsetof(app_balance_tuning_t,loop[1].output_limit),1e-06,10,1,0.001,0},
    {"pid.angle.integral_limit","angle I max","rad/s",offsetof(app_balance_tuning_t,loop[1].integral_limit),0,10,1,0.001,0},
    {"pid.angle.d_cutoff_hz","angle D filter","Hz",offsetof(app_balance_tuning_t,loop[1].d_cutoff_hz),0,100,1,0.1,0},
    {"pid.angle.terms","angle PID bits","P1_I2_D4",offsetof(app_balance_tuning_t,loop[1].terms),0,7,1,1,1},
    {"pid.rate.kp","rate Kp","SI",offsetof(app_balance_tuning_t,loop[2].kp),0,100,1,0.001,0},
    {"pid.rate.ki","rate Ki","SI/s",offsetof(app_balance_tuning_t,loop[2].ki),0,100,1,0.001,0},
    {"pid.rate.kd","rate Kd","SI*s",offsetof(app_balance_tuning_t,loop[2].kd),0,100,1,0.001,0},
    {"limit.torque_nm","rate Limit","Nm",offsetof(app_balance_tuning_t,loop[2].output_limit),1e-06,1.6,1,0.001,0},
    {"pid.rate.integral_limit","rate I max","Nm",offsetof(app_balance_tuning_t,loop[2].integral_limit),0,1.6,1,0.001,0},
    {"pid.rate.d_cutoff_hz","rate D filter","Hz",offsetof(app_balance_tuning_t,loop[2].d_cutoff_hz),0,100,1,0.1,0},
    {"pid.rate.terms","rate PID bits","P1_I2_D4",offsetof(app_balance_tuning_t,loop[2].terms),0,7,1,1,1},
    {"reference.trim_deg","Upright","deg",offsetof(app_balance_tuning_t,upright_rad),-15,15,57.2957795131,0.001,0},
    {"limit.roll_ref_rad","Roll ref max","rad",offsetof(app_balance_tuning_t,roll_reference_limit_rad),1e-06,0.26,1,0.001,0},
    {"dynamic.mode","Dynamic mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,dynamic.mode),0,2,1,1,1},
    {"dynamic.k","Dynamic K","Nm/rad",offsetof(app_balance_tuning_t,dynamic.k),0.01,1000,1,0.1,0},
    {"dynamic.w","Dynamic W","Nm/(rad/s)",offsetof(app_balance_tuning_t,dynamic.w),0,1,1,1e-06,0},
    {"dynamic.rate_high","Rate high","Nm/(rad/s)",offsetof(app_balance_tuning_t,dynamic.rate_high),0.01,100,1,0.1,0},
    {"dynamic.rate_low","Rate low","Nm/(rad/s)",offsetof(app_balance_tuning_t,dynamic.rate_low),0.01,100,1,0.1,0},
    {"dynamic.cutoff_hz","Shelf cutoff","Hz",offsetof(app_balance_tuning_t,dynamic.cutoff_hz),0.05,100,1,0.1,0},
    {"filter.rate.mode","Rate LP mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,filter.mode),0,2,1,1,1},
    {"filter.rate.cutoff_hz","Rate LP cutoff","Hz",offsetof(app_balance_tuning_t,filter.cutoff_hz),0.05,100,1,0.1,0},
    {"limit.wheel_rpm","Speed trip","rpm",offsetof(app_balance_tuning_t,wheel_limit_rpm),100,WHEEL_TRIP_SPEED_RPM,1,10,0},
    {"slow.mode","Slow mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,slow.mode),0,2,1,1,1},
    {"slow.ki","Slow Ki","1",offsetof(app_balance_tuning_t,slow.ki),0,1e-5,1,1e-7,0},
    {"slow.cutoff_hz","Wheel LP","Hz",offsetof(app_balance_tuning_t,slow.cutoff_hz),0.01,0.5,1,0.01,0},
    {"slow.limit_deg","Slow range","deg",offsetof(app_balance_tuning_t,slow.limit_rad),0.001,0.3,57.2957795131,0.01,0},
    {"slow.slew_deg_s","Slow slew","deg/s",offsetof(app_balance_tuning_t,slow.slew_rad_s),0.0001,0.01,57.2957795131,0.0001,0},
    {"slow.rate_gate_deg_s","Quiet rate","deg/s",offsetof(app_balance_tuning_t,slow.rate_gate_rad_s),0.05,1,57.2957795131,0.05,0},
    {"slow.angle_gate_deg","Quiet angle","deg",offsetof(app_balance_tuning_t,slow.angle_gate_rad),0.05,1,57.2957795131,0.05,0},
    {"slow.quiet_ms","Quiet hold","ms",offsetof(app_balance_tuning_t,slow.quiet_ms),500,10000,1,100,1},
    {"observer.mode","Observer mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,observer.mode),0,2,1,1,1},
    {"observer.cutoff_hz","Observer correction Hz","Hz",offsetof(app_balance_tuning_t,observer.cutoff_hz),0.01,2,1,0.01,0},
    {"observer.limit_deg","Observer innovation limit","deg",offsetof(app_balance_tuning_t,observer.correction_limit_rad),0.05,5,57.2957795131,0.01,0},
    {"observer.slew_deg_s","Observer correction slew","deg/s",offsetof(app_balance_tuning_t,observer.slew_rad_s),0.0001,10,57.2957795131,0.01,0},
    {"observer.bias_ki","Observer bias Ki","1",offsetof(app_balance_tuning_t,observer.bias_ki),0,10,1,0.001,0},
    {"observer.bias_limit_deg_s","Observer bias limit","deg/s",offsetof(app_balance_tuning_t,observer.bias_limit_rad_s),0.001,2,57.2957795131,0.001,0},
    {"observer.motion_gate_deg_s","Observer motion gate","deg/s",offsetof(app_balance_tuning_t,observer.motion_gate_rad_s),0.01,5,57.2957795131,0.01,0},
    {"observer.quiet_ms","Observer quiet hold","ms",offsetof(app_balance_tuning_t,observer.quiet_ms),500,10000,1,100,1},
    {"momentum.mode","Reserve mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,momentum.mode),0,2,1,1,1},
    {"momentum.start_fraction","Reserve start","trip_fraction",offsetof(app_balance_tuning_t,momentum.start_fraction),0.1,0.8,1,0.05,0},
    {"momentum.full_fraction","Reserve full","trip_fraction",offsetof(app_balance_tuning_t,momentum.full_fraction),0.2,0.9,1,0.05,0},
    {"momentum.gain_max","Reserve max gain","1",offsetof(app_balance_tuning_t,momentum.gain_max),1,2,1,0.1,0},
    {"momentum.slew_max_deg_s","Reserve max slew","deg/s",offsetof(app_balance_tuning_t,momentum.slew_max_rad_s),0.0001,0.01,57.2957795131,0.0001,0},
    {"lqr.mode","LQR 172 mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,lqr.mode),0,2,1,1,1},
    {"equilibrium.mode","Equilibrium mode","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,equilibrium.mode),0,2,1,1,1},
    {"equilibrium.cutoff_hz","Equilibrium LP","Hz",offsetof(app_balance_tuning_t,equilibrium.cutoff_hz),0.05,0.8,1,0.01,0},
    {"equilibrium.ki","Residual Ki","1",offsetof(app_balance_tuning_t,equilibrium.ki),0,4.4e-6,1,1e-7,0},
    {"equilibrium.limit_deg","Equilibrium range","deg",offsetof(app_balance_tuning_t,equilibrium.limit_rad),0.01,1.2,57.2957795131,0.01,0},
    {"equilibrium.slew_deg_s","Equilibrium slew","deg/s",offsetof(app_balance_tuning_t,equilibrium.slew_rad_s),0.001,3.0,57.2957795131,0.01,0},
    {"equilibrium.residual_limit_deg","Residual limit","deg",offsetof(app_balance_tuning_t,equilibrium.residual_limit_rad),0.01,0.2,57.2957795131,0.01,0},
    {"lqr.wheel_scale","Wheel feedback","x",offsetof(app_balance_tuning_t,lqr_wheel_scale),1,2,1,0.25,0},
    {"lqr.response_scale","LQR response","x",offsetof(app_balance_tuning_t,lqr_response_scale),1,1.5,1,0.25,0},
    {"fast.mode","Fast disturbance","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,fast_mode),0,2,1,1,1},
    {"equilibrium.moving_mode","Moving handover","OFF0_SH1_ON2",offsetof(app_balance_tuning_t,equilibrium_moving_mode),0,2,1,1,1},
    {"fast.profile","Fast profile","BASE0_BW1_BOOST2_LEAD3",offsetof(app_balance_tuning_t,fast_profile),0,3,1,1,1},
    {"lqr.feedback_profile","Feedback profile","BASE0_JOINT1_RF2_D50",offsetof(app_balance_tuning_t,lqr_feedback_profile),0,3,1,1,1},
};
static app_balance_tuning_t draft;
static app_config_source_t owner;
static uint32_t base_revision;
float app_config_value(const app_balance_tuning_t *c, unsigned f) {
    return *(const float *)((const unsigned char *)c+app_config_fields[f].offset)*app_config_fields[f].scale;
}
static bool field_valid(float v, const app_config_field_t *f) {
    return isfinite(v) && v>=f->min && v<=f->max && (!f->integer || floorf(v)==v);
}
const char *app_config_validate(const app_balance_tuning_t *c) {
    if (!c) return "NULL_CONFIG";
    for (unsigned i=0;i<APP_CONFIG_FIELD_COUNT;++i)
        if (!field_valid(app_config_value(c,i),&app_config_fields[i])) return app_config_fields[i].name;
    if (c->loop[2].output_limit>MOTOR_TORQUE_LIMIT_NM) return "limit.torque_nm";
    if (c->dynamic.rate_low<c->dynamic.rate_high) return "dynamic.rate_low";
    if (c->dynamic.mode && (!APP_DYNAMIC_ENABLE || c->filter.mode!=2)) return "LP8_ON_REQUIRED";
    if (c->filter.mode && !APP_RATE_FILTER_ENABLE) return "FILTER_DISABLED";
    if (c->lqr.mode) {
        if (!APP_LQR_ENABLE) return "LQR_DISABLED";
        if (!APP_LQR_RESPONSE_ENABLE && c->lqr_response_scale!=1) return "LQR_RESPONSE_DISABLED";
        if (!APP_OBSERVER_ENABLE || c->observer.mode!=2) return "LQR_REQUIRES_OBSERVER_ON";
        if (!APP_RATE_FILTER_ENABLE || c->filter.mode!=2)
            return "LQR_REQUIRES_RATE_FILTER_ON";
        if (c->filter.cutoff_hz<4 || c->filter.cutoff_hz>12)
            return "LQR_RATE_FILTER_RANGE_4_12";
        if (c->lqr.mode==1 && c->dynamic.mode!=2) return "LQR_SHADOW_REQUIRES_DYNAMIC_ON";
    }
    if(c->slow.mode) {
        if(!APP_SLOW_REFERENCE_ENABLE) return "SLOW_DISABLED";
        if(c->lqr.mode!=2 && (c->dynamic.mode!=2 || c->filter.mode!=2 || c->dynamic.w<=0)) return "SLOW_REQUIRES_DYNAMIC_ON";
        /* Equilibrium ON owns the reference range. The retained legacy slow
         * limit is dormant; SHADOW still leaves legacy slow in charge. */
        if(c->equilibrium.mode!=2 && fabsf(c->upright_rad)+c->slow.limit_rad>c->roll_reference_limit_rad)
            return "SLOW_REFERENCE_RANGE";
    }
    if(c->observer.mode && !APP_OBSERVER_ENABLE) return "OBSERVER_DISABLED";
    if(c->momentum.full_fraction-c->momentum.start_fraction<0.05f) return "MOMENTUM_FRACTION_RANGE";
    if(c->momentum.mode && !APP_MOMENTUM_ENABLE) return "MOMENTUM_DISABLED";
    if(c->momentum.mode==2 && c->slow.mode!=2) return "MOMENTUM_REQUIRES_SLOW_ON";
    /* With equilibrium ON, momentum shadow is monitoring only: no legacy
     * candidate velocity is calculated or applied. Validate this relationship
     * again if the user selects the legacy reference path. */
    if(c->equilibrium.mode!=2 && c->momentum.mode && c->momentum.slew_max_rad_s<c->slow.slew_rad_s)
        return "MOMENTUM_SLEW_RANGE";
    if(c->equilibrium.mode) {
        if(!APP_EQUILIBRIUM_ENABLE) return "EQUILIBRIUM_DISABLED";
        if(c->lqr.mode!=2 || c->slow.mode!=2) return "EQUILIBRIUM_REQUIRES_LQR_SLOW_ON";
        if(c->equilibrium.mode==2 && c->momentum.mode==2) return "EQUILIBRIUM_REQUIRES_MOMENTUM_SHADOW_OR_OFF";
        if(fabsf(c->upright_rad)+c->equilibrium.limit_rad>c->roll_reference_limit_rad) return "EQUILIBRIUM_REFERENCE_RANGE";
    }
    if(c->fast_mode) {
        if(!APP_FAST_BALANCE_ENABLE) return "FAST_DISABLED";
        if(c->lqr.mode!=2 || c->equilibrium.mode!=2) return "FAST_REQUIRES_LQR_EQUILIBRIUM_ON";
    }
    if(c->equilibrium_moving_mode) {
        if(!APP_EQ_MOVING_ENABLE || !APP_MOVING_REFERENCE_ENABLE) return "EQ_MOVING_DISABLED";
        if(c->equilibrium.mode!=2) return "EQ_MOVING_REQUIRES_EQUILIBRIUM_ON";
    }
    /* The observer is an independent angle-estimation branch. */
    return NULL;
}
uint32_t app_config_id(const app_balance_tuning_t *c) {
    uint32_t hash=2166136261U;
    /* Canonical descriptor order, IEEE float bits little endian, normalized zero.
       No native padding enters this digest. Units are stored SI, not display. */
    for(unsigned i=0;i<APP_CONFIG_FIELD_COUNT;++i) {
        float v=*(const float *)((const unsigned char *)c+app_config_fields[i].offset);
        uint32_t bits=0; if(v!=0) memcpy(&bits,&v,4);
        for(unsigned j=0;j<4;++j) { hash^=(bits>>(8*j))&255U; hash*=16777619U; }
    }
    return hash;
}
uint32_t app_config_revision(void) { return app_balance_revision(); }
const app_balance_tuning_t *app_config_draft(void) { return owner ? &draft : NULL; }
app_config_source_t app_config_owner(void) { return owner; }
uint32_t app_config_base_revision(void) { return base_revision; }
static const char *editable(app_config_source_t source) {
    if(owner!=source || !source) return "DRAFT_CONFLICT";
    if(base_revision!=app_config_revision()) return "STALE_DRAFT";
    if(!app_control_begin_parameter_update()) return "BUSY_STOP_ACK_REQUIRED";
    app_control_end_parameter_update(); return NULL;
}
const char *app_config_begin(app_config_source_t source) {
    if(owner) return "DRAFT_CONFLICT";
    if(!source) return "BAD_SOURCE";
    if(!app_control_begin_parameter_update()) return "BUSY_STOP_ACK_REQUIRED";
    draft=*app_balance_current_tuning(); base_revision=app_config_revision(); owner=source;
    app_control_end_parameter_update(); return NULL;
}
const char *app_config_set(app_config_source_t source,const char *name,const char *value) {
    const char *e=editable(source); if(e) return e;
    for(unsigned i=0;i<APP_CONFIG_FIELD_COUNT;++i) if(!strcmp(name,app_config_fields[i].name)) {
        const app_config_field_t *f=&app_config_fields[i];
        float v; char *end; errno=0;
        if(f->integer && f->max==2 && !strcmp(value,"off")) v=0;
        else if(f->integer && f->max==2 && !strcmp(value,"shadow")) v=1;
        else if(f->integer && f->max==2 && !strcmp(value,"on")) v=2;
        else { v=strtof(value,&end); if(errno || end==value || *end) return "BAD_NUMBER"; }
        if(!field_valid(v,f)) return "OUT_OF_RANGE";
        *(float *)((unsigned char *)&draft+f->offset)=v/f->scale; return NULL;
    }
    return "UNKNOWN_FIELD";
}
const char *app_config_defaults(app_config_source_t source) {
    const char *e=editable(source); if(e) return e;
    draft=*app_balance_defaults(); return NULL;
}
static const char *storage_error(app_storage_result_t r) {
    return r==APP_STORAGE_OK ? NULL : r==APP_STORAGE_BUSY ? "BUSY_STOP_ACK_REQUIRED" : r==APP_STORAGE_INVALID ? "INVALID_SLOT_OR_CONFIG" : "FLASH_IO_ERROR";
}
const char *app_config_publish(const app_balance_tuning_t *c) {
    const char *e=app_config_validate(c); if(e) return e;
    return storage_error(app_storage_commit_current(c));
}
const char *app_config_apply(app_config_source_t source) {
    const char *e=editable(source); if(e) return e;
    e=app_config_publish(&draft); if(!e) owner=CONFIG_NONE; return e;
}
const char *app_config_cancel(app_config_source_t source) {
    if(owner && owner!=source) return "DRAFT_CONFLICT";
    owner=CONFIG_NONE; return NULL;
}
const char *app_config_load(unsigned slot) {
    if(slot==0 || slot>=APP_STORAGE_SLOTS) return "BAD_SLOT";
    if(owner) return "DRAFT_CONFLICT";
    app_balance_tuning_t saved; if(!app_storage_read_slot(slot,&saved)) return "EMPTY_SLOT";
    return app_config_publish(&saved);
}
const char *app_config_save(unsigned slot) {
    if(slot==0 || slot>=APP_STORAGE_SLOTS) return "BAD_SLOT";
    app_balance_tuning_t c=*app_balance_current_tuning();
    app_storage_result_t r=app_storage_save(slot,&c);
    return storage_error(r);
}
const char *app_config_quick(const char *field,const char *value) {
    const char *e=app_config_begin(CONFIG_SERIAL); if(e) return e;
    e=app_config_set(CONFIG_SERIAL,field,value);
    if(!e) e=app_config_apply(CONFIG_SERIAL);
    /* A failed Flash commit is retryable with param apply/cancel. */
    if(e && strcmp(e,"FLASH_IO_ERROR")) (void)app_config_cancel(CONFIG_SERIAL);
    return e;
}
int app_config_format(const app_balance_tuning_t *c,uint32_t revision,unsigned row,char *out,size_t size) {
    int n;
    if(row==0) n=snprintf(out,size,"# config version=%u revision=%lu id=%08lx fields=%u pid_d=error_v1 slow=selected_reference_v2 observer=" APP_OBSERVER_ALGORITHM " momentum=" APP_MOMENTUM_ALGORITHM " lqr=" APP_LQR_ALGORITHM "\r\n",APP_CONFIG_VERSION,(unsigned long)revision,(unsigned long)app_config_id(c),APP_CONFIG_FIELD_COUNT);
    else if(row<=APP_CONFIG_FIELD_COUNT) {
        uint32_t bits; memcpy(&bits,(const unsigned char *)c+app_config_fields[row-1].offset,4);
        n=snprintf(out,size,"# cfg %s=%.9g bits=%08lx\r\n",app_config_fields[row-1].name,(double)app_config_value(c,row-1),(unsigned long)bits);
    }
    else return 0;
    return n<0 || (size_t)n>=size ? -1 : n;
}
bool app_reference_manager_supported(void) { return APP_SLOW_REFERENCE_ENABLE!=0; }

#include "control.h"
#include "board_config.h"
#include "motor.h"
#include "encoder.h"

/*-------------------------------------------------------------------------------------------------------------------
 * tuning constants (all integer, no float in the ISR)
 *   CTRL_FF_*     feed forward : pwm = speed * FF_NUM / FF_DEN
 *   pid kp/ki/kd  Q4 scaled    : real gain = value / 16
 *   CTRL_*_STEER  steer = deviation_px * NUM / DEN   (deviation + = road on the right)
 *------------------------------------------------------------------------------------------------------------------*/
#define CTRL_FF_NUM         50
#define CTRL_FF_DEN         1
#define CTRL_SPD_MAX        150         /* counts per 10 ms */

#define CTRL_STEER_NUM      3
#define CTRL_STEER_DEN      2
#define CTRL_STEER_MAX      60

#define CTRL_STALL_TICKS    60          /* 60 x 10 ms = 600 ms */
#define CTRL_STALL_SPEED    4

typedef struct
{
    int16 kp, ki, kd;
    int32 e1, e2;
    int32 out;
}pid_struct;

static pid_struct pid_l;
static pid_struct pid_r;

static int32 enc_last_l = 0;
static int32 enc_last_r = 0;
static int16 spd_meas_l = 0;
static int16 spd_meas_r = 0;
static int16 tgt_l = 0;
static int16 tgt_r = 0;
static int16 out_l = 0;
static int16 out_r = 0;
static int16 ctrl_base = 0;
static int16 ctrl_steer = 0;
static uint8 ctrl_run = 0;
static uint8 ctrl_fault = 0;
static uint16 stall_cnt = 0;

static int16 limit16(int32 v, int16 lim)
{
    if(v >  lim) { return  lim; }
    if(v < -lim) { return -lim; }
    return (int16)v;
}

static void pid_reset(pid_struct *p)
{
    p->e1 = 0;
    p->e2 = 0;
    p->out = 0;
}

static void pid_step(pid_struct *p, int16 target, int16 actual)
{
    int32 e = (int32)target - (int32)actual;
    int32 d = (p->kp * (e - p->e1) + p->ki * e + p->kd * (e - 2 * p->e1 + p->e2)) / 16;

    p->out += d;
    if(p->out > 10000)  { p->out = 10000;  }
    if(p->out < -10000) { p->out = -10000; }
    p->e2 = p->e1;
    p->e1 = e;
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   init encoder, motor and the 10 ms PIT
 *------------------------------------------------------------------------------------------------------------------*/
void control_init(void)
{
    encoder_init();
    motor_init();

    pid_l.kp = 40;  pid_l.ki = 6;  pid_l.kd = 0;
    pid_r.kp = 40;  pid_r.ki = 6;  pid_r.kd = 0;
    pid_reset(&pid_l);
    pid_reset(&pid_r);

    enc_last_l = encoder_get_left_raw();
    enc_last_r = encoder_get_right_raw();

    ctrl_base  = 0;
    ctrl_steer = 0;
    ctrl_run   = 0;
    ctrl_fault = 0;
    stall_cnt  = 0;
    out_l = out_r = 0;
    motor_stop();

    pit_ms_init(CCU60_CH0, 10);             /* cc60_pit_ch0_isr -> control_tick() */
}

void control_set_base(int16 speed)
{
    ctrl_base = limit16(speed, CTRL_SPD_MAX);
}

void control_set_steer(int16 steer)
{
    int32 st = (int32)steer * CTRL_STEER_NUM / CTRL_STEER_DEN;
    ctrl_steer = limit16(st, CTRL_STEER_MAX);
}

void control_set_run(uint8 run)
{
    if(run)
    {
        ctrl_fault = 0;
        stall_cnt  = 0;
        pid_reset(&pid_l);
        pid_reset(&pid_r);
        ctrl_run = 1;
    }
    else
    {
        ctrl_run = 0;
        out_l = out_r = 0;
        motor_stop();
    }
}

int16 control_get_base(void)     { return ctrl_base;   }
int16 control_get_steer(void)    { return ctrl_steer;  }
int16 control_get_speed_l(void)  { return spd_meas_l;  }
int16 control_get_speed_r(void)  { return spd_meas_r;  }
int16 control_get_out_l(void)    { return out_l;       }
int16 control_get_out_r(void)    { return out_r;       }
uint8 control_get_run(void)      { return ctrl_run;    }
uint8 control_get_fault(void)    { return ctrl_fault;  }

/*-------------------------------------------------------------------------------------------------------------------
 * brief   10 ms control tick, called from the PIT interrupt
 *------------------------------------------------------------------------------------------------------------------*/
void control_tick(void)
{
    int32 now_l, now_r;

    now_l = encoder_get_left_raw();
    now_r = encoder_get_right_raw();

    spd_meas_l = (int16)(now_l - enc_last_l);
    spd_meas_r = (int16)(now_r - enc_last_r);

    enc_last_l = now_l;
    enc_last_r = now_r;

    if(0 == ctrl_run)
    {
        control_set_run(0);
        return;
    }

    /* differential steering: positive steer = road turns right */
    tgt_l = limit16((int32)ctrl_base + ctrl_steer, CTRL_SPD_MAX);
    tgt_r = limit16((int32)ctrl_base - ctrl_steer, CTRL_SPD_MAX);

    pid_step(&pid_l, tgt_l, spd_meas_l);
    pid_step(&pid_r, tgt_r, spd_meas_r);

    out_l = limit16((int32)tgt_l * CTRL_FF_NUM / CTRL_FF_DEN + pid_l.out, 10000);
    out_r = limit16((int32)tgt_r * CTRL_FF_NUM / CTRL_FF_DEN + pid_r.out, 10000);

    motor_set(out_l, out_r);

    /* stall / encoder protection: commanded to run but nothing is moving */
    if((ctrl_base > CTRL_STALL_SPEED) &&
       (((spd_meas_l < 0) ? -spd_meas_l : spd_meas_l) < CTRL_STALL_SPEED) &&
       (((spd_meas_r < 0) ? -spd_meas_r : spd_meas_r) < CTRL_STALL_SPEED))
    {
        stall_cnt ++;
        if(stall_cnt > CTRL_STALL_TICKS)
        {
            ctrl_fault = 1;
            ctrl_run   = 0;
            out_l = out_r = 0;
            motor_stop();
        }
    }
    else
    {
        stall_cnt = 0;
    }
}

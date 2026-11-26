#include "code/control.h"

volatile uint32 system_tick_ms;
static int16 encoder_delta[2];
static int32 encoder_total[2];
static uint32 interrupt_disable_count;

void interrupt_global_disable(void) { interrupt_disable_count++; }
void interrupt_global_enable(uint8 enable) { (void)enable; }
void motor_encoder_init(void) {}
void motor_set_duty(int motor, int16 duty) { (void)motor; (void)duty; }
void motor_stop(int motor) { (void)motor; }
void motor_brake(int motor) { (void)motor; }
void encoder_update(void) {}
int16 encoder_get_delta(int motor) { return encoder_delta[motor]; }
int32 encoder_get_total(int motor) { return encoder_total[motor]; }

uint8 track_lookahead_row = TRACK_LOOKAHEAD_ROW;
uint8 track_path_state = TRACK_PATH_LOST;
uint8 track_path_confidence = 0;
uint32 track_path_hold_ms;
uint32 track_frame_stamp_ms;
uint8 track_whiteout_rows;
int16 track_dev;
int16 track_trend;

void track_set_lookahead(uint8 row) { track_lookahead_row = row; }

static void set_track(uint8 state, uint8 confidence, int16 dev, int16 trend,
                      uint32 hold_ms, uint8 white_rows, uint32 now_ms)
{
    track_path_state = state;
    track_path_confidence = confidence;
    track_dev = dev;
    track_trend = trend;
    track_path_hold_ms = hold_ms;
    track_whiteout_rows = white_rows;
    track_frame_stamp_ms = now_ms;
}

static void frame(uint8 state, uint8 confidence, int16 dev, int16 trend,
                  uint32 hold_ms, uint8 white_rows, uint32 now_ms)
{
    system_tick_ms = now_ms;
    set_track(state, confidence, dev, trend, hold_ms, white_rows, now_ms);
    control_notify_frame();
    control_vision_update();
    control_task();
    printf("t=%lu state=%u dev=%d trend=%d turn=%d base=%d out=%d target=%d/%d duty=%d/%d dt=%lu logs=%u\n",
           (unsigned long)now_ms, (unsigned)control_get_state(),
           (int)dev, (int)trend, (int)control_get_turn_milli(),
           (int)control_get_base(), (int)control_get_base_out(),
           (int)control_get_target_l_x10(), (int)control_get_target_r_x10(),
           (int)control_get_duty_l(), (int)control_get_duty_r(),
           (unsigned long)control_get_frame_dt_ms(), (unsigned)control_log_count());
}

int main(void)
{
    control_init();
    control_set_base_cmd(CTRL_BASE_DEFAULT);
    set_track(TRACK_PATH_NORMAL, 100, 0, 0, 0, 0, 0);
    control_notify_frame();
    control_start();
    printf("start=%u base_cmd=%d\n", (unsigned)control_get_state(), (int)control_get_base_cmd());

    frame(TRACK_PATH_NORMAL, 100, 10, 10, 0, 0, 0);
    frame(TRACK_PATH_NORMAL, 100, -30, -20, 0, 0, 20);
    frame(TRACK_PATH_HOLD, 50, -30, -20, 40, 20, 40);
    frame(TRACK_PATH_LOST, 0, 0, 0, 0, 75, 60);
    frame(TRACK_PATH_RECOVERY, 60, 5, 4, 0, 0, 80);
    frame(TRACK_PATH_NORMAL, 100, 5, 4, 0, 0, 100);
#ifdef CONTROL_TEST_NEW
    if(interrupt_disable_count < 6U)
    {
        fprintf(stderr, "vision commits did not use critical sections\n");
        return 1;
    }
#endif
    control_stop();
    control_log_dump();
    return 0;
}

#ifndef __PID_H_
#define __PID_H_
#include "my_headfiles.h"

typedef struct {
    float kp;
    float ki;
    float kd;
    // float last_interator;
    float last_derivative;
    float integrator;
    float last_err;
    float max_interator;
    float out;
    float out_max;
}PID_STRUCT;
extern float jishu;
extern PID_STRUCT l_motor_s_cir;
extern PID_STRUCT r_motor_s_cir;
extern PID_STRUCT veer_cir;
extern PID_STRUCT average_motor;
extern PID_STRUCT CHASU;
extern PID_STRUCT Groy;
extern PID_STRUCT Juli;

extern float xishu;
extern float kd_ma;
extern PID_STRUCT l_motor_s_cir_fast;
extern PID_STRUCT r_motor_s_cir_fast;
extern PID_STRUCT l_temp;
extern PID_STRUCT r_temp;
extern float veer_cirkp;
extern float veer_cirkd;
extern float veer_xianfu;

extern float huan_kp;
extern float huan_kd;

extern float groy_k_p;
extern float groy_k_d;
extern float groy_xianfu;
extern float huan_groy_kp;
extern float huan_groy_kd;
extern float l_motor_s_cir_kp;
extern float l_motor_s_cir_ki;

extern float r_motor_s_cir_kp;
extern float r_motor_s_cir_ki;
extern float jiasu_l_motor_kp;
extern float jiasu_l_motor_ki;

extern float jiasu_r_motor_kp;
extern float jiasu_r_motor_ki;
void pid_init(void );
float pid_inc_ctrl(PID_STRUCT *pid,float target,float current);
float pid_loc_ctrl_dynamic(PID_STRUCT *pid, float target, float current);
float pid_loc_ctrl(PID_STRUCT *pid, float target, float current);

#endif


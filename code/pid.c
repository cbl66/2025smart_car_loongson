#include "pid.h"
#include "ladrc.h"
#include "math.h"


float xishu=750;
float jishu=1.5;
PID_STRUCT l_motor_s_cir={0};
PID_STRUCT r_motor_s_cir={0};
PID_STRUCT veer_cir={0};
PID_STRUCT average_motor={0};
PID_STRUCT CHASU={0};
PID_STRUCT Groy={0};
PID_STRUCT Juli={0};
PID_STRUCT l_motor_s_cir_fast={0};
PID_STRUCT r_motor_s_cir_fast={0};

PID_STRUCT l_temp={0};
PID_STRUCT r_temp={0};

float veer_cirkp=40.0;
float veer_cirkd=350;
float veer_xianfu=560;

float huan_kp=87.0;
float huan_kd=50.0;

float groy_k_p=0.11;
float groy_k_d=0.07;
float groy_xianfu=40;

float huan_groy_kp=0.105;
float huan_groy_kd=0.05;

float l_motor_s_cir_kp= 110;
float l_motor_s_cir_ki= 11.0;

float r_motor_s_cir_kp= 110;
float r_motor_s_cir_ki= 11.1;
float jiasu_l_motor_kp=120;
float jiasu_l_motor_ki=12.0;

float jiasu_r_motor_kp=120;
float jiasu_r_motor_ki=12.0;

float motor_kp=10;
float kd_ma=40;

float xianfu(float num,float max,float min)
{
    if(num>max)return max;
    else if (num<min)
        return min;
    return num;
}

float pid_loc_ctrl(PID_STRUCT *pid, float  target, float current)
{
    float jud_kd=0;
    float error =target-current;
    pid->integrator+=error;
    pid->integrator= xianfu(pid->integrator, pid->max_interator, -pid->max_interator);//积分限幅
    /*
if(fabs(current)>=6)jud_kd=6;
else jud_kd=fabs(current);
    pid->kd=kd_ma/(1+jud_kd);
    */
//    if (fabsf(current)<1)
//    {
//        pid->out= pid->kp * error + pid->ki *pid->integrator+pid->kd*(error-pid->last_err);
//
//    } else
//    {
//
//    }
    jud_kd=error-pid->last_err;
   // jud_kd= func_limit_ab(jud_kd,-0.2,0.2);
    //pid->kd=kd_ma/(1+0.4*fabs(current));
//    if (fabs(current)<=1)
//    {
//        pid->out=  pid->kp* error + pid->ki *pid->integrator+pid->kd*jud_kd;
//
//    } else
    pid->out= pid->kp * error + pid->ki *pid->integrator+pid->kd*jud_kd;

    pid->out= xianfu(pid->out,pid->out_max,-pid->out_max);//输出限幅
    pid->last_err=error;

    return pid->out;


}

float pid_loc_ctrl_dynamic(PID_STRUCT *pid, float target, float current)
{


    float error =target-current;
    pid->integrator+=error;
    pid->integrator= xianfu(pid->integrator, pid->max_interator, -pid->max_interator);//积分限幅
    pid->kp=fabsf(error)*(xishu/400)+jishu;
   // if( pid->kp>25) pid->kp=25;
  /*  if (fabsf(error)<1)
    {
        pid->kd=3;

    }
    else
        pid->kd=6;*/
    pid->kd=kd_ma;//  /(1+1.5*fabsf(error)/12)


    pid->out= pid->kp * error + pid->ki *pid->integrator+pid->kd*(error-pid->last_err);

    //pid->out= pid->kp * error + pid->ki *pid->integrator+pid->kd*(error-pid->last_err);
    pid->out= xianfu(pid->out,pid->out_max,-pid->out_max);//输出限幅
    pid->last_err=error;

    return pid->out;


}
float pid_inc_ctrl(PID_STRUCT *pid,float target,float current)
{
    if (pid->kp<0)pid->kp=0;
    if (pid->ki<0)pid->ki=0;
    if (pid->kd<0)pid->kd=0;
    float error=target-current;


    pid->out+=pid->kp*(error-pid->last_err)+
            pid->ki*error+
            pid->kd*((error-pid->last_err)-pid->last_derivative);


    pid->out= xianfu(pid->out, pid->out_max, -pid->out_max);

    pid->last_derivative=error-pid->last_err;
    pid->last_err=error;
    return pid->out;
}



void pid_init(void )
{

    LADRC_Init(&Rightladrc__inc);
    LADRC_Init(&Leftladrc__inc);
    //shiji_juli=0;


    l_motor_s_cir.out_max=MAX_DUTY;//左轮减速pid
    l_motor_s_cir.kp= 110;
    l_motor_s_cir.ki=11.0;
    l_motor_s_cir.kd=0;
    l_motor_s_cir.last_derivative=0;
    l_motor_s_cir.last_err=0;


    l_motor_s_cir_fast.out_max=MAX_DUTY;
    l_motor_s_cir_fast.kp=60;;
    l_motor_s_cir_fast.ki=6;
    l_motor_s_cir_fast.kd=0;
    l_motor_s_cir_fast.last_derivative=0;
    l_motor_s_cir_fast.last_err=0;

    r_motor_s_cir.out_max=MAX_DUTY;//右轮减速PID
    r_motor_s_cir.kp=110;;
    r_motor_s_cir.ki=11.1;
    r_motor_s_cir.kd=0;
    r_motor_s_cir.last_derivative=0;
    r_motor_s_cir.last_err=0;


    r_motor_s_cir_fast.out_max=MAX_DUTY;
    r_motor_s_cir_fast.kp=60;
    r_motor_s_cir_fast.ki=6;
    r_motor_s_cir_fast.kd=0;
    r_motor_s_cir_fast.last_derivative=0;
    r_motor_s_cir_fast.last_err=0;

    average_motor.out_max=MAX_DUTY;
    average_motor.kp=motor_kp;
    average_motor.ki=(float )3.2;
    average_motor.kd=0;
    average_motor.last_derivative=0;
    average_motor.last_err=0;

    CHASU.out_max=MAX_DUTY;
    CHASU.kp=55;
    CHASU.ki=0;
    CHASU.kd=55*0.07;
    CHASU.last_derivative=0;
    CHASU.last_err=0;


    veer_cir.kp=41.0;
    veer_cir.ki=0;
    veer_cir.kd=350;
   // veer_cir.yizhi_xishu=0;
    //veer_cir.yizhi_changshu=0;
    veer_cir.integrator=0;
    veer_cir.last_err=0;
    veer_cir.max_interator=50;
    veer_cir.out_max= 560;

   Groy.out_max=100;
   Groy.kp=0.24;
   Groy.ki=0;
   Groy.kd=0.05;
   Groy.last_derivative=0;
   Groy.last_err=0;

     Juli.out_max=50;
     Juli.kp=3;
     Juli.ki=0;
     Juli.kd=15;
     Juli.last_derivative=0;
     Juli.last_err=0;

   l_temp.out_max=MAX_DUTY;
   l_temp.last_err=0;
   l_temp.last_derivative=0;
   l_temp.kp=10;
   l_temp.ki=0.73;
   l_temp.kd=0;




   r_temp.out_max=MAX_DUTY;
   r_temp.last_err=0;
   r_temp.last_derivative=0;
    r_temp.kp=10;
    r_temp.ki=0.73;
    r_temp.kd=0;

}


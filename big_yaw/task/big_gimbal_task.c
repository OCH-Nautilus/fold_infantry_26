#include "big_gimbal_task.h"
#include "cmsis_os.h"
#include "pid.h"
#include "config.h"
#include "ins_task.h"
#include "lowpass.h"
#include "chassis_task.h"
#include "bsp_transmit.h"
#include "CAN_receive.h"
#include "SMC.h"
GIMBAL_t GIMBAL;
Modeling_Parameters_t Modeling_Parameters_yaw;

float target_speed=0;
first_order_filter_type_t  yaw_lowpass_key;


// 无视觉
pid_type_def pid_big_yaw_angle;
pid_type_def pid_big_yaw_speed;
FTSMC_struct_t FTSMC_big_yaw;
// 折叠

pid_type_def pid_big_yaw_angle_fold;
pid_type_def pid_big_yaw_speed_fold;
//掉头
pid_type_def pid_big_yaw_angle_dt;
pid_type_def pid_big_yaw_speed_dt;


// 自瞄装甲板
pid_type_def pid_big_yaw_vision_armor_angle;
pid_type_def pid_big_yaw_vision_armor_speed;

// 打符

pid_type_def pid_big_yaw_vision_buff_angle;
pid_type_def pid_big_yaw_vision_buff_speed;

float low_pass_yaw_key_num[1] = {LowPass_YAW_KEY_NUM};
float low_pass_pitch_key_num[1] = {LowPass_PITCH_KEY_NUM};

void gimbal_task(void const * argument)
{
  /* USER CODE BEGIN gimbal_task */
	 
  gimbal_init();
 vTaskDelay(10);
  /* Infinite loop */
  for(;;)
  {
	switch (USART_Rx_data.mode.bits.controls_mode)
	{
	case CONTROL_RC_CTRL:
		gimbal_mode_rc_ctrl();
		break;
	case CONTROL_KEYBOARD_CTRL:
	gimbal_mode_key_ctrl();
		break;
	default:
		break;
	}
	//big_yaw_cooperate();
	gimbal_pid_calc();
	GIMBAL.last_mode =USART_Rx_data.mode.bits.gimbal_mode;
    vTaskDelay(1);
  }
  /* USER CODE END gimbal_task */
}
void gimbal_init()
{
	USART_Rx_data.mode.bits.gimbal_mode=GIMBAL_IDLE;
	GIMBAL.PT_flag = 0;
	GIMBAL.last_mode =GIMBAL_IDLE;
	GIMBAL.IF_DT_OVER=1;
	GIMBAL.IF_FOLD_OVER=1;
	GIMBAL.angle_limit_flag=0;
	first_order_filter_init(&yaw_lowpass_key, LowPass_YAW_KEY_TIME, low_pass_yaw_key_num);


	// 无视觉(正常模式)
	PID_init(&pid_big_yaw_angle,PID_BIG_YAW_ANGLE_MODE,PID_BIG_YAW_ANGLE_KP,PID_BIG_YAW_ANGLE_KI,PID_BIG_YAW_ANGLE_KD,PID_BIG_YAW_ANGLE_IMAX_OUT,PID_BIG_YAW_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_speed,PID_BIG_YAW_SPEED_MODE,PID_BIG_YAW_SPEED_KP,PID_BIG_YAW_SPEED_KI,PID_BIG_YAW_SPEED_KD,PID_BIG_YAW_SPEED_IMAX_OUT,PID_BIG_YAW_SPEED_MAX_OUT);
	FTSMC_init(&FTSMC_big_yaw,  //结构体               Y1 > Y2 , 1 < Y2 < 2
						70,//float A,            //大误差收敛速度        
						1,//float B,            //小误差收敛速度        
						1.5f,//float Y1,           //大误差非线性强度          
						1.3f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
						7000.0f,//float K1,           //抗扰动能力    
						120000,//float K2,           //趋近速度/平滑性       
						0.0001f,//float phi,          //饱和函数厚度
						7.0f,//输入限幅
						0.001f,//误差下限
						0.0000522f,//惯量
						0.001f,
						0,
						0);//运行时间间隔
						
	
	//折叠模式
	PID_init(&pid_big_yaw_angle_fold,PID_BIG_YAW_FOLD_ANGLE_MODE,PID_BIG_YAW_FOLD_ANGLE_KP,PID_BIG_YAW_FOLD_ANGLE_KI,PID_BIG_YAW_FOLD_ANGLE_KD,PID_BIG_YAW_FOLD_ANGLE_IMAX_OUT,PID_BIG_YAW_FOLD_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_speed_fold,PID_BIG_YAW_FOLD_SPEED_MODE,PID_BIG_YAW_FOLD_SPEED_KP,PID_BIG_YAW_FOLD_SPEED_KI,PID_BIG_YAW_FOLD_SPEED_KD,PID_BIG_YAW_FOLD_SPEED_IMAX_OUT,PID_BIG_YAW_FOLD_SPEED_MAX_OUT);
	// 装甲板
	PID_init(&pid_big_yaw_vision_armor_angle, PID_BIG_YAW_VISION_ARMOR_ANGLE_MODE, PID_BIG_YAW_VISION_ARMOR_ANGLE_KP, PID_BIG_YAW_VISION_ARMOR_ANGLE_KI, PID_BIG_YAW_VISION_ARMOR_ANGLE_KD, PID_BIG_YAW_VISION_ARMOR_ANGLE_IMAX_OUT, PID_BIG_YAW_VISION_ARMOR_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_vision_armor_speed, PID_BIG_YAW_VISION_ARMOR_SPEED_MODE, PID_BIG_YAW_VISION_ARMOR_SPEED_KP, PID_BIG_YAW_VISION_ARMOR_SPEED_KI, PID_BIG_YAW_VISION_ARMOR_SPEED_KD, PID_BIG_YAW_VISION_ARMOR_SPEED_IMAX_OUT, PID_BIG_YAW_VISION_ARMOR_SPEED_MAX_OUT);
	// buff
	PID_init(&pid_big_yaw_vision_buff_angle,PID_BIG_YAW_VISION_BUFF_ANGLE_MODE,PID_BIG_YAW_VISION_BUFF_ANGLE_KP,PID_BIG_YAW_VISION_BUFF_ANGLE_KI,PID_BIG_YAW_VISION_BUFF_ANGLE_KD,PID_BIG_YAW_VISION_BUFF_ANGLE_IMAX_OUT,PID_BIG_YAW_VISION_BUFF_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_vision_buff_speed,PID_BIG_YAW_VISION_BUFF_SPEED_MODE,PID_BIG_YAW_VISION_BUFF_SPEED_KP,PID_BIG_YAW_VISION_BUFF_SPEED_KI,PID_BIG_YAW_VISION_BUFF_SPEED_KD,PID_BIG_YAW_VISION_BUFF_SPEED_IMAX_OUT,PID_BIG_YAW_VISION_BUFF_SPEED_MAX_OUT);
}

/**
 * @brief 云台pid计算
 * @note
 * @param
 */float err_yaw=0;
void gimbal_pid_calc()
{ 
    float yaw_error;  // 存储最短路径误差
    // 提前计算最短路径误差（所有模式共用）
    yaw_error = shortestAngleDiff(INS.Yaw, GIMBAL.big_yaw_target);
     
    
    switch(USART_Rx_data.mode.bits.gimbal_mode)
    {
        case GIMBAL_NORMAL:           
						PID_calc(&pid_big_yaw_angle, 0, yaw_error);//与fold不同应该是因为这里的error是目标角度的取反，最后算出来的out就是一样的，要改成和fold一样的就改成GIMBAL.big_yaw_target=INS.Yaw+GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.01f;
						if(USART_Rx_data.flag.bits.rotate_direction==1&&USART_Rx_data.mode.bits.chassis_mode == CHASSIS_TOP)
							GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_speed, -INS.Gyro[2], pid_big_yaw_angle.out)+1.3f;
						if(USART_Rx_data.flag.bits.rotate_direction==0&&USART_Rx_data.mode.bits.chassis_mode == CHASSIS_TOP)
							GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_speed, -INS.Gyro[2], pid_big_yaw_angle.out)-1.3f;
						else
							GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_speed, -INS.Gyro[2], pid_big_yaw_angle.out);	
							
//	GIMBAL.big_yaw_output = -PID_calc(&pid_big_yaw_speed, INS.Gyro[2], target_speed);	
//				GIMBAL.big_yaw_output=-FTSMC_calc(&FTSMC_big_yaw,INS.Gyro[2]*0.01745f,yaw_error*0.01745f,0);
				err_yaw=yaw_error;
        break;
            
        case GIMBAL_FOLD:
            PID_calc(&pid_big_yaw_angle_fold, 0, yaw_error);
            GIMBAL.big_yaw_output = -PID_calc(&pid_big_yaw_speed_fold, INS.Gyro[2], pid_big_yaw_angle_fold.out)+CHASSIS.Vz/2000;
        break;
            
        case GIMBAL_VISION:
            switch(USART_Rx_data.mode.bits.vision_mode)
            {
                case VISION_ARMOR:
                    PID_calc(&pid_big_yaw_vision_armor_angle, 0, yaw_error);
										if(USART_Rx_data.flag.bits.rotate_direction==1&&USART_Rx_data.mode.bits.chassis_mode == CHASSIS_TOP)
											GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_vision_armor_speed, -INS.Gyro[2], pid_big_yaw_vision_armor_angle.out)+1.5f;
										if(USART_Rx_data.flag.bits.rotate_direction==0&&USART_Rx_data.mode.bits.chassis_mode == CHASSIS_TOP)
											GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_vision_armor_speed, -INS.Gyro[2], pid_big_yaw_vision_armor_angle.out)-1.5f;
										else
											GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_vision_armor_speed, -INS.Gyro[2], pid_big_yaw_vision_armor_angle.out);
                    break;
                    
                case VISION_SMALL_BUFF:
                    PID_calc(&pid_big_yaw_vision_buff_angle, 0, yaw_error);
                    GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_vision_buff_speed, -INS.Gyro[2], pid_big_yaw_vision_buff_angle.out);
                    break;
                    
                case VISION_BIG_BUFF:
                    PID_calc(&pid_big_yaw_vision_buff_angle, 0, yaw_error);
                    GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_vision_buff_speed, -INS.Gyro[2], pid_big_yaw_vision_buff_angle.out);
                    break;
                    
                case VISION_CLOSE:
                    PID_calc(&pid_big_yaw_angle, 0, yaw_error);
                    GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_speed, -INS.Gyro[2], pid_big_yaw_angle.out);
                    break;
                    
                default:
                    PID_calc(&pid_big_yaw_angle, 0, yaw_error);
                    GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_speed, -INS.Gyro[2], pid_big_yaw_angle.out);
                    break;
            }
            break;
		case GIMBAL_IDLE:
			GIMBAL.big_yaw_output=0;
		break;
		default:

		break;
	}


}
/**********************************遥控器控制云台***********************************/
/**
 * @brief gimbal_mode_rc_ctrl
 * @note
 * @param
 */
void gimbal_mode_rc_ctrl()
{
	switch (USART_Rx_data.mode.bits.gimbal_mode)
	{
	case GIMBAL_IDLE:
		gimbal_mode_rc_idle();
		break;
	case GIMBAL_NORMAL:
		gimbal_mode_rc_normal();
		break;
	case GIMBAL_VISION:
		gimbal_mode_rc_vision();
		break;
	case GIMBAL_FOLD:
		gimbal_mode_rc_fold();
		break;
	default:
		
		break;
	}
}

void gimbal_mode_rc_idle()
{
	GIMBAL.big_yaw_target = INS.Yaw;
}



void gimbal_mode_rc_normal()
{	
	float temp_pos=USART_Rx_data.small_yaw_pos-FOLD_SMALL_YAW_ANGLE;
	if(temp_pos>3.14f)
		temp_pos-=6.28f;
	if(temp_pos<-3.14f)
		temp_pos+=6.28f;
	
	GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/4.0f)*2.1f;
//	if(big_yaw.ERR==1)//&&GIMBAL.big_yaw_control_flag
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.8f;
	
	if(fabs(temp_pos)<0.175f)
		GIMBAL.ratio_yaw =0;
	GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*1.5f;
	
	GIMBAL.big_yaw_target=zero_180(GIMBAL.big_yaw_target);
	
}

void gimbal_mode_rc_vision()
{
	float temp_pos=USART_Rx_data.small_yaw_pos-FOLD_SMALL_YAW_ANGLE;
	if(temp_pos>3.14f)
		temp_pos-=6.28f;
	if(temp_pos<-3.14f)
		temp_pos+=6.28f;
	//大yaw控制逻辑
	
	GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/4.0f)*2.0f;
//	if(GIMBAL.big_yaw_control_flag==1)
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.5f;
//	else 
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.1f;
	
	if(fabs(temp_pos)<0.17f)
		GIMBAL.ratio_yaw =0;
	else if(fabs(temp_pos)<0.17f)
		GIMBAL.ratio_yaw =GIMBAL.ratio_yaw/2.0f;
	
	GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*3.0f;
	
	
//	if(USART_Rx_data.mode.bits.chassis_mode==CHASSIS_TOP)
//	{
//		GIMBAL.ratio_yaw = zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f));
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.005f;
//	}
//	else if(USART_Rx_data.mode.bits.chassis_mode==CHASSIS_FOLLOW)
//	{
//		GIMBAL.ratio_yaw = zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f));
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.005f;
//	}
//	else
//	{
//		GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/2);
//		if(big_yaw.ERR==1)
//			GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.5f;
//	}
	
	GIMBAL.big_yaw_target=zero_180(GIMBAL.big_yaw_target);
}

void gimbal_mode_rc_fold()
{	
	GIMBAL.big_yaw_target-= USART_Rx_data.rc_ctrl_l_vx * SENSITIVITY_YAW_RC;                                 
	GIMBAL.big_yaw_target=zero_180(GIMBAL.big_yaw_target);
}

/**********************************键鼠控制云台***********************************/
/**
 * @brief gimbal_mode_key_ctrl
 * @note
 * @param
 */
void gimbal_mode_key_ctrl()
{
	switch (USART_Rx_data.mode.bits.gimbal_mode)
	{
	case GIMBAL_IDLE:
		gimbal_mode_key_idle();
		break;
	case GIMBAL_NORMAL:
		gimbal_mode_key_normal();
		break;
	case GIMBAL_VISION:
		gimbal_mode_key_vision();
		break;
		case GIMBAL_FOLD:
		gimbal_mode_key_fold();
		break;
	default:
		gimbal_mode_key_idle();
		break;
	}
}

void gimbal_mode_key_idle()
{
	GIMBAL.big_yaw_target = INS.Yaw;
}
int a111=0;

void gimbal_mode_key_normal()
{
	float temp_pos=USART_Rx_data.small_yaw_pos-FOLD_SMALL_YAW_ANGLE;
	if(temp_pos>3.14f)
		temp_pos-=6.28f;
	if(temp_pos<-3.14f)
		temp_pos+=6.28f;
//	GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/2.5f);
//	GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*1.0f;
	
	GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/4.0f)*1.5f;
	
	if(fabs(temp_pos)<0.175f)
		GIMBAL.ratio_yaw =0;
	GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*3.0f;
		
//	if(big_yaw.ERR==1)
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.8f;
	
	
//	if(USART_Rx_data.mode.bits.chassis_mode==CHASSIS_TOP)
//	{
//		GIMBAL.ratio_yaw = zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f));
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.01f;
//	}
//	else if(USART_Rx_data.mode.bits.chassis_mode==CHASSIS_FOLLOW)
//	{
//		GIMBAL.ratio_yaw = zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f));
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.01f;
//	}
//	else
//	{
//		GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/2);
//		if(big_yaw.ERR==1)
//			GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.5f;
//	}
		turn_round();

	GIMBAL.big_yaw_target=zero_180(GIMBAL.big_yaw_target);
}

void gimbal_mode_key_vision()
{
	float temp_pos=USART_Rx_data.small_yaw_pos-FOLD_SMALL_YAW_ANGLE;
	if(temp_pos>3.14f)
		temp_pos-=6.28f;
	if(temp_pos<-3.14f)
		temp_pos+=6.28f;
	
	GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/3.0f)*2.0f;
	//if(big_yaw.ERR==1&&GIMBAL.big_yaw_vision_control_flag==1)
		//GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.5f;
	if(fabs(temp_pos)<0.17f)
		GIMBAL.ratio_yaw =0;
	if(fabs(temp_pos)<0.53f)
		GIMBAL.ratio_yaw =GIMBAL.ratio_yaw/2.0f;
	GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*2.0f;
	
//	if(USART_Rx_data.mode.bits.chassis_mode==CHASSIS_TOP)
//	{
//		GIMBAL.ratio_yaw = zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f));
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.01f;
//	}
//	else if(USART_Rx_data.mode.bits.chassis_mode==CHASSIS_FOLLOW)
//	{
//		GIMBAL.ratio_yaw = zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f));
//		GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.01f;
//	}
//	else
//	{
//		GIMBAL.ratio_yaw = (zero_180((USART_Rx_data.small_yaw_pos/3.14f*180.0f)-(FOLD_SMALL_YAW_ANGLE/3.14f*180.0f)))/(YAW_LIMIT_ANGLE/3.14f*180.0f/2);
//		if(big_yaw.ERR==1)
//			GIMBAL.big_yaw_target=INS.Yaw-GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.5f;
//	}
	
	GIMBAL.big_yaw_target=zero_180(GIMBAL.big_yaw_target);
}

void gimbal_mode_key_fold()
{
	GIMBAL.big_yaw_target-= USART_Rx_data.mouse_vx * SENSITIVITY_YAW_MOUSE;
	
	turn_round();
	GIMBAL.big_yaw_target=zero_180(GIMBAL.big_yaw_target);
}

/*********************************其他功能*****************************************/


uint16_t last_dt_over_flag;
int yuuuuu=0;
void turn_round()
{

	if(last_dt_over_flag==1&&USART_Rx_data.mode.bits.DT_OVER_FLAG==0&&USART_Rx_data.mode.bits.gimbal_mode==GIMBAL_NORMAL)//触发掉头
	{
				CHASSIS.front_set_num ^= 1;
			
	}
	if(last_dt_over_flag==1&&USART_Rx_data.mode.bits.DT_OVER_FLAG==0&&USART_Rx_data.mode.bits.gimbal_mode==GIMBAL_FOLD)//触发掉头
	{
		yuuuuu++;	
		CHASSIS.front_set_num ^= 1;
		GIMBAL.big_yaw_target+=180.0f;
	}
	last_dt_over_flag=USART_Rx_data.mode.bits.DT_OVER_FLAG;
}

int Get_Sign(float a)
{
	int x=(a<0)?(-1):1;
	return x;
}


float tq_limit(float tq)
{
	if(tq>3.0f)
		tq=3.0f;
	if(tq<-3.0f)
		tq=-3.0f;

	return tq;
}
float Modeling_Parameters_cacl(Modeling_Parameters_t Modeling_Parameters)
{
	Modeling_Parameters.target_tq = Modeling_Parameters.Inertia*Modeling_Parameters.target_acc
                                      +Modeling_Parameters.Viscosity_coefficient*Modeling_Parameters.target_vel
                                      //+Modeling_Parameters.Gravity*sin(yaw_vision_set)
                                      +Modeling_Parameters.F_Coulomb*Get_Sign(Modeling_Parameters.target_vel);
	Modeling_Parameters.target_tq = tq_limit(Modeling_Parameters.target_tq);
	
	return Modeling_Parameters.target_tq;
}

/**
 * @brief 过零处理
 * @note  
 * @param
 */
float zero_180(float angle)
{
	if(angle>180.0f)
		angle-=360.0f;
	else if(angle<-180.0f)
			angle+=360.0f;
	
	return angle;
}

float zero_PI(float angle)
{
	if(angle>3.14159f)
		angle-=6.28318f;
	else if(angle<-3.14159f)
			angle+=6.28318f;
	
	return angle;
}

/**
 * @brief 计算最短路径角度差值（针对±180范围）
 * @param current 当前角度 (-180~180)
 * @param target 目标角度 (-180~180)
 * @return 最短路径差值 (-180~180)
 */
float shortestAngleDiff(float current, float target) 
{
    float diff = target - current;
    
    if (diff > 180.0f) 
		{
        diff -= 360.0f;
    } else if (diff < -180.0f) 
		{
        diff += 360.0f;
    }
    
    return diff;
}

/**
 * @brief 大yaw在视觉模式下控制判断
 * @note  大yaw
 * @param
 */
 void big_yaw_vision_control_judge()
 {
	float temp_angle=USART_Rx_data.small_yaw_pos-FOLD_SMALL_YAW_ANGLE;
	 if(temp_angle>3.14f)
		 temp_angle-=6.28f;
	 else if(temp_angle<-3.14f)
		 temp_angle+=6.28f;
	 
		if(fabs(temp_angle)>BIG_YAW_VISION_CONTROL_ANGLE)//如果小yaw相对于大yaw的偏差角度在30度以外，则允许大yaw进行视觉控制	
		{
			GIMBAL.big_yaw_control_flag=1;
		}
		else//不允许大yaw进行视觉控制	
		{
			GIMBAL.big_yaw_control_flag=0;
		}
}

void big_yaw_cooperate()
{
    float small_deg = USART_Rx_data.small_yaw_pos * 57.3f;
    float center_deg = FOLD_SMALL_YAW_ANGLE * 57.3f;

    float err = shortestAngleDiff(small_deg, center_deg);

    float abs_err = fabs(err);
    float sign = (err > 0) ? 1.0f : -1.0f;

    float target_w = 0;

    // ===== 1. 三段控制 =====
    if (abs_err < 5.0f)
    {
        target_w = 0;
    }
    else if (abs_err < 15.0f)
    {
        float k = (abs_err - 2.0f) / (15.0f - 2.0f);
        target_w = sign * k * k * 1.0f;
    }
    else
    {
        target_w = sign * 1.0f;
    }

    // ===== 2. 视觉优先 =====
    if (USART_Rx_data.mode.bits.vision_mode != VISION_CLOSE)
    {
        target_w *= 0.3f;

        if (abs_err > 30.0f)
        {
            target_w = sign * 5.0f;
        }
    }

    // ===== 3. 底盘补偿 =====
    if (USART_Rx_data.mode.bits.chassis_mode == CHASSIS_TOP)
    {
       
    }
		target_w -= 0.2f * INS.Gyro[2];
		// ===== 4. 限幅 =====
		if (target_w > 6.0f) target_w = 6.0f;
		if (target_w < -6.0f) target_w = -6.0f;
    // ===== 5. 积分 =====
    GIMBAL.big_yaw_target += target_w * 0.001f;
    GIMBAL.big_yaw_target = zero_180(GIMBAL.big_yaw_target);
		
		GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_speed, INS.Gyro[2], target_w);	
}


#include "User_Task.h"
#include "Drv_RcIn.h"
#include "LX_FC_Fun.h"
#include "Mahony.h"
#include "send_uart.h"

#define Vxy_Limit 15.0f
#define Hight_18dm  180
#define Hight_17dm  170
u8 MY_Pos_data[2];
u16 W_time_cnt;
u16 x,y;

u8 W_step;
static u16 home_pose_xy[2];
static s16 work_pos_xy[12][2]={{35,-35},{320,-35},{320,-80},{35,-80},{35,-160},{320,-160},{320,-240},{35,-240},{35,-320},{320,-320},{320,-400},{35,-400}};
void UserTask_OneKeyCmd(void)
{
		MY_Pos_data[0] = (base_link.pose_x_cm-work_pos_xy[0][0]) /10; //0 48
		MY_Pos_data[1] = (base_link.pose_y_cm-work_pos_xy[0][1]) /10; //0 40
    //////////////////////////////////////////////////////////////////////
    //一键起飞/降落例程
    //////////////////////////////////////////////////////////////////////
    //用静态变量记录一键起飞/降落指令已经执行。
    static u8 one_key_takeoff_f = 1, one_key_land_f = 1, one_key_mission_f = 0;
    static u8 mission_step;
		static float ms=20;
		
    //判断有遥控信号才执行
    if (rc_in.fail_safe == 0)
    {
        //判断第6通道拨杆位置 1300<CH_6<1700，拨到中间
        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1300 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1700)
        {
            //还没有执行
            if (one_key_takeoff_f == 0)
            {
                //标记已经执行
                one_key_takeoff_f =
                    //执行一键起飞
                    OneKey_Takeoff(100); //参数单位：厘米； 0：默认上位机设置的高度。
            }
        }
        else
        {
            //复位标记，以便再次执行
            one_key_takeoff_f = 0;
        }
        //
        //判断第6通道拨杆位置 800<CH_6<1200
        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 800 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 1200)
        {
            //还没有执行
            if (one_key_land_f == 0)
            {
                //标记已经执行
                one_key_land_f =
                    //执行一键降落
                    OneKey_Land();
            }
        }
        else
        {
            //复位标记，以便再次执行
            one_key_land_f = 0;
        }
        //判断第6通道拨杆位置 1700<CH_6<2000
        if (rc_in.rc_ch.st_data.ch_[ch_6_aux2] > 1700 && rc_in.rc_ch.st_data.ch_[ch_6_aux2] < 2200)
        {
            //还没有执行
            if (one_key_mission_f == 0)
            {
                //标记已经执行
                one_key_mission_f = 1;
                //开始流程
                mission_step = 1;
            }
        }
        else
        {
            //复位标记，以便再次执行
            one_key_mission_f = 0;
        }
        
        if (one_key_mission_f == 1)
        {
					static u16 time_dly_cnt_ms;
					rt_tar.st_data.vel_x = rt_tar.st_data.vel_y = rt_tar.st_data.vel_z = 0;
					switch(mission_step)
					{
						case 0: 
						{
							//reset
							time_dly_cnt_ms = 0;//计时器
						}
						break;
						case 1:
						{
							LX_Change_Mode(2);//切换到模式2
							
							rt_tar.st_data.vel_x = 0;//速度初始化
							rt_tar.st_data.vel_y = 0;
							
							home_pose_xy[0] = base_link.pose_x_cm - 35;
							home_pose_xy[1] = base_link.pose_y_cm + 35; //获取起点位置坐标
							W_time_cnt = home_pose_xy[0];
							W_step = home_pose_xy[1] ;
							if(time_dly_cnt_ms<5000)
							{
								time_dly_cnt_ms+=ms;//ms
								if(time_dly_cnt_ms>2000)
									FC_Unlock();
								else if(time_dly_cnt_ms==3000)
									OneKey_Takeoff(Hight_18dm);//起飞
							}
							else
							{
								time_dly_cnt_ms = 0;
								mission_step += 1;//解锁
							}							
						}
						break;
						case 2:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm - home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(work_pos_xy[0][0]-20,base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[0][1]+20,base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.alt_cm-Hight_18dm)<10)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									time_dly_cnt_ms = 0;
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									mission_step += 1;
								}
							}
						}
						break;
						case 3:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm - home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(work_pos_xy[1][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[1][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[1][0])<15&&ABS(base_link.pose_y_cm-work_pos_xy[1][1])<15)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 4:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm - home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(work_pos_xy[2][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[2][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							
							if(ABS(base_link.pose_x_cm-work_pos_xy[2][0])<10&&ABS(base_link.pose_y_cm-work_pos_xy[2][1])<10)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 5:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm- home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(work_pos_xy[3][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[3][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[3][0])<15&&ABS(base_link.pose_y_cm-work_pos_xy[3][1])<15)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 6:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(work_pos_xy[4][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[4][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[4][0])<20&&ABS(base_link.pose_y_cm-work_pos_xy[4][1])<20)
							{
								if(time_dly_cnt_ms<600)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 7:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(work_pos_xy[5][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[5][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[5][0])<15&&ABS(base_link.pose_y_cm-work_pos_xy[5][1])<15)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;					
						case 8:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(work_pos_xy[6][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[6][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[6][0])<10&&ABS(base_link.pose_y_cm-work_pos_xy[6][1])<10)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 9:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(work_pos_xy[7][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[7][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[7][0])<10&&ABS(base_link.pose_y_cm-work_pos_xy[7][1])<10)
							{
									if(time_dly_cnt_ms<1000)
										{
											time_dly_cnt_ms+=ms;//ms=20;
										}
									else
										{
											centre_xy[0].err_i=
											centre_xy[1].err_i=0;//积分误差清零
											time_dly_cnt_ms = 0;
											mission_step += 1;
										}
								}
							}
						break;
						case 10:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(work_pos_xy[8][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[8][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[8][0])<10&&ABS(base_link.pose_y_cm-work_pos_xy[8][1])<10)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 11:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(work_pos_xy[9][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[9][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[9][0])<15&&ABS(base_link.pose_y_cm-work_pos_xy[9][1])<15)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
									
								}
							}
						}
						break;
						case 12:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(work_pos_xy[10][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[10][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-work_pos_xy[10][0])<10&&ABS(base_link.pose_y_cm-work_pos_xy[10][1])<10)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 13:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(work_pos_xy[11][0],base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(work_pos_xy[11][1],base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							
							if(ABS(base_link.pose_x_cm-work_pos_xy[11][0])<20&ABS(base_link.pose_y_cm-work_pos_xy[11][1])<20)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step  = 20;
								}
							}
						}
						break;
						case 20:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							PID_Calculate(Hight_18dm,base_link.alt_cm,0,20*1e-3f,&centre_xy[2],5,5);
							rt_tar.st_data.vel_z = centre_xy[2].out;
							PID_Calculate(home_pose_xy[0]+15,base_link.pose_x_cm,0,20*1e-3f,&centre_xy[0],5,5);
							PID_Calculate(home_pose_xy[1]-65,base_link.pose_y_cm,0,20*1e-3f,&centre_xy[1],5,5);
							centre_xy[0].out = LIMIT(centre_xy[0].out,-Vxy_Limit,Vxy_Limit);
							centre_xy[1].out = LIMIT(centre_xy[1].out,-Vxy_Limit,Vxy_Limit);
							rt_tar.st_data.vel_x = centre_xy[0].out;
							rt_tar.st_data.vel_y = centre_xy[1].out;
							if(ABS(base_link.pose_x_cm-(home_pose_xy[0]+15))<15&&ABS(base_link.pose_y_cm-(home_pose_xy[1]-65))<15)
							{
								if(time_dly_cnt_ms<1000)
								{
									time_dly_cnt_ms+=ms;//ms=20;
								}
								else
								{
									centre_xy[0].err_i=
									centre_xy[1].err_i=0;//积分误差清零
									time_dly_cnt_ms = 0;
									mission_step += 1;
								}
							}
						}
						break;
						case 21:
						{
							get_lcj();
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							if(time_dly_cnt_ms < 2000)
							{
								time_dly_cnt_ms+=ms;//ms=20;
							}
							else
							{
								
								OneKey_Land ();
								time_dly_cnt_ms=0;//ms=20;
								
							}
						}
						break;				
						case 22:
						{
							MY_Pos_data[0] = (base_link.pose_x_cm-home_pose_xy[0]) /10; //0 48
							MY_Pos_data[1] =(ABS(base_link.pose_y_cm) - home_pose_xy[1])/10; //0 40
							if(time_dly_cnt_ms < 2000)
							{
								time_dly_cnt_ms+=ms;//ms=20;
							}
							else
							{
								OneKey_Land ();
								time_dly_cnt_ms=0;//ms=20;
								
							}
						}
						break;
						default: break;
					}
					
				}
			}
			else
			{
					mission_step = 0;
			}
				
				
			
    ////////////////////////////////////////////////////////////////////////
}

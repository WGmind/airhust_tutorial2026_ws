#include <template.h>

#include <clocale>
#include <cstdlib>
#include <iostream>

using std::cout;
using std::endl;


int   mission_num = 0;
float if_debug    = 0;
float err_max     = 0.15;


float center_x      = 0.0;   // 圆心x，相对起飞点 [m]
float center_y      = 0.0;   // 圆心y，相对起飞点 [m]
float radius        = 0.5;   // 圆周半径 [m]
float period        = 8.0;   // 绕一圈的周期 [s]
float hover_seconds = 3.0;   // 绕完悬停时长 [s]

bool      circle_init_flag = false;
float     circle_beta      = 0.0;
ros::Time circle_start_time;

void print_param()
{
  std::cout << "=== circle 任务参数 ===" << std::endl;
  std::cout << "center_x,center_y: (" << center_x << ", " << center_y << ") m" << std::endl;
  std::cout << "radius: " << radius << " m" << std::endl;
  std::cout << "T: " << period << " s" << std::endl;
  std::cout << "hover_seconds: " << hover_seconds << " s" << std::endl;
  std::cout << "err_max: " << err_max << " m" << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if(if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
}

bool circle_step()
{
  // 圆心加起飞点偏移 方便算角度用绝对坐标
  float cx = center_x + init_position_x_take_off;
  float cy = center_y + init_position_y_take_off;

  if (!circle_init_flag)
  {
    float px = local_pos.pose.pose.position.x;
    float py = local_pos.pose.pose.position.y;
    circle_beta = atan2(py - cy, px - cx);     // atan2 进入时相对圆心的角度
    circle_init_flag = true;
    circle_start_time = ros::Time::now();
  }

  float elapsed = (ros::Time::now() - circle_start_time).toSec();
  float theta   = 2.0 * M_PI * elapsed / period;

  setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;  // 位置 + yaw
  setpoint_raw.coordinate_frame = 1;
  setpoint_raw.position.x = cx + radius * cos(circle_beta + theta);
  setpoint_raw.position.y = cy + radius * sin(circle_beta + theta);
  setpoint_raw.position.z = ALTITUDE + init_position_z_take_off;
  setpoint_raw.yaw = 0;

  ROS_INFO("绕圈：目标角度 %.0f°，已用时 %.1f s", (circle_beta + theta) * 180.0 / M_PI, elapsed);

  if (theta >= 2.0 * M_PI)
  {
    circle_init_flag = false;
    return true;
  }
  return false;
}

int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "template");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取
  nh.param<float>("err_max",        err_max,        0.15f);
  nh.param<float>("if_debug",       if_debug,       0.0f);
  nh.param<float>("center_x",       center_x,       0.0f);
  nh.param<float>("center_y",       center_y,       0.0f);
  nh.param<float>("radius",         radius,         0.5f);
  nh.param<float>("period",         period,         8.0f);
  nh.param<float>("hover_seconds",  hover_seconds,  3.0f);
  print_param();

  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1) return 0;
  ros::spinOnce();
  rate.sleep();

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }
  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();
 
  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if (if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
          ROS_INFO("Offboard enabled");
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        ROS_INFO("Vehicle armed");
      last_request = ros::Time::now();
    }

    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      mission_num = 1;
      break;
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  while (ros::ok())
  {
    ROS_WARN("mission_num = %d", mission_num);

    switch (mission_num)
    {
      // 1到圆周起点
      case 1:
        if (mission_pos_cruise(center_x + radius, center_y, ALTITUDE, 0, err_max))
        {
          ROS_INFO("到达圆周起点");
          mission_num = 2;
        }
        break;

      // 2沿圆周飞一圈
      case 2:
        if (circle_step())
        {
          ROS_INFO("绕满一圈");
          mission_num = 3;
        }
        break;

      // 3悄悄闭合一下圆周
      case 3:
        if (mission_pos_cruise(center_x + radius, center_y, ALTITUDE, 0, err_max))
        {
          ROS_INFO("圆周完成");
          mission_num = 4;
        }
        break;

      // 4悬停
      case 4:
        if (hover(hover_seconds))
        {
          ROS_INFO("悬停结束");
          mission_num = 5;
        }
        break;

      // 5降落
      case 5:
        if (precision_land())
        {
          ROS_INFO("降落完成");
          mission_num = -1;
        }
        break;
    }

    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();

    if (mission_num == -1) break;
  }

  return 0;
}

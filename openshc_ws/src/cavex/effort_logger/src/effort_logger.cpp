// Effort logger for CaveX.
//
// One "movement" = from when the remote's desired velocity becomes non-zero
// until it returns to zero. During a movement, each joint's |effort| from
// /joint_states is integrated over time. When the movement ends, a summary is
// printed and appended to a CSV file.
//
// Units: the Dynamixel driver reports effort as motor current in mA, so the
// integrated values are in mA*s.

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/Twist.h>

#include <cmath>
#include <fstream>
#include <map>
#include <string>

bool moving = false;
int movement_count = 0;
ros::Time movement_start;
ros::Time last_sample;
std::map<std::string, double> joint_effort;  // joint name -> integrated |effort|
std::string csv_path;

void finishMovement()
{
  double duration = (ros::Time::now() - movement_start).toSec();
  double total = 0.0;
  std::ofstream csv(csv_path, std::ios::app);

  ROS_INFO("Movement %d finished (%.2f s)", movement_count, duration);
  for (const auto& joint : joint_effort)
  {
    ROS_INFO("  %-20s %10.1f percent*s", joint.first.c_str(), joint.second);
    csv << movement_count << "," << duration << "," << joint.first << "," << joint.second << "\n";
    total += joint.second;
  }
  ROS_INFO("  %-20s %10.1f pervent*s", "TOTAL", total);
  csv << movement_count << "," << duration << ",TOTAL," << total << "\n";
}

void velocityCallback(const geometry_msgs::Twist::ConstPtr& cmd)
{
  bool commanded = cmd->linear.x != 0.0 || cmd->linear.y != 0.0 || cmd->angular.z != 0.0;

  if (commanded && !moving)  // movement starts
  {
    movement_count++;
    movement_start = ros::Time::now();
    last_sample = ros::Time();  // zero = no sample yet
    joint_effort.clear();
    ROS_INFO("Movement %d started", movement_count);
  }
  else if (!commanded && moving)  // movement ends
  {
    finishMovement();
  }
  moving = commanded;
}

void jointStateCallback(const sensor_msgs::JointState::ConstPtr& state)
{
  if (!moving)
    return;

  ros::Time now = ros::Time::now();
  if (!last_sample.isZero())
  {
    double dt = (now - last_sample).toSec();
    for (size_t i = 0; i < state->name.size() && i < state->effort.size(); i++)
      joint_effort[state->name[i]] += std::fabs(state->effort[i]) * dt;
  }
  last_sample = now;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "effort_logger");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  private_nh.param<std::string>("csv_path", csv_path, "effort_log.csv");

  // Write the CSV header once, if the file is new/empty
  std::ifstream existing(csv_path);
  if (existing.peek() == std::ifstream::traits_type::eof())
    std::ofstream(csv_path) << "movement,duration_s,joint,effort_percent*s\n";

  ros::Subscriber vel_sub = nh.subscribe("/syropod_remote/desired_velocity", 10, velocityCallback);
  ros::Subscriber js_sub = nh.subscribe("/joint_states", 100, jointStateCallback);

  ROS_INFO("Effort logger running, writing to %s", csv_path.c_str());
  ros::spin();
  return 0;
}

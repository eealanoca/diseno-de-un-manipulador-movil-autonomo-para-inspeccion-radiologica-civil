// Reproduce la traza M12 con mensajes ROS 2 y verifica los tópicos recibidos.
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

void check(bool ok, const char *error) {
    if (!ok) throw std::runtime_error(error);
}

int main(int argc, char **argv) {
    check(argc == 2, "Uso: reproducir_ros directorio_traza");
    const std::string directory(argv[1]);
    std::ifstream stream(directory + "/traza.txt");
    std::ifstream images(directory + "/images.rgb", std::ios::binary);
    size_t samples = 0, frames = 0;
    unsigned width = 0, height = 0;
    stream >> samples >> frames >> width >> height;
    check(samples > 1 && frames > 1 && width > 0 && height > 0, "Cabecera de traza inválida");

    rclcpp::init(argc,argv);
    auto opt=rclcpp::NodeOptions().use_intra_process_comms(true);
    auto source=std::make_shared<rclcpp::Node>("reproduccion_m12",opt);
    auto sink=std::make_shared<rclcpp::Node>("verificacion_m12",opt);
    rclcpp::executors::SingleThreadedExecutor ex;
    ex.add_node(source); ex.add_node(sink);
    using Clock=rosgraph_msgs::msg::Clock;
    using Odometry=nav_msgs::msg::Odometry;
    using Joint=sensor_msgs::msg::JointState;
    using Laser=sensor_msgs::msg::LaserScan;
    using Frame=sensor_msgs::msg::Image;
    using Cmd=geometry_msgs::msg::TwistStamped;
    const std::string ns="/aether/m12/";
    auto tick=source->create_publisher<Clock>("/clock",10);
    auto odom=source->create_publisher<Odometry>(ns+"odom",10);
    auto joints=source->create_publisher<Joint>(ns+"joint_states",10);
    auto scan=source->create_publisher<Laser>(ns+"scan",10);
    auto rgb=source->create_publisher<Frame>(ns+"camera/image_raw",10);
    auto cmd=source->create_publisher<Cmd>(ns+"cmd_vel_referencia",10);

    std::array<size_t,6> count{};
    std::array<int64_t,6> previous{{-1,-1,-1,-1,-1,-1}};
    auto ordered=[&](size_t i, const builtin_interfaces::msg::Time &s){
       int64_t time=rclcpp::Time(s).nanoseconds();
       check(time>previous[i],"La marca de tiempo debe aumentar");
       previous[i]=time;
       ++count[i];
    };
    auto t0=sink->create_subscription<Clock>("/clock",10,[&](const Clock &msg){ordered(0,msg.clock);});
    auto t1=sink->create_subscription<Odometry>(ns+"odom",10,[&](const Odometry &msg){
       check(msg.header.frame_id=="world" && msg.child_frame_id=="base_link","Marco de odometría incorrecto");
       ordered(1,msg.header.stamp);
    });
    auto t2=sink->create_subscription<Joint>(ns+"joint_states",10,[&](const Joint &msg){
       check(msg.position.size()==6 && msg.name.size()==6,"Estado articular incompleto");
       ordered(2,msg.header.stamp);
    });
    auto t3=sink->create_subscription<Laser>(ns+"scan",10,[&](const Laser &msg){
       check(msg.ranges.size()==91 && msg.header.frame_id=="lidar_link","Barrido o marco LiDAR inválido");
       ordered(3,msg.header.stamp);
    });
    auto t4=sink->create_subscription<Frame>(ns+"camera/image_raw",10,[&](const Frame &msg){
       check(msg.data.size()==size_t(msg.height)*msg.step && msg.encoding=="rgb8" &&
             msg.header.frame_id=="camera_optical","Imagen RGB o marco incorrecto");
       ordered(4,msg.header.stamp);
    });
    auto t5=sink->create_subscription<Cmd>(ns+"cmd_vel_referencia",10,[&](const Cmd &msg){ordered(5,msg.header.stamp);});
    double last=0, first_v=0;
    for (size_t i=0;i<samples;i++){
       double ts=0,x=0,y=0,theta=0,v=0,w=0,dose=0,sello_rgb=0;
       int frame=-1;
       stream>>ts>>x>>y>>theta>>v>>w>>dose>>frame>>sello_rgb;
       const builtin_interfaces::msg::Time stamp=rclcpp::Time(static_cast<int64_t>(std::llround(ts*1e9)));
       Clock clk;clk.clock=stamp;
       Odometry p;p.header.stamp=stamp;p.header.frame_id="world";p.child_frame_id="base_link";
       p.pose.pose.position.x=x;p.pose.pose.position.y=y;
       p.pose.pose.orientation.z=std::sin(theta/2);p.pose.pose.orientation.w=std::cos(theta/2);
       p.twist.twist.linear.x=v;p.twist.twist.angular.z=w;
       Joint q;q.header.stamp=stamp;q.header.frame_id="base_link";
       for (int j=1;j<=6;j++){
          double value=0;stream>>value;
          q.name.push_back("j"+std::to_string(j));q.position.push_back(value);
       }
       Laser l;l.header.stamp=stamp;l.header.frame_id="lidar_link";
       l.angle_min=-1.308996939f;l.angle_max=1.308996939f;l.angle_increment=.029088821f;
       l.range_min=.04f;l.range_max=4.f;l.scan_time=.1f;
       for(int j=0;j<91;j++){
          float r=0;stream>>r;l.ranges.push_back(r<0?std::numeric_limits<float>::infinity():r);
       }
       check(bool(stream),"Trama LiDAR incompleta");
       Cmd c;c.header=p.header;c.twist=p.twist.twist;
       tick->publish(clk);odom->publish(p);joints->publish(q);scan->publish(l);cmd->publish(c);
       if(frame>=0){
          Frame img;img.header.stamp=rclcpp::Time(static_cast<int64_t>(std::llround(sello_rgb*1e9)));
          img.header.frame_id="camera_optical";
          img.width=width;img.height=height;img.step=3*width;img.encoding="rgb8";
          img.data.resize(img.step*height);
          images.read(reinterpret_cast<char*>(img.data.data()),img.data.size());
          check(bool(images),"Imagen RGB incompleta");
          rgb->publish(img);
       }
       ex.spin_some();
       last=ts;
       if(i==0) first_v=v;
    }
    ex.spin_some();
    check(count==std::array<size_t,6>{samples,samples,samples,samples,frames,samples},
          "Faltan mensajes ROS 2");
    std::cout<<"{\"reloj\":"<<count[0]<<",\"odom\":"<<count[1]<<",\"juntas\":"<<count[2]
             <<",\"lidar\":"<<count[3]<<",\"camara\":"<<count[4]<<",\"cmd_vel\":"<<count[5]
             <<",\"tiempo_final_s\":"<<last<<",\"velocidad_inicial_m_s\":"<<first_v
             <<",\"intercambio\":\"ROS 2 local, datos de simulación\"}\n";
    rclcpp::shutdown();
}

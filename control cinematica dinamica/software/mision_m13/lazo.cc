#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <gz/common/Image.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include "contacto_orugas.hh"

namespace aether {
using namespace std::chrono_literals;
using Command = std_msgs::msg::Float64MultiArray;

builtin_interfaces::msg::Time stamp(const gz::msgs::Time &t) {
    builtin_interfaces::msg::Time out;
    out.sec = t.sec();
    out.nanosec = t.nsec();
    return out;
}
builtin_interfaces::msg::Time stamp(double t) {
    builtin_interfaces::msg::Time out;
    auto ns = std::llround(t * 1e9);
    out.sec = ns / 1000000000;
    out.nanosec = ns % 1000000000;
    return out;
}

class Lazo final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
public:
    void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &, gz::sim::EventManager &event) override {
        eventos = &event;
        name = sdf->Get<std::string>("robot");
        if (auto p=sdf->FindElement("contacto_orugas")) {
            contacto = std::make_unique<ContactoOrugas>();
            contacto->configurar(p);
            muestrasPorOrden = p->Get<unsigned>("muestras_por_orden");
            if (contacto->piloto) return;
        }
        rclcpp::init(0,nullptr);
        node = std::make_shared<rclcpp::Node>("gazebo_js6300");
        const std::string base = "/aether/m13/";
        odomPub = node->create_publisher<nav_msgs::msg::Odometry>(base+"odom",5);
        scanPub = node->create_publisher<sensor_msgs::msg::LaserScan>(base+"scan",5);
        imagePub = node->create_publisher<sensor_msgs::msg::Image>(base+"camera/image_raw",3);
        clockPub = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock",5);
        cmdPub = node->create_publisher<geometry_msgs::msg::TwistStamped>(base+"cmd_vel",5);
        sub = node->create_subscription<Command>(base+"consigna_simulink", 10,
            [this](Command::ConstSharedPtr msg) {
                if (msg->data.size() == command.size() &&
                    std::all_of(msg->data.begin(), msg->data.end(), [](double x){return std::isfinite(x);}))
                    std::copy(msg->data.begin(),msg->data.end(),command.begin());
            });
        exec = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        exec->add_node(node);
        gz.Subscribe("/aether/gz/scan", &Lazo::barrido, this);
        gz.Subscribe("/aether/gz/camera", &Lazo::imagen, this);
        gz.Subscribe("/aether/gz/planta", &Lazo::planta, this);
        gz.Subscribe("/aether/gz/perspectiva", &Lazo::perspectiva, this);
        std::filesystem::create_directory("capturas");
        table.open("lazo_gazebo.csv");
        ranges.open("barridos.csv");
        frames.open("capturas/indice.csv");
        table<<"t_s,x_m,y_m,z_m,yaw_rad,v_m_s,w_rad_s,fase,px_marcador,"
               "centro_x,frente_m,rango_bastidor_m,t_lidar_s,t_camara_s\n";
        table<<std::setprecision(12);
        frames<<"t_s,numero,t_planta_s,t_perspectiva_s,t_frontal_s\n";
    }

    void PreUpdate(const gz::sim::UpdateInfo &i, gz::sim::EntityComponentManager &ecm) override {
        if (i.paused) return;
        if (entity==gz::sim::kNullEntity) {
            entity=ecm.EntityByComponents(gz::sim::components::Model(),gz::sim::components::Name(name));
            if (entity==gz::sim::kNullEntity) return;
            link = gz::sim::Link(gz::sim::Model(entity).CanonicalLink(ecm));
            if (contacto) contacto->habilitar(link,ecm);
        }
        const auto pose = gz::sim::worldPose(entity,ecm);
        double t = std::chrono::duration<double>(i.simTime).count();

        const auto dt = std::chrono::duration<double>(i.dt).count();
        if (contacto && contacto->piloto) {
            v=t>=1. && t<4. ? std::min(.44,.55*(t-1.)) : 0.;
            w=t>=5. && t<8. ? .60 : 0.;
            contacto->paso(t,dt,pose,link,ecm,v,w,true);
            return;
        }
        const bool intercambiar=i.iterations>=2*muestrasPorOrden && i.iterations%muestrasPorOrden==0;
        if (intercambiar) {
            if (!exchange(t,pose)) {
                v=w=0.;
                if (contacto) contacto->paso(t,dt,pose,link,ecm,v,w,true);
                else {
                    link.SetLinearVelocity(ecm,{0.,0.,0.});
                    link.SetAngularVelocity(ecm,{0.,0.,0.});
                }
                eventos->Emit<gz::sim::events::Stop>();
                return;
            }
            if (command[3]>=8.0) {
                v=w=0.;
                eventos->Emit<gz::sim::events::Stop>();
            }
        }
        if (contacto) contacto->paso(t,dt,pose,link,ecm,v,w,intercambiar);
        else {
            link.SetLinearVelocity(ecm,{v,0.,0.});
            link.SetAngularVelocity(ecm,{0.,0.,w});
        }
    }

private:
    static double seconds(const builtin_interfaces::msg::Time &t) {return t.sec+t.nanosec*1e-9;}
    static double seconds(const gz::msgs::Image &im) {
        return im.header().stamp().sec()+im.header().stamp().nsec()*1e-9;
    }
    static bool usable(const gz::msgs::Image &m) {
        return m.width()>0 && m.height()>0 && m.data().size()==m.width()*m.height()*3;
    }
    void barrido(const gz::msgs::LaserScan &source) {
        if (source.ranges_size()!=91) return;
        std::lock_guard<std::mutex> lock(sensores);
        scan.header.stamp = stamp(source.header().stamp());
        scan.header.frame_id = "lidar_link";
        scan.angle_min=source.angle_min();
        scan.angle_max=source.angle_max();
        scan.angle_increment=source.angle_step();
        scan.range_min=source.range_min();
        scan.range_max=source.range_max();
        scan.scan_time=.1;
        scan.ranges.assign(source.ranges().begin(),source.ranges().end());
    }
    void imagen(const gz::msgs::Image &source) {
        if (!usable(source)) return;
        std::lock_guard<std::mutex> lock(sensores);
        image.header.stamp=stamp(source.header().stamp());
        image.header.frame_id="camera_optical";
        image.height=source.height();
        image.width=source.width();
        image.encoding="rgb8";
        image.step=source.step();
        image.data.assign(source.data().begin(),source.data().end());
    }
    void planta(const gz::msgs::Image &source) {
        std::lock_guard<std::mutex> lock(sensores);
        if (usable(source)) top=source;
    }
    void perspectiva(const gz::msgs::Image &source) {
        std::lock_guard<std::mutex> lock(sensores);
        if (usable(source)) iso=source;
    }
    static void save(const uint8_t *data,unsigned width,unsigned height,const std::string &path) {
        gz::common::Image img;
        img.SetFromData(data,width,height,gz::common::Image::RGB_INT8);
        img.SavePNG(path);
    }
    void capture(double t, const sensor_msgs::msg::Image &color) {
        gz::msgs::Image a,b;
        {
            std::lock_guard<std::mutex> lock(sensores);
            a=top;
            b=iso;
        }
        if (!usable(a)||!usable(b)||color.data.empty()) return;
        ++pictures;
        std::string id=std::to_string(pictures)+".png";
        save(reinterpret_cast<const uint8_t *>(a.data().data()),a.width(),a.height(),"capturas/planta_"+id);
        save(reinterpret_cast<const uint8_t *>(b.data().data()),b.width(),b.height(),"capturas/perspectiva_"+id);
        save(color.data.data(),color.width,color.height,"capturas/frontal_"+id);
        frames<<t<<','<<pictures<<','<<seconds(a)<<','<<seconds(b)<<','<<seconds(color.header.stamp)<<std::endl;
    }

    bool exchange(double t,const gz::math::Pose3d &pose) {
        sensor_msgs::msg::Image color;
        sensor_msgs::msg::LaserScan laser;
        {
            std::lock_guard<std::mutex> lock(sensores);
            color=image;
            laser=scan;
        }
        nav_msgs::msg::Odometry odom;
        odom.header.stamp=stamp(t);
        odom.header.frame_id="world";
        odom.child_frame_id="base_link";
        odom.pose.pose.position.x=pose.Pos().X();
        odom.pose.pose.position.y=pose.Pos().Y();
        odom.pose.pose.position.z=pose.Pos().Z();
        odom.pose.pose.orientation.w=pose.Rot().W();
        odom.pose.pose.orientation.x=pose.Rot().X();
        odom.pose.pose.orientation.y=pose.Rot().Y();
        odom.pose.pose.orientation.z=pose.Rot().Z();
        odom.twist.twist.linear.x=contacto?contacto->avance:v;
        odom.twist.twist.angular.z=contacto?contacto->giro:w;
        rosgraph_msgs::msg::Clock clock;
        clock.clock=odom.header.stamp;
        auto begin=std::chrono::steady_clock::now();
        int ultimaNota=-1;
        double timeout = messages==0 ? 100 : 6;
        while (std::abs(command[0]-t)>1e-6) {
            if (!color.data.empty()) imagePub->publish(color);
            if (!laser.ranges.empty()) scanPub->publish(laser);
            odomPub->publish(odom);
            clockPub->publish(clock);
            for (int k=0;k<15 && std::abs(command[0]-t)>1e-6;k++) {
                exec->spin_some();
                std::this_thread::sleep_for(2ms);
            }
            double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
            if (messages==0 && static_cast<int>(elapsed/5)>ultimaNota) {
                ultimaNota=static_cast<int>(elapsed/5);
                std::cerr<<"ROS 2 odom subs="<<odomPub->get_subscription_count()
                         <<" cmd pubs="<<sub->get_publisher_count()
                         <<" lidar="<<laser.ranges.size()<<" rgb="<<color.data.size()<<std::endl;
            }
            if (elapsed>timeout) {
                std::ofstream("estado_ejecucion.txt")<<"Caducidad de consigna en "<<t<<'\n';
                std::cerr<<"Consigna Simulink sin acuse en t="<<t<<std::endl;
                return false;
            }
        }
        v=std::clamp(command[1],-.1,.52);
        w=std::clamp(command[2],-.75,.75);
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header=odom.header;
        cmd.header.frame_id="base_link";
        cmd.twist.linear.x=v;
        cmd.twist.angular.z=w;
        cmdPub->publish(cmd);
        ++messages;
        table<<t<<','<<pose.Pos().X()<<','<<pose.Pos().Y()<<','<<pose.Pos().Z()<<','<<pose.Rot().Yaw()
             <<','<<v<<','<<w;
        for (std::size_t j=3;j<command.size();++j) table<<','<<command[j];
        table<<','<<seconds(laser.header.stamp)<<','<<seconds(color.header.stamp)<<std::endl;
        ranges<<t;
        for (float r: laser.ranges) ranges<<','<<r;
        ranges<<'\n';
        if (messages%3==1 || command[3]>=8.0) capture(t,color);
        if (command[3]>=8.0)
            std::ofstream("estado_ejecucion.txt")<<"Secuencia terminada en t="<<t<<" fase="<<command[3]<<'\n';
        return true;
    }

    gz::transport::Node gz;
    gz::sim::EventManager *eventos=nullptr;
    gz::sim::Entity entity=gz::sim::kNullEntity;
    gz::sim::Link link{gz::sim::kNullEntity};
    std::string name;
    rclcpp::Node::SharedPtr node;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
    rclcpp::Subscription<Command>::SharedPtr sub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr imagePub;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scanPub;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmdPub;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clockPub;
    std::mutex sensores;
    sensor_msgs::msg::LaserScan scan;
    sensor_msgs::msg::Image image;
    gz::msgs::Image top,iso;
    std::array<double,8> command{};
    std::ofstream table,ranges,frames;
    unsigned messages=0,pictures=0;
    double v=0.,w=0.;
    unsigned muestrasPorOrden=2;
    std::unique_ptr<ContactoOrugas> contacto;
};
}
GZ_ADD_PLUGIN(aether::Lazo, gz::sim::System, aether::Lazo::ISystemConfigure,
              aether::Lazo::ISystemPreUpdate)

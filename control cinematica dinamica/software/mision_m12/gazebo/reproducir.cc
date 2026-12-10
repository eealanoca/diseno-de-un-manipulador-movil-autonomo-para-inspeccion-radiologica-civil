#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <vector>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>

namespace aether {
class Reproducir final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate {
  public:
    void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &p,
                   gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
        nombre=p->Get<std::string>("nombre");
        registro=p->Get<std::string>("resultado");
        std::ifstream f(p->Get<std::string>("trayectoria"));
        std::array<double,4> x{};
        while(f>>x[0]>>x[1]>>x[2]>>x[3]) ruta.push_back(x);
        if(ruta.size()<2) throw std::runtime_error("Trayectoria M12 ausente");
        transport.Subscribe("/aether/gz/camera",&Reproducir::frame,this);
        transport.Subscribe("/aether/gz/scan",&Reproducir::scan,this);
    }
    void PreUpdate(const gz::sim::UpdateInfo &i,gz::sim::EntityComponentManager &ecm) override {
        if(i.paused) return;
        if(entidad==gz::sim::kNullEntity) entidad=ecm.EntityByComponents(
            gz::sim::components::Model(),gz::sim::components::Name(nombre));
        if(entidad==gz::sim::kNullEntity) return;
        double t=std::chrono::duration<double>(i.simTime).count();
        auto it=std::lower_bound(ruta.begin(),ruta.end(),t,
                   [](const auto &a,double b){return a[0]<b;});
        if(it==ruta.end()) it=ruta.end()-1;
        auto x=*it;
        if(it!=ruta.begin()){
            auto a=*(it-1);
            double u=std::clamp((t-a[0])/(x[0]-a[0]),0.,1.);
            for(size_t j=1;j<4;j++)x[j]=a[j]+u*(x[j]-a[j]);
        }
        gz::sim::Model(entidad).SetWorldPoseCmd(ecm,{x[1],x[2],0.,0.,0.,x[3]});
    }
    void PostUpdate(const gz::sim::UpdateInfo &i,const gz::sim::EntityComponentManager &ecm) override {
        if(entidad==gz::sim::kNullEntity || i.paused) return;
        const double t=std::chrono::duration<double>(i.simTime).count();
        auto pos=gz::sim::worldPose(entidad,ecm).Pos();
        if(vistos>0) distancia+=std::hypot(pos.X()-px,pos.Y()-py);
        px=pos.X();py=pos.Y();++vistos;
        if(t>=ruta.back()[0] && (vistos%8==0 || !completo)){
            completo=true;
            std::ofstream f(registro);
            f<<"{\"tiempo_s\":"<<t<<",\"iteraciones_reproduccion\":"<<vistos
             <<",\"ruta_m\":"<<distancia<<",\"retorno_m\":"
             <<std::hypot(px-ruta.front()[1],py-ruta.front()[2])
             <<",\"camara_nativa\":"<<frames.load()<<",\"lidar_nativo\":"<<scans.load()
             <<",\"modo\":\"pose prescrita\"}\n";
        }
    }
  private:
    void frame(const gz::msgs::Image &x){if(x.width()>0 && !x.data().empty()) ++frames;}
    void scan(const gz::msgs::LaserScan &x){if(x.ranges_size()==91) ++scans;}
    gz::transport::Node transport;
    std::string nombre,registro;
    std::vector<std::array<double,4>> ruta;
    gz::sim::Entity entidad=gz::sim::kNullEntity;
    std::atomic<unsigned> frames{0},scans{0};
    unsigned vistos=0;
    double px=0.,py=0.,distancia=0.;
    bool completo=false;
};
}
GZ_ADD_PLUGIN(aether::Reproducir,gz::sim::System,
    aether::Reproducir::ISystemConfigure,
    aether::Reproducir::ISystemPreUpdate,
    aether::Reproducir::ISystemPostUpdate)

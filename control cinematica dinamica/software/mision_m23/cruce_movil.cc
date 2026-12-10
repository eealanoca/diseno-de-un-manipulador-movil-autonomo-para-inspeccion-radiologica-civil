#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

namespace aether {

class CruceMovil final : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate,
                         public gz::sim::ISystemPostUpdate {
public:
    void Configure(const gz::sim::Entity &id, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
        entidad = id;
        inicio = sdf->Get<gz::math::Vector3d>("inicio_m");
        fin = sdf->Get<gz::math::Vector3d>("fin_m");
        tInicio = sdf->Get<double>("t_inicio_s");
        tFin = sdf->Get<double>("t_final_s");
        if (!(std::isfinite(tInicio) && std::isfinite(tFin) && tInicio >= 0. && tFin > tInicio)) {
            throw std::runtime_error("Perfil temporal de cruce inválido.");
        }
        archivo.open("obstaculo_gazebo.csv");
        if (!archivo) {
            throw std::runtime_error("No se puede escribir obstaculo_gazebo.csv.");
        }
        archivo << "t_s,x_m,y_m,z_m\n" << std::setprecision(12);
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
        if (info.paused) return;
        const double fraccion = std::clamp((tiempo(info) - tInicio) / (tFin - tInicio), 0., 1.);
        const auto centro = inicio + (fin - inicio) * fraccion;
        gz::sim::Model(entidad).SetWorldPoseCmd(ecm, {centro, gz::math::Quaterniond::Identity});
    }

    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override {
        if (info.paused) return;
        const auto centro = gz::sim::worldPose(entidad, ecm).Pos();
        archivo << tiempo(info) << ',' << centro.X() << ',' << centro.Y() << ',' << centro.Z() << '\n';
    }

private:
    static double tiempo(const gz::sim::UpdateInfo &info) {
        return std::chrono::duration<double>(info.simTime).count();
    }

    gz::sim::Entity entidad = gz::sim::kNullEntity;
    gz::math::Vector3d inicio, fin;
    double tInicio = 0., tFin = 0.;
    std::ofstream archivo;
};

}  // namespace aether

GZ_ADD_PLUGIN(aether::CruceMovil, gz::sim::System, aether::CruceMovil::ISystemConfigure,
              aether::CruceMovil::ISystemPreUpdate, aether::CruceMovil::ISystemPostUpdate)

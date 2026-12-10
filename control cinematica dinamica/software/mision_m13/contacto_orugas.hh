#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/sim/Link.hh>
#include <sdf/Element.hh>

namespace aether {
// Dos huellas de seis puntos. Las reacciones se transmiten a Gazebo como
// fuerzas y momentos en el origen del eslabón, con los seis ejes libres.
class ContactoOrugas {
public:
    using Vector = gz::math::Vector3d;

    void configurar(const sdf::ElementConstPtr &p) {
        masa = p->Get<double>("masa");
        inerciaZ = p->Get<double>("inercia_z");
        semiVia = p->Get<double>("semivia");
        semihuella = p->Get<double>("semihuella");
        semiancho = p->Get<double>("semiancho_muestreo");
        rigidez = p->Get<double>("rigidez_punto");
        amortiguamiento = p->Get<double>("amortiguamiento_punto");
        muX = p->Get<double>("mu_x");
        muY = p->Get<double>("mu_y");
        escalaLateral = p->Get<double>("escala_lateral");
        motorMax = p->Get<double>("fuerza_motor");
        piloto = p->Get<bool>("piloto");
        for (auto s=p->FindElement("losa"); s; s=s->GetNextElement("losa")) {
            losas.push_back({s->Get<Vector>("min"),s->Get<Vector>("max")});
        }
        if (losas.empty()) throw std::runtime_error("No hay losas definidas para el contacto");
        log.open("contacto_orugas.csv");
        log<<"t_s,z_m,roll_rad,pitch_rad,v_medida_m_s,w_medida_rad_s,v_ref_m_s,w_ref_rad_s,"
             "normal_i_N,normal_d_N,puntos_i,puntos_d,penetracion_max_m,fx_i_N,fx_d_N,"
             "desliz_lateral_max_m_s,limitados,saturacion_max\n"<<std::setprecision(11);
    }

    void habilitar(const gz::sim::Link &link, gz::sim::EntityComponentManager &ecm) {
        link.EnableVelocityChecks(ecm);
    }

    void paso(double t, double dt, const gz::math::Pose3d &pose, const gz::sim::Link &link,
              gz::sim::EntityComponentManager &ecm, double v, double w, bool registro) {
        const auto vel = link.WorldLinearVelocity(ecm).value_or(Vector::Zero);
        const auto omega = link.WorldAngularVelocity(ecm).value_or(Vector::Zero);
        const double yaw = pose.Rot().Yaw();
        const Vector ex(std::cos(yaw),std::sin(yaw),0.);
        const Vector ey(-ex.Y(),ex.X(),0.);
        avance = vel.Dot(ex);
        giro = omega.Z();
        std::array<Apoyo,12> apoyos{};
        std::array<double,2> normal{}, fx{};
        std::array<int,2> n{};
        double deltaMax=0., lateralMax=0., satMax=0.;
        double momentoLateral=0.;
        int j=0, limitados=0;
        for (int lado=0;lado<2;++lado) {
            for (int ix : {-1,0,1}) for (int iy : {-1,1}) {
                auto &apoyo=apoyos[j++];
                apoyo.brazo=pose.Rot().RotateVector(
                    {ix*semihuella,(lado==0?semiVia:-semiVia)+iy*semiancho,0.});
                const Vector p=pose.Pos()+apoyo.brazo;
                const auto z=altura(p);
                if (!z || p.Z()>=*z) continue;
                const Vector vp=vel+omega.Cross(apoyo.brazo);
                const double delta=*z-p.Z();
                apoyo.normal=std::max(0.,rigidez*delta-amortiguamiento*vp.Z());
                if (apoyo.normal<=0.) continue;
                const double sy=vp.Dot(ey);
                apoyo.transversal=-muY*apoyo.normal*std::tanh(sy/escalaLateral);
                momentoLateral+=apoyo.brazo.Cross(ey*apoyo.transversal).Z();
                normal[lado]+=apoyo.normal;
                ++n[lado];
                deltaMax=std::max(deltaMax,delta);
                lateralMax=std::max(lateralMax,std::abs(sy));
            }
        }

        const double avanceDeseado=masa*11.*(v-avance);
        const double giroDeseado=inerciaZ*17.*(w-giro)-momentoLateral;
        const double respuesta=1.-std::exp(-dt/.055);
        Vector fuerza=Vector::Zero, torque=Vector::Zero;
        for(int lado=0;lado<2;++lado) {
            const double parEquiv=(lado==0?-1.:1.)*giroDeseado/semiVia;
            const double pedido=std::clamp(.5*(avanceDeseado+parEquiv),-motorMax,motorMax);
            fuerzaMotor[lado]+=respuesta*(pedido-fuerzaMotor[lado]);
            if(normal[lado]<=0.) continue;
            for(int k=0;k<6;++k) {
                const auto &p=apoyos[6*lado+k];
                if(p.normal<=0.) continue;
                const double reparto=fuerzaMotor[lado]*p.normal/normal[lado];
                const double elipse=std::hypot(reparto/(muX*p.normal),p.transversal/(muY*p.normal));
                const double escala=std::max(1.,elipse);
                limitados+=elipse>1.;
                satMax=std::max(satMax,std::min(1.,elipse));
                const Vector f=Vector(0,0,p.normal)+ex*(reparto/escala)+ey*(p.transversal/escala);
                fuerza+=f;
                torque+=p.brazo.Cross(f);
                fx[lado]+=reparto/escala;
            }
        }
        link.AddWorldWrench(ecm,fuerza,torque);
        if (registro) {
            log<<t<<','<<pose.Pos().Z()<<','<<pose.Rot().Roll()<<','<<pose.Rot().Pitch()
               <<','<<avance<<','<<giro<<','<<v<<','<<w<<','<<normal[0]<<','<<normal[1]
               <<','<<n[0]<<','<<n[1]<<','<<deltaMax<<','<<fx[0]<<','<<fx[1]
               <<','<<lateralMax<<','<<limitados<<','<<satMax<<std::endl;
        }
    }

    bool piloto=false;
    double avance=0.,giro=0.;

private:
    struct Losa {Vector min,max;};
    struct Apoyo {Vector brazo;double normal=0.,transversal=0.;};
    std::optional<double> altura(const Vector &p) const {
        std::optional<double> z;
        for(const auto &l:losas)
            if(p.X()>=l.min.X() && p.X()<=l.max.X() && p.Y()>=l.min.Y() && p.Y()<=l.max.Y()
                && (!z || l.max.Z()>*z)) z=l.max.Z();
        return z;
    }
    std::vector<Losa> losas;
    std::ofstream log;
    double masa=0., inerciaZ=0., semiVia=0., semihuella=0., semiancho=0.;
    double rigidez=0., amortiguamiento=0., muX=0., muY=0., escalaLateral=0.,motorMax=0.;
    std::array<double,2> fuerzaMotor{};
};
} // namespace aether

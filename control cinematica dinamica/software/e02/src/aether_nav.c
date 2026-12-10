#include "aether_nav.h"
#include <math.h>
#include <string.h>

/* Entrada SI: dt, omega I,D, giroscopio z, lidar/depth frontales, edades de
   lidar/depth/IMU/orugas, meta x/y, estiba, pestillo, permiso fisico, rearme.
   Estado: x,y,psi, v/w comandadas, latch, v/w odometricas.
   Salida: estado nuevo, codigo y distancia de frenado. */
static double acotar(double x, double m, double M) { return fmin(fmax(x,m),M); }
static double angulo(double x) { return atan2(sin(x),cos(x)); }

void aether_nav_geometria(const double s[AETHER_NSTATE], const double u[AETHER_NINPUT],
                         double out[AETHER_NOUTPUT], double radio, double via)
{
    const double dt=(isfinite(u[0]) && u[0]>0) ? fmin(u[0],0.05) : 0;
    const int enc_ok=isfinite(u[1]) && isfinite(u[2]) && u[9]>=0 && u[9]<=0.10;
    const int imu_ok=isfinite(u[3]) && u[8]>=0 && u[8]<=0.15;
    const int lidar_ok=isfinite(u[4]) && u[4]>0 && u[6]>=0 && u[6]<=0.25;
    const int cam_ok=isfinite(u[5]) && u[5]>0 && u[7]>=0 && u[7]<=0.35;
    const int meta_ok=isfinite(u[10]) && isfinite(u[11]);
    const double v=enc_ok ? radio*(u[1]+u[2])/2 : 0;
    const double wd=enc_ok ? radio*(u[2]-u[1])/via : 0;
    const double w=imu_ok ? 0.85*u[3]+0.15*wd : wd;
    const double va=fmax(v,0);
    const double d_corte=0.20+va*0.25+va*va/(2*0.60);
    double mando_v=0, mando_w=0;
    enum aether_status modo=MARCHA;
    memcpy(out,s,AETHER_NSTATE*sizeof(*out));
    out[0]+=v*dt*cos(s[2]+w*dt/2);
    out[1]+=v*dt*sin(s[2]+w*dt/2);
    out[2]=angulo(s[2]+w*dt);
    if (!(u[14]>0.5)) out[5]=1;
    else if (u[15]>0.5 && enc_ok && imu_ok && lidar_ok && cam_ok
             && u[12]>0.5 && u[13]>0.5) out[5]=0;
    if (out[5]>0.5) {
        modo=PARO_ENCLAVADO;
    } else if (!(enc_ok && imu_ok && lidar_ok && cam_ok && meta_ok && dt>0)) {
        modo=DATOS_VENCIDOS;
    } else if (!(u[12]>0.5 && u[13]>0.5)) {
        modo=BRAZO_O_PINZA;
    } else if (fmin(u[4],u[5]) < d_corte) {
        modo=OBSTACULO;
    } else {
        const double dx=u[10]-out[0], dy=u[11]-out[1];
        const double dist=hypot(dx,dy);
        const double e=angulo(atan2(dy,dx)-out[2]);
        if (dist<=0.035) modo=META;
        else {
            mando_w=acotar(2.0*e,-0.55,0.55);
            mando_v=acotar(0.8*dist,0,0.45)*fmax(cos(e),0);
            if (fabs(e)>0.65) mando_v=0;
        }
    }
    if (modo==MARCHA) {
        out[3]=acotar(mando_v,s[3]-0.60*dt,s[3]+0.60*dt);
        out[4]=acotar(mando_w,s[4]-1.5*dt,s[4]+1.5*dt);
    } else {
        out[3]=0;
        out[4]=0;
    }
    out[6]=v; out[7]=w; out[8]=(double)modo; out[9]=d_corte;
}

void aether_nav(const double s[AETHER_NSTATE], const double u[AETHER_NINPUT],
                double out[AETHER_NOUTPUT])
{
    aether_nav_geometria(s,u,out,0.05753207899349695,0.348);
}

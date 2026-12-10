#include <cstdlib>
#include <iostream>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

int main(int argc,char **argv){
    if(argc!=3) return 2;
    gz::sim::ServerConfig conf;
    if(!conf.SetSdfFile(argv[1])) return 3;
    conf.SetHeadlessRendering(true);
    const char *rate=std::getenv("AETHER_GZ_UPDATE_RATE");
    conf.SetUpdateRate(rate?std::strtod(rate,nullptr):180.0);
    gz::sim::Server s(conf);
    const auto n=std::strtoull(argv[2],nullptr,10);
    std::cout<<"Gazebo Harmonic, iteraciones solicitadas: "<<n<<std::endl;
    return s.Run(true,n,false)?0:1;
}

// Offline MAR1 verifier. g++ -std=c++17 -I libraries/MotionArmLink/src this.cpp -o verifier
#include "../robot/ReplayPackage.h"
#include "../robot/PoweredTrialProfile.h"
#include <fstream>
#include <iostream>
#include <vector>
#include <iterator>
#include <iomanip>
int main(int argc,char **argv) {
  if(argc!=2){std::cerr<<"usage: robot_replay_validate package.bin\n";return 2;}
  std::ifstream input(argv[1],std::ios::binary);
  if(!input){std::cerr<<"cannot open package\n";return 2;}
  std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)),{});
  robot::ReplayPackage p;const char *error=p.validate(bytes.data(),bytes.size(),kPoweredTrialProfile);
  if(error){std::cout<<"{\"ok\":false,\"error\":\""<<error<<"\"}\n";return 1;}
  uint8_t digest[32];robot::sha256(bytes.data(),bytes.size(),digest);
  std::cout<<"{\"ok\":true,\"bytes\":"<<bytes.size()<<",\"knots\":"<<p.knots<<",\"events\":"<<p.events
    <<",\"duration_ms\":"<<p.duration<<",\"entry_ms\":"<<p.entry<<",\"sha256\":\"";
  for(uint8_t b:digest)std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(b);
  std::cout<<"\"}\n";return 0;
}

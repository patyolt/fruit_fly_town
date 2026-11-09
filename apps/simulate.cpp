#include "fft/io/SceneIO.hpp"
#include <iostream>
int main(int argc,char** argv) {
  if(argc<3 || argc>4) { std::cerr<<"Usage: fft_sim scene.json animation.json [all|rigid|fly|fruit|fluid|deformable]\n"; return 2; }
  try { fft::simulateToFile(argv[1],argv[2],argc==4?argv[3]:"all"); std::cout<<"Saved "<<argv[2]<<"\nBaseline only: ground and sphere contacts; see docs/STATUS.md for unfinished physics.\n"; }
  catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}

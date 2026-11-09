#include "fft/c_api.h"
#include "fft/io/SceneIO.hpp"
#include <cstdio>
#include <stdexcept>
extern "C" int fft_run_module(const char* module,const char* scene,const char* cache,char* error,size_t capacity) {
  try { if(!module || !scene || !cache) throw std::runtime_error("Null API argument"); fft::simulateToFile(scene,cache,module); if(error && capacity) error[0]=0; return 0; }
  catch(const std::exception& e) { if(error && capacity) std::snprintf(error,capacity,"%s",e.what()); return 1; }
  catch(...) { if(error && capacity) std::snprintf(error,capacity,"Unknown C++ error"); return 2; }
}
extern "C" const char* fft_version(void) { return "0.1.0"; }

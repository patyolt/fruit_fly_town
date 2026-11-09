#include "check.hpp"
#include "fft/c_api.h"
#include <cstring>
int main() {
 char error[128]; require(fft_run_module(nullptr,nullptr,nullptr,error,sizeof error)!=0,"C ABI null checks missing");
 require(std::strlen(error)>0,"C API error lost");
 char tiny[1]={'x'}; fft_run_module(nullptr,nullptr,nullptr,tiny,1); require(tiny[0]==0,"Error buffer not terminated");
 require(std::strcmp(fft_version(),"0.1.0")==0,"Wrong ABI version");
}

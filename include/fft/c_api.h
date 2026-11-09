#ifndef FFT_C_API_H
#define FFT_C_API_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* No C++ types cross this ABI. Returns 0 on success; writes an error on failure.
   module: all, rigid, fly, fruit; fluid/deformable report not implemented. */
int fft_run_module(const char* module,const char* scene_path,const char* cache_path,char* error,size_t error_capacity);
const char* fft_version(void);
#ifdef __cplusplus
}
#endif
#endif

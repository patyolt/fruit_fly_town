#ifndef FFT_C_API_H
#define FFT_C_API_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Run one physics module on a scene and write the animation JSON. No C++ types or
   exceptions cross this boundary. module: all, rigid, fly, fruit, fluid, deformable.
   Returns 0 on success; otherwise writes a terminated message into error. */
int fft_run_module(const char* module, const char* scene_path, const char* animation_path, char* error, size_t error_capacity);
#ifdef __cplusplus
}
#endif
#endif

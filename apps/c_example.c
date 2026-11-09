/* Plain C program calling one physics module through the C API. */
#include "fft/c_api.h"
#include <stdio.h>
int main(int argc, char** argv) {
  if (argc != 4) { fprintf(stderr, "Usage: fft_c_example module scene.json animation.json\n"); return 2; }
  char error[1024];
  int code = fft_run_module(argv[1], argv[2], argv[3], error, sizeof error);
  if (code) fprintf(stderr, "%s\n", error);
  return code;
}

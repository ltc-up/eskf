#include <cuda_runtime.h>
#include <cstdio>
int main(){int n=0;auto e=cudaGetDeviceCount(&n);if(e!=cudaSuccess||n<1){fprintf(stderr,"CUDA init: %s devices=%d\n",cudaGetErrorString(e),n);return 1;}
e=cudaFree(nullptr);if(e!=cudaSuccess)return 2;cudaDeviceProp p{};cudaGetDeviceProperties(&p,0);printf("CUDA Runtime device=%s compute=%d.%d\n",p.name,p.major,p.minor);return 0;}

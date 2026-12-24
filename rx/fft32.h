#pragma once
#ifdef __XTENSA__
DRAM_ATTR const float g_tw32[60] = {
    0.707106781f, -0.707106781f, 0.923879533f, -0.382683432f, -0.382683432f, -0.923879533f,
    0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f,
    0.382683432f, -0.923879533f, -0.923879533f, -0.382683432f, 0.707106781f, -0.707106781f,
    0.923879533f, -0.382683432f, -0.382683432f, -0.923879533f, 0.707106781f, -0.707106781f,
    -0.707106781f, -0.707106781f, -0.707106781f, -0.707106781f, 0.382683432f, -0.923879533f,
    -0.923879533f, -0.382683432f, 0.980785280f, -0.195090322f, 0.923879533f, -0.382683432f,
    0.831469612f, -0.555570233f, 0.707106781f, -0.707106781f, 0.555570233f, -0.831469612f,
    0.382683432f, -0.923879533f, 0.195090322f, -0.980785280f, -0.195090322f, -0.980785280f,
    -0.382683432f, -0.923879533f, -0.555570233f, -0.831469612f, -0.707106781f, -0.707106781f,
    -0.831469612f, -0.555570233f, -0.923879533f, -0.382683432f, -0.980785280f, -0.195090322f
};

__attribute__((noinline)) void IRAM_ATTR fft32Asm(const float* inR, const float* inI, float* outR, float* outI) {
    __asm__ __volatile__(
        "lsi f0, %[ir], 0\n"
        "lsi f4, %[ii], 0\n"
        "lsi f1, %[ir], 64\n"
        "lsi f5, %[ii], 64\n"
        "lsi f2, %[ir], 32\n"
        "lsi f6, %[ii], 32\n"
        "lsi f3, %[ir], 96\n"
        "lsi f7, %[ii], 96\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 0\n"
        "ssi f4, %[xi], 0\n"
        "ssi f1, %[xr], 4\n"
        "ssi f5, %[xi], 4\n"
        "ssi f2, %[xr], 8\n"
        "ssi f6, %[xi], 8\n"
        "ssi f3, %[xr], 12\n"
        "ssi f7, %[xi], 12\n"
        "lsi f0, %[ir], 16\n"
        "lsi f4, %[ii], 16\n"
        "lsi f1, %[ir], 80\n"
        "lsi f5, %[ii], 80\n"
        "lsi f2, %[ir], 48\n"
        "lsi f6, %[ii], 48\n"
        "lsi f3, %[ir], 112\n"
        "lsi f7, %[ii], 112\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 16\n"
        "ssi f4, %[xi], 16\n"
        "ssi f1, %[xr], 20\n"
        "ssi f5, %[xi], 20\n"
        "ssi f2, %[xr], 24\n"
        "ssi f6, %[xi], 24\n"
        "ssi f3, %[xr], 28\n"
        "ssi f7, %[xi], 28\n"
        "lsi f0, %[ir], 8\n"
        "lsi f4, %[ii], 8\n"
        "lsi f1, %[ir], 72\n"
        "lsi f5, %[ii], 72\n"
        "lsi f2, %[ir], 40\n"
        "lsi f6, %[ii], 40\n"
        "lsi f3, %[ir], 104\n"
        "lsi f7, %[ii], 104\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 32\n"
        "ssi f4, %[xi], 32\n"
        "ssi f1, %[xr], 36\n"
        "ssi f5, %[xi], 36\n"
        "ssi f2, %[xr], 40\n"
        "ssi f6, %[xi], 40\n"
        "ssi f3, %[xr], 44\n"
        "ssi f7, %[xi], 44\n"
        "lsi f0, %[ir], 24\n"
        "lsi f4, %[ii], 24\n"
        "lsi f1, %[ir], 88\n"
        "lsi f5, %[ii], 88\n"
        "lsi f2, %[ir], 56\n"
        "lsi f6, %[ii], 56\n"
        "lsi f3, %[ir], 120\n"
        "lsi f7, %[ii], 120\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 48\n"
        "ssi f4, %[xi], 48\n"
        "ssi f1, %[xr], 52\n"
        "ssi f5, %[xi], 52\n"
        "ssi f2, %[xr], 56\n"
        "ssi f6, %[xi], 56\n"
        "ssi f3, %[xr], 60\n"
        "ssi f7, %[xi], 60\n"
        "lsi f0, %[ir], 4\n"
        "lsi f4, %[ii], 4\n"
        "lsi f1, %[ir], 68\n"
        "lsi f5, %[ii], 68\n"
        "lsi f2, %[ir], 36\n"
        "lsi f6, %[ii], 36\n"
        "lsi f3, %[ir], 100\n"
        "lsi f7, %[ii], 100\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 64\n"
        "ssi f4, %[xi], 64\n"
        "ssi f1, %[xr], 68\n"
        "ssi f5, %[xi], 68\n"
        "ssi f2, %[xr], 72\n"
        "ssi f6, %[xi], 72\n"
        "ssi f3, %[xr], 76\n"
        "ssi f7, %[xi], 76\n"
        "lsi f0, %[ir], 20\n"
        "lsi f4, %[ii], 20\n"
        "lsi f1, %[ir], 84\n"
        "lsi f5, %[ii], 84\n"
        "lsi f2, %[ir], 52\n"
        "lsi f6, %[ii], 52\n"
        "lsi f3, %[ir], 116\n"
        "lsi f7, %[ii], 116\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 80\n"
        "ssi f4, %[xi], 80\n"
        "ssi f1, %[xr], 84\n"
        "ssi f5, %[xi], 84\n"
        "ssi f2, %[xr], 88\n"
        "ssi f6, %[xi], 88\n"
        "ssi f3, %[xr], 92\n"
        "ssi f7, %[xi], 92\n"
        "lsi f0, %[ir], 12\n"
        "lsi f4, %[ii], 12\n"
        "lsi f1, %[ir], 76\n"
        "lsi f5, %[ii], 76\n"
        "lsi f2, %[ir], 44\n"
        "lsi f6, %[ii], 44\n"
        "lsi f3, %[ir], 108\n"
        "lsi f7, %[ii], 108\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 96\n"
        "ssi f4, %[xi], 96\n"
        "ssi f1, %[xr], 100\n"
        "ssi f5, %[xi], 100\n"
        "ssi f2, %[xr], 104\n"
        "ssi f6, %[xi], 104\n"
        "ssi f3, %[xr], 108\n"
        "ssi f7, %[xi], 108\n"
        "lsi f0, %[ir], 28\n"
        "lsi f4, %[ii], 28\n"
        "lsi f1, %[ir], 92\n"
        "lsi f5, %[ii], 92\n"
        "lsi f2, %[ir], 60\n"
        "lsi f6, %[ii], 60\n"
        "lsi f3, %[ir], 124\n"
        "lsi f7, %[ii], 124\n"
        "add.s f8, f0, f1\n"
        "add.s f12, f4, f5\n"
        "sub.s f9, f0, f1\n"
        "sub.s f13, f4, f5\n"
        "add.s f10, f2, f3\n"
        "add.s f14, f6, f7\n"
        "sub.s f11, f2, f3\n"
        "sub.s f15, f6, f7\n"
        "add.s f0, f8, f10\n"
        "add.s f4, f12, f14\n"
        "add.s f1, f9, f15\n"
        "sub.s f5, f13, f11\n"
        "sub.s f2, f8, f10\n"
        "sub.s f6, f12, f14\n"
        "sub.s f3, f9, f15\n"
        "add.s f7, f13, f11\n"
        "ssi f0, %[xr], 112\n"
        "ssi f4, %[xi], 112\n"
        "ssi f1, %[xr], 116\n"
        "ssi f5, %[xi], 116\n"
        "ssi f2, %[xr], 120\n"
        "ssi f6, %[xi], 120\n"
        "ssi f3, %[xr], 124\n"
        "ssi f7, %[xi], 124\n"
        "lsi f0, %[xr], 0\n"
        "lsi f4, %[xi], 0\n"
        "lsi f1, %[xr], 16\n"
        "lsi f5, %[xi], 16\n"
        "lsi f2, %[xr], 32\n"
        "lsi f6, %[xi], 32\n"
        "lsi f3, %[xr], 48\n"
        "lsi f7, %[xi], 48\n"
        "sub.s f15, f0, f1\n"
        "sub.s f14, f4, f5\n"
        "add.s f0, f0, f1\n"
        "add.s f4, f4, f5\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f3\n"
        "sub.s f14, f6, f7\n"
        "add.s f2, f2, f3\n"
        "add.s f6, f6, f7\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "sub.s f15, f0, f2\n"
        "sub.s f14, f4, f6\n"
        "add.s f0, f0, f2\n"
        "add.s f4, f4, f6\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "sub.s f15, f1, f7\n"
        "add.s f14, f5, f3\n"
        "add.s f1, f1, f7\n"
        "sub.s f5, f5, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "ssi f0, %[xr], 0\n"
        "ssi f4, %[xi], 0\n"
        "ssi f1, %[xr], 16\n"
        "ssi f5, %[xi], 16\n"
        "ssi f2, %[xr], 32\n"
        "ssi f6, %[xi], 32\n"
        "ssi f3, %[xr], 48\n"
        "ssi f7, %[xi], 48\n"
        "lsi f0, %[xr], 4\n"
        "lsi f4, %[xi], 4\n"
        "lsi f1, %[xr], 20\n"
        "lsi f5, %[xi], 20\n"
        "lsi f2, %[xr], 36\n"
        "lsi f6, %[xi], 36\n"
        "lsi f3, %[xr], 52\n"
        "lsi f7, %[xi], 52\n"
        "lsi f8, %[tw], 0\n"
        "lsi f9, %[tw], 4\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 8\n"
        "lsi f9, %[tw], 12\n"
        "lsi f10, %[tw], 16\n"
        "lsi f11, %[tw], 20\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 4\n"
        "ssi f4, %[xi], 4\n"
        "ssi f1, %[xr], 20\n"
        "ssi f5, %[xi], 20\n"
        "ssi f2, %[xr], 36\n"
        "ssi f6, %[xi], 36\n"
        "ssi f3, %[xr], 52\n"
        "ssi f7, %[xi], 52\n"
        "lsi f0, %[xr], 8\n"
        "lsi f4, %[xi], 8\n"
        "lsi f1, %[xr], 24\n"
        "lsi f5, %[xi], 24\n"
        "lsi f2, %[xr], 40\n"
        "lsi f6, %[xi], 40\n"
        "lsi f3, %[xr], 56\n"
        "lsi f7, %[xi], 56\n"
        "sub.s f15, f0, f5\n"
        "add.s f14, f4, f1\n"
        "add.s f0, f0, f5\n"
        "sub.s f4, f4, f1\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f7\n"
        "add.s f14, f6, f3\n"
        "add.s f2, f2, f7\n"
        "sub.s f6, f6, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "lsi f8, %[tw], 24\n"
        "lsi f9, %[tw], 28\n"
        "lsi f10, %[tw], 32\n"
        "lsi f11, %[tw], 36\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 8\n"
        "ssi f4, %[xi], 8\n"
        "ssi f1, %[xr], 24\n"
        "ssi f5, %[xi], 24\n"
        "ssi f2, %[xr], 40\n"
        "ssi f6, %[xi], 40\n"
        "ssi f3, %[xr], 56\n"
        "ssi f7, %[xi], 56\n"
        "lsi f0, %[xr], 12\n"
        "lsi f4, %[xi], 12\n"
        "lsi f1, %[xr], 28\n"
        "lsi f5, %[xi], 28\n"
        "lsi f2, %[xr], 44\n"
        "lsi f6, %[xi], 44\n"
        "lsi f3, %[xr], 60\n"
        "lsi f7, %[xi], 60\n"
        "lsi f8, %[tw], 40\n"
        "lsi f9, %[tw], 44\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 48\n"
        "lsi f9, %[tw], 52\n"
        "lsi f10, %[tw], 56\n"
        "lsi f11, %[tw], 60\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 12\n"
        "ssi f4, %[xi], 12\n"
        "ssi f1, %[xr], 28\n"
        "ssi f5, %[xi], 28\n"
        "ssi f2, %[xr], 44\n"
        "ssi f6, %[xi], 44\n"
        "ssi f3, %[xr], 60\n"
        "ssi f7, %[xi], 60\n"
        "lsi f0, %[xr], 64\n"
        "lsi f4, %[xi], 64\n"
        "lsi f1, %[xr], 80\n"
        "lsi f5, %[xi], 80\n"
        "lsi f2, %[xr], 96\n"
        "lsi f6, %[xi], 96\n"
        "lsi f3, %[xr], 112\n"
        "lsi f7, %[xi], 112\n"
        "sub.s f15, f0, f1\n"
        "sub.s f14, f4, f5\n"
        "add.s f0, f0, f1\n"
        "add.s f4, f4, f5\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f3\n"
        "sub.s f14, f6, f7\n"
        "add.s f2, f2, f3\n"
        "add.s f6, f6, f7\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "sub.s f15, f0, f2\n"
        "sub.s f14, f4, f6\n"
        "add.s f0, f0, f2\n"
        "add.s f4, f4, f6\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "sub.s f15, f1, f7\n"
        "add.s f14, f5, f3\n"
        "add.s f1, f1, f7\n"
        "sub.s f5, f5, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "ssi f0, %[xr], 64\n"
        "ssi f4, %[xi], 64\n"
        "ssi f1, %[xr], 80\n"
        "ssi f5, %[xi], 80\n"
        "ssi f2, %[xr], 96\n"
        "ssi f6, %[xi], 96\n"
        "ssi f3, %[xr], 112\n"
        "ssi f7, %[xi], 112\n"
        "lsi f0, %[xr], 68\n"
        "lsi f4, %[xi], 68\n"
        "lsi f1, %[xr], 84\n"
        "lsi f5, %[xi], 84\n"
        "lsi f2, %[xr], 100\n"
        "lsi f6, %[xi], 100\n"
        "lsi f3, %[xr], 116\n"
        "lsi f7, %[xi], 116\n"
        "lsi f8, %[tw], 64\n"
        "lsi f9, %[tw], 68\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 72\n"
        "lsi f9, %[tw], 76\n"
        "lsi f10, %[tw], 80\n"
        "lsi f11, %[tw], 84\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 68\n"
        "ssi f4, %[xi], 68\n"
        "ssi f1, %[xr], 84\n"
        "ssi f5, %[xi], 84\n"
        "ssi f2, %[xr], 100\n"
        "ssi f6, %[xi], 100\n"
        "ssi f3, %[xr], 116\n"
        "ssi f7, %[xi], 116\n"
        "lsi f0, %[xr], 72\n"
        "lsi f4, %[xi], 72\n"
        "lsi f1, %[xr], 88\n"
        "lsi f5, %[xi], 88\n"
        "lsi f2, %[xr], 104\n"
        "lsi f6, %[xi], 104\n"
        "lsi f3, %[xr], 120\n"
        "lsi f7, %[xi], 120\n"
        "sub.s f15, f0, f5\n"
        "add.s f14, f4, f1\n"
        "add.s f0, f0, f5\n"
        "sub.s f4, f4, f1\n"
        "mov.s f1, f15\n"
        "mov.s f5, f14\n"
        "sub.s f15, f2, f7\n"
        "add.s f14, f6, f3\n"
        "add.s f2, f2, f7\n"
        "sub.s f6, f6, f3\n"
        "mov.s f3, f15\n"
        "mov.s f7, f14\n"
        "lsi f8, %[tw], 88\n"
        "lsi f9, %[tw], 92\n"
        "lsi f10, %[tw], 96\n"
        "lsi f11, %[tw], 100\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 72\n"
        "ssi f4, %[xi], 72\n"
        "ssi f1, %[xr], 88\n"
        "ssi f5, %[xi], 88\n"
        "ssi f2, %[xr], 104\n"
        "ssi f6, %[xi], 104\n"
        "ssi f3, %[xr], 120\n"
        "ssi f7, %[xi], 120\n"
        "lsi f0, %[xr], 76\n"
        "lsi f4, %[xi], 76\n"
        "lsi f1, %[xr], 92\n"
        "lsi f5, %[xi], 92\n"
        "lsi f2, %[xr], 108\n"
        "lsi f6, %[xi], 108\n"
        "lsi f3, %[xr], 124\n"
        "lsi f7, %[xi], 124\n"
        "lsi f8, %[tw], 104\n"
        "lsi f9, %[tw], 108\n"
        "mul.s f10, f1, f8\n"
        "mul.s f11, f1, f9\n"
        "mul.s f12, f3, f8\n"
        "mul.s f13, f3, f9\n"
        "msub.s f10, f5, f9\n"
        "madd.s f11, f5, f8\n"
        "msub.s f12, f7, f9\n"
        "madd.s f13, f7, f8\n"
        "sub.s f1, f0, f10\n"
        "sub.s f5, f4, f11\n"
        "add.s f0, f0, f10\n"
        "add.s f4, f4, f11\n"
        "sub.s f3, f2, f12\n"
        "sub.s f7, f6, f13\n"
        "add.s f2, f2, f12\n"
        "add.s f6, f6, f13\n"
        "lsi f8, %[tw], 112\n"
        "lsi f9, %[tw], 116\n"
        "lsi f10, %[tw], 120\n"
        "lsi f11, %[tw], 124\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 76\n"
        "ssi f4, %[xi], 76\n"
        "ssi f1, %[xr], 92\n"
        "ssi f5, %[xi], 92\n"
        "ssi f2, %[xr], 108\n"
        "ssi f6, %[xi], 108\n"
        "ssi f3, %[xr], 124\n"
        "ssi f7, %[xi], 124\n"
        "lsi f0, %[xr], 0\n"
        "lsi f4, %[xi], 0\n"
        "lsi f1, %[xr], 4\n"
        "lsi f5, %[xi], 4\n"
        "lsi f2, %[xr], 64\n"
        "lsi f6, %[xi], 64\n"
        "lsi f3, %[xr], 68\n"
        "lsi f7, %[xi], 68\n"
        "lsi f8, %[tw], 128\n"
        "lsi f9, %[tw], 132\n"
        "mul.s f10, f3, f8\n"
        "mul.s f11, f3, f9\n"
        "msub.s f10, f7, f9\n"
        "madd.s f11, f7, f8\n"
        "sub.s f3, f1, f10\n"
        "sub.s f7, f5, f11\n"
        "add.s f1, f1, f10\n"
        "add.s f5, f5, f11\n"
        "sub.s f15, f0, f2\n"
        "sub.s f14, f4, f6\n"
        "add.s f0, f0, f2\n"
        "add.s f4, f4, f6\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "ssi f0, %[xr], 0\n"
        "ssi f4, %[xi], 0\n"
        "ssi f1, %[xr], 4\n"
        "ssi f5, %[xi], 4\n"
        "ssi f2, %[xr], 64\n"
        "ssi f6, %[xi], 64\n"
        "ssi f3, %[xr], 68\n"
        "ssi f7, %[xi], 68\n"
        "lsi f0, %[xr], 8\n"
        "lsi f4, %[xi], 8\n"
        "lsi f1, %[xr], 12\n"
        "lsi f5, %[xi], 12\n"
        "lsi f2, %[xr], 72\n"
        "lsi f6, %[xi], 72\n"
        "lsi f3, %[xr], 76\n"
        "lsi f7, %[xi], 76\n"
        "lsi f8, %[tw], 136\n"
        "lsi f9, %[tw], 140\n"
        "lsi f10, %[tw], 144\n"
        "lsi f11, %[tw], 148\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 8\n"
        "ssi f4, %[xi], 8\n"
        "ssi f1, %[xr], 12\n"
        "ssi f5, %[xi], 12\n"
        "ssi f2, %[xr], 72\n"
        "ssi f6, %[xi], 72\n"
        "ssi f3, %[xr], 76\n"
        "ssi f7, %[xi], 76\n"
        "lsi f0, %[xr], 16\n"
        "lsi f4, %[xi], 16\n"
        "lsi f1, %[xr], 20\n"
        "lsi f5, %[xi], 20\n"
        "lsi f2, %[xr], 80\n"
        "lsi f6, %[xi], 80\n"
        "lsi f3, %[xr], 84\n"
        "lsi f7, %[xi], 84\n"
        "lsi f8, %[tw], 152\n"
        "lsi f9, %[tw], 156\n"
        "lsi f10, %[tw], 160\n"
        "lsi f11, %[tw], 164\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 16\n"
        "ssi f4, %[xi], 16\n"
        "ssi f1, %[xr], 20\n"
        "ssi f5, %[xi], 20\n"
        "ssi f2, %[xr], 80\n"
        "ssi f6, %[xi], 80\n"
        "ssi f3, %[xr], 84\n"
        "ssi f7, %[xi], 84\n"
        "lsi f0, %[xr], 24\n"
        "lsi f4, %[xi], 24\n"
        "lsi f1, %[xr], 28\n"
        "lsi f5, %[xi], 28\n"
        "lsi f2, %[xr], 88\n"
        "lsi f6, %[xi], 88\n"
        "lsi f3, %[xr], 92\n"
        "lsi f7, %[xi], 92\n"
        "lsi f8, %[tw], 168\n"
        "lsi f9, %[tw], 172\n"
        "lsi f10, %[tw], 176\n"
        "lsi f11, %[tw], 180\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 24\n"
        "ssi f4, %[xi], 24\n"
        "ssi f1, %[xr], 28\n"
        "ssi f5, %[xi], 28\n"
        "ssi f2, %[xr], 88\n"
        "ssi f6, %[xi], 88\n"
        "ssi f3, %[xr], 92\n"
        "ssi f7, %[xi], 92\n"
        "lsi f0, %[xr], 32\n"
        "lsi f4, %[xi], 32\n"
        "lsi f1, %[xr], 36\n"
        "lsi f5, %[xi], 36\n"
        "lsi f2, %[xr], 96\n"
        "lsi f6, %[xi], 96\n"
        "lsi f3, %[xr], 100\n"
        "lsi f7, %[xi], 100\n"
        "lsi f8, %[tw], 184\n"
        "lsi f9, %[tw], 188\n"
        "mul.s f10, f3, f8\n"
        "mul.s f11, f3, f9\n"
        "msub.s f10, f7, f9\n"
        "madd.s f11, f7, f8\n"
        "sub.s f3, f1, f10\n"
        "sub.s f7, f5, f11\n"
        "add.s f1, f1, f10\n"
        "add.s f5, f5, f11\n"
        "sub.s f15, f0, f6\n"
        "add.s f14, f4, f2\n"
        "add.s f0, f0, f6\n"
        "sub.s f4, f4, f2\n"
        "mov.s f2, f15\n"
        "mov.s f6, f14\n"
        "ssi f0, %[xr], 32\n"
        "ssi f4, %[xi], 32\n"
        "ssi f1, %[xr], 36\n"
        "ssi f5, %[xi], 36\n"
        "ssi f2, %[xr], 96\n"
        "ssi f6, %[xi], 96\n"
        "ssi f3, %[xr], 100\n"
        "ssi f7, %[xi], 100\n"
        "lsi f0, %[xr], 40\n"
        "lsi f4, %[xi], 40\n"
        "lsi f1, %[xr], 44\n"
        "lsi f5, %[xi], 44\n"
        "lsi f2, %[xr], 104\n"
        "lsi f6, %[xi], 104\n"
        "lsi f3, %[xr], 108\n"
        "lsi f7, %[xi], 108\n"
        "lsi f8, %[tw], 192\n"
        "lsi f9, %[tw], 196\n"
        "lsi f10, %[tw], 200\n"
        "lsi f11, %[tw], 204\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 40\n"
        "ssi f4, %[xi], 40\n"
        "ssi f1, %[xr], 44\n"
        "ssi f5, %[xi], 44\n"
        "ssi f2, %[xr], 104\n"
        "ssi f6, %[xi], 104\n"
        "ssi f3, %[xr], 108\n"
        "ssi f7, %[xi], 108\n"
        "lsi f0, %[xr], 48\n"
        "lsi f4, %[xi], 48\n"
        "lsi f1, %[xr], 52\n"
        "lsi f5, %[xi], 52\n"
        "lsi f2, %[xr], 112\n"
        "lsi f6, %[xi], 112\n"
        "lsi f3, %[xr], 116\n"
        "lsi f7, %[xi], 116\n"
        "lsi f8, %[tw], 208\n"
        "lsi f9, %[tw], 212\n"
        "lsi f10, %[tw], 216\n"
        "lsi f11, %[tw], 220\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 48\n"
        "ssi f4, %[xi], 48\n"
        "ssi f1, %[xr], 52\n"
        "ssi f5, %[xi], 52\n"
        "ssi f2, %[xr], 112\n"
        "ssi f6, %[xi], 112\n"
        "ssi f3, %[xr], 116\n"
        "ssi f7, %[xi], 116\n"
        "lsi f0, %[xr], 56\n"
        "lsi f4, %[xi], 56\n"
        "lsi f1, %[xr], 60\n"
        "lsi f5, %[xi], 60\n"
        "lsi f2, %[xr], 120\n"
        "lsi f6, %[xi], 120\n"
        "lsi f3, %[xr], 124\n"
        "lsi f7, %[xi], 124\n"
        "lsi f8, %[tw], 224\n"
        "lsi f9, %[tw], 228\n"
        "lsi f10, %[tw], 232\n"
        "lsi f11, %[tw], 236\n"
        "mul.s f12, f2, f8\n"
        "mul.s f13, f2, f9\n"
        "mul.s f14, f3, f10\n"
        "mul.s f15, f3, f11\n"
        "msub.s f12, f6, f9\n"
        "madd.s f13, f6, f8\n"
        "msub.s f14, f7, f11\n"
        "madd.s f15, f7, f10\n"
        "sub.s f2, f0, f12\n"
        "sub.s f6, f4, f13\n"
        "add.s f0, f0, f12\n"
        "add.s f4, f4, f13\n"
        "sub.s f3, f1, f14\n"
        "sub.s f7, f5, f15\n"
        "add.s f1, f1, f14\n"
        "add.s f5, f5, f15\n"
        "ssi f0, %[xr], 56\n"
        "ssi f4, %[xi], 56\n"
        "ssi f1, %[xr], 60\n"
        "ssi f5, %[xi], 60\n"
        "ssi f2, %[xr], 120\n"
        "ssi f6, %[xi], 120\n"
        "ssi f3, %[xr], 124\n"
        "ssi f7, %[xi], 124\n"
        :
        : [ir] "a"(inR), [ii] "a"(inI), [xr] "a"(outR), [xi] "a"(outI), [tw] "a"(g_tw32)
        : "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9", "f10", "f11", "f12", "f13", "f14", "f15", "memory");
}
#endif

__attribute__((optimize("O3"))) void dcFft32(float* re, float* im) {
    float r0 = re[0], i0 = im[0];
    float r1 = re[1], i1 = im[1];
    float r2 = re[2], i2 = im[2];
    float r3 = re[3], i3 = im[3];
    float r4 = re[4], i4 = im[4];
    float r5 = re[5], i5 = im[5];
    float r6 = re[6], i6 = im[6];
    float r7 = re[7], i7 = im[7];
    float r8 = re[8], i8 = im[8];
    float r9 = re[9], i9 = im[9];
    float r10 = re[10], i10 = im[10];
    float r11 = re[11], i11 = im[11];
    float r12 = re[12], i12 = im[12];
    float r13 = re[13], i13 = im[13];
    float r14 = re[14], i14 = im[14];
    float r15 = re[15], i15 = im[15];
    float r16 = re[16], i16 = im[16];
    float r17 = re[17], i17 = im[17];
    float r18 = re[18], i18 = im[18];
    float r19 = re[19], i19 = im[19];
    float r20 = re[20], i20 = im[20];
    float r21 = re[21], i21 = im[21];
    float r22 = re[22], i22 = im[22];
    float r23 = re[23], i23 = im[23];
    float r24 = re[24], i24 = im[24];
    float r25 = re[25], i25 = im[25];
    float r26 = re[26], i26 = im[26];
    float r27 = re[27], i27 = im[27];
    float r28 = re[28], i28 = im[28];
    float r29 = re[29], i29 = im[29];
    float r30 = re[30], i30 = im[30];
    float r31 = re[31], i31 = im[31];
    float tr, ti;
    tr = r1; ti = i1;
    r1 = r0 - tr; i1 = i0 - ti; r0 += tr; i0 += ti;
    tr = r3; ti = i3;
    r3 = r2 - tr; i3 = i2 - ti; r2 += tr; i2 += ti;
    tr = r5; ti = i5;
    r5 = r4 - tr; i5 = i4 - ti; r4 += tr; i4 += ti;
    tr = r7; ti = i7;
    r7 = r6 - tr; i7 = i6 - ti; r6 += tr; i6 += ti;
    tr = r9; ti = i9;
    r9 = r8 - tr; i9 = i8 - ti; r8 += tr; i8 += ti;
    tr = r11; ti = i11;
    r11 = r10 - tr; i11 = i10 - ti; r10 += tr; i10 += ti;
    tr = r13; ti = i13;
    r13 = r12 - tr; i13 = i12 - ti; r12 += tr; i12 += ti;
    tr = r15; ti = i15;
    r15 = r14 - tr; i15 = i14 - ti; r14 += tr; i14 += ti;
    tr = r17; ti = i17;
    r17 = r16 - tr; i17 = i16 - ti; r16 += tr; i16 += ti;
    tr = r19; ti = i19;
    r19 = r18 - tr; i19 = i18 - ti; r18 += tr; i18 += ti;
    tr = r21; ti = i21;
    r21 = r20 - tr; i21 = i20 - ti; r20 += tr; i20 += ti;
    tr = r23; ti = i23;
    r23 = r22 - tr; i23 = i22 - ti; r22 += tr; i22 += ti;
    tr = r25; ti = i25;
    r25 = r24 - tr; i25 = i24 - ti; r24 += tr; i24 += ti;
    tr = r27; ti = i27;
    r27 = r26 - tr; i27 = i26 - ti; r26 += tr; i26 += ti;
    tr = r29; ti = i29;
    r29 = r28 - tr; i29 = i28 - ti; r28 += tr; i28 += ti;
    tr = r31; ti = i31;
    r31 = r30 - tr; i31 = i30 - ti; r30 += tr; i30 += ti;
    tr = r2; ti = i2;
    r2 = r0 - tr; i2 = i0 - ti; r0 += tr; i0 += ti;
    tr = i3; ti = -r3;
    r3 = r1 - tr; i3 = i1 - ti; r1 += tr; i1 += ti;
    tr = r6; ti = i6;
    r6 = r4 - tr; i6 = i4 - ti; r4 += tr; i4 += ti;
    tr = i7; ti = -r7;
    r7 = r5 - tr; i7 = i5 - ti; r5 += tr; i5 += ti;
    tr = r10; ti = i10;
    r10 = r8 - tr; i10 = i8 - ti; r8 += tr; i8 += ti;
    tr = i11; ti = -r11;
    r11 = r9 - tr; i11 = i9 - ti; r9 += tr; i9 += ti;
    tr = r14; ti = i14;
    r14 = r12 - tr; i14 = i12 - ti; r12 += tr; i12 += ti;
    tr = i15; ti = -r15;
    r15 = r13 - tr; i15 = i13 - ti; r13 += tr; i13 += ti;
    tr = r18; ti = i18;
    r18 = r16 - tr; i18 = i16 - ti; r16 += tr; i16 += ti;
    tr = i19; ti = -r19;
    r19 = r17 - tr; i19 = i17 - ti; r17 += tr; i17 += ti;
    tr = r22; ti = i22;
    r22 = r20 - tr; i22 = i20 - ti; r20 += tr; i20 += ti;
    tr = i23; ti = -r23;
    r23 = r21 - tr; i23 = i21 - ti; r21 += tr; i21 += ti;
    tr = r26; ti = i26;
    r26 = r24 - tr; i26 = i24 - ti; r24 += tr; i24 += ti;
    tr = i27; ti = -r27;
    r27 = r25 - tr; i27 = i25 - ti; r25 += tr; i25 += ti;
    tr = r30; ti = i30;
    r30 = r28 - tr; i30 = i28 - ti; r28 += tr; i28 += ti;
    tr = i31; ti = -r31;
    r31 = r29 - tr; i31 = i29 - ti; r29 += tr; i29 += ti;
    tr = r4; ti = i4;
    r4 = r0 - tr; i4 = i0 - ti; r0 += tr; i0 += ti;
    tr = 0.707106781f * (r5 + i5); ti = 0.707106781f * (i5 - r5);
    r5 = r1 - tr; i5 = i1 - ti; r1 += tr; i1 += ti;
    tr = i6; ti = -r6;
    r6 = r2 - tr; i6 = i2 - ti; r2 += tr; i2 += ti;
    tr = 0.707106781f * (i7 - r7); ti = -0.707106781f * (r7 + i7);
    r7 = r3 - tr; i7 = i3 - ti; r3 += tr; i3 += ti;
    tr = r12; ti = i12;
    r12 = r8 - tr; i12 = i8 - ti; r8 += tr; i8 += ti;
    tr = 0.707106781f * (r13 + i13); ti = 0.707106781f * (i13 - r13);
    r13 = r9 - tr; i13 = i9 - ti; r9 += tr; i9 += ti;
    tr = i14; ti = -r14;
    r14 = r10 - tr; i14 = i10 - ti; r10 += tr; i10 += ti;
    tr = 0.707106781f * (i15 - r15); ti = -0.707106781f * (r15 + i15);
    r15 = r11 - tr; i15 = i11 - ti; r11 += tr; i11 += ti;
    tr = r20; ti = i20;
    r20 = r16 - tr; i20 = i16 - ti; r16 += tr; i16 += ti;
    tr = 0.707106781f * (r21 + i21); ti = 0.707106781f * (i21 - r21);
    r21 = r17 - tr; i21 = i17 - ti; r17 += tr; i17 += ti;
    tr = i22; ti = -r22;
    r22 = r18 - tr; i22 = i18 - ti; r18 += tr; i18 += ti;
    tr = 0.707106781f * (i23 - r23); ti = -0.707106781f * (r23 + i23);
    r23 = r19 - tr; i23 = i19 - ti; r19 += tr; i19 += ti;
    tr = r28; ti = i28;
    r28 = r24 - tr; i28 = i24 - ti; r24 += tr; i24 += ti;
    tr = 0.707106781f * (r29 + i29); ti = 0.707106781f * (i29 - r29);
    r29 = r25 - tr; i29 = i25 - ti; r25 += tr; i25 += ti;
    tr = i30; ti = -r30;
    r30 = r26 - tr; i30 = i26 - ti; r26 += tr; i26 += ti;
    tr = 0.707106781f * (i31 - r31); ti = -0.707106781f * (r31 + i31);
    r31 = r27 - tr; i31 = i27 - ti; r27 += tr; i27 += ti;
    tr = r8; ti = i8;
    r8 = r0 - tr; i8 = i0 - ti; r0 += tr; i0 += ti;
    tr = r9 * 0.923879533f - i9 * -0.382683432f; ti = r9 * -0.382683432f + i9 * 0.923879533f;
    r9 = r1 - tr; i9 = i1 - ti; r1 += tr; i1 += ti;
    tr = 0.707106781f * (r10 + i10); ti = 0.707106781f * (i10 - r10);
    r10 = r2 - tr; i10 = i2 - ti; r2 += tr; i2 += ti;
    tr = r11 * 0.382683432f - i11 * -0.923879533f; ti = r11 * -0.923879533f + i11 * 0.382683432f;
    r11 = r3 - tr; i11 = i3 - ti; r3 += tr; i3 += ti;
    tr = i12; ti = -r12;
    r12 = r4 - tr; i12 = i4 - ti; r4 += tr; i4 += ti;
    tr = r13 * -0.382683432f - i13 * -0.923879533f; ti = r13 * -0.923879533f + i13 * -0.382683432f;
    r13 = r5 - tr; i13 = i5 - ti; r5 += tr; i5 += ti;
    tr = 0.707106781f * (i14 - r14); ti = -0.707106781f * (r14 + i14);
    r14 = r6 - tr; i14 = i6 - ti; r6 += tr; i6 += ti;
    tr = r15 * -0.923879533f - i15 * -0.382683432f; ti = r15 * -0.382683432f + i15 * -0.923879533f;
    r15 = r7 - tr; i15 = i7 - ti; r7 += tr; i7 += ti;
    tr = r24; ti = i24;
    r24 = r16 - tr; i24 = i16 - ti; r16 += tr; i16 += ti;
    tr = r25 * 0.923879533f - i25 * -0.382683432f; ti = r25 * -0.382683432f + i25 * 0.923879533f;
    r25 = r17 - tr; i25 = i17 - ti; r17 += tr; i17 += ti;
    tr = 0.707106781f * (r26 + i26); ti = 0.707106781f * (i26 - r26);
    r26 = r18 - tr; i26 = i18 - ti; r18 += tr; i18 += ti;
    tr = r27 * 0.382683432f - i27 * -0.923879533f; ti = r27 * -0.923879533f + i27 * 0.382683432f;
    r27 = r19 - tr; i27 = i19 - ti; r19 += tr; i19 += ti;
    tr = i28; ti = -r28;
    r28 = r20 - tr; i28 = i20 - ti; r20 += tr; i20 += ti;
    tr = r29 * -0.382683432f - i29 * -0.923879533f; ti = r29 * -0.923879533f + i29 * -0.382683432f;
    r29 = r21 - tr; i29 = i21 - ti; r21 += tr; i21 += ti;
    tr = 0.707106781f * (i30 - r30); ti = -0.707106781f * (r30 + i30);
    r30 = r22 - tr; i30 = i22 - ti; r22 += tr; i22 += ti;
    tr = r31 * -0.923879533f - i31 * -0.382683432f; ti = r31 * -0.382683432f + i31 * -0.923879533f;
    r31 = r23 - tr; i31 = i23 - ti; r23 += tr; i23 += ti;
    tr = r16; ti = i16;
    r16 = r0 - tr; i16 = i0 - ti; r0 += tr; i0 += ti;
    tr = r17 * 0.980785280f - i17 * -0.195090322f; ti = r17 * -0.195090322f + i17 * 0.980785280f;
    r17 = r1 - tr; i17 = i1 - ti; r1 += tr; i1 += ti;
    tr = r18 * 0.923879533f - i18 * -0.382683432f; ti = r18 * -0.382683432f + i18 * 0.923879533f;
    r18 = r2 - tr; i18 = i2 - ti; r2 += tr; i2 += ti;
    tr = r19 * 0.831469612f - i19 * -0.555570233f; ti = r19 * -0.555570233f + i19 * 0.831469612f;
    r19 = r3 - tr; i19 = i3 - ti; r3 += tr; i3 += ti;
    tr = 0.707106781f * (r20 + i20); ti = 0.707106781f * (i20 - r20);
    r20 = r4 - tr; i20 = i4 - ti; r4 += tr; i4 += ti;
    tr = r21 * 0.555570233f - i21 * -0.831469612f; ti = r21 * -0.831469612f + i21 * 0.555570233f;
    r21 = r5 - tr; i21 = i5 - ti; r5 += tr; i5 += ti;
    tr = r22 * 0.382683432f - i22 * -0.923879533f; ti = r22 * -0.923879533f + i22 * 0.382683432f;
    r22 = r6 - tr; i22 = i6 - ti; r6 += tr; i6 += ti;
    tr = r23 * 0.195090322f - i23 * -0.980785280f; ti = r23 * -0.980785280f + i23 * 0.195090322f;
    r23 = r7 - tr; i23 = i7 - ti; r7 += tr; i7 += ti;
    tr = i24; ti = -r24;
    r24 = r8 - tr; i24 = i8 - ti; r8 += tr; i8 += ti;
    tr = r25 * -0.195090322f - i25 * -0.980785280f; ti = r25 * -0.980785280f + i25 * -0.195090322f;
    r25 = r9 - tr; i25 = i9 - ti; r9 += tr; i9 += ti;
    tr = r26 * -0.382683432f - i26 * -0.923879533f; ti = r26 * -0.923879533f + i26 * -0.382683432f;
    r26 = r10 - tr; i26 = i10 - ti; r10 += tr; i10 += ti;
    tr = r27 * -0.555570233f - i27 * -0.831469612f; ti = r27 * -0.831469612f + i27 * -0.555570233f;
    r27 = r11 - tr; i27 = i11 - ti; r11 += tr; i11 += ti;
    tr = 0.707106781f * (i28 - r28); ti = -0.707106781f * (r28 + i28);
    r28 = r12 - tr; i28 = i12 - ti; r12 += tr; i12 += ti;
    tr = r29 * -0.831469612f - i29 * -0.555570233f; ti = r29 * -0.555570233f + i29 * -0.831469612f;
    r29 = r13 - tr; i29 = i13 - ti; r13 += tr; i13 += ti;
    tr = r30 * -0.923879533f - i30 * -0.382683432f; ti = r30 * -0.382683432f + i30 * -0.923879533f;
    r30 = r14 - tr; i30 = i14 - ti; r14 += tr; i14 += ti;
    tr = r31 * -0.980785280f - i31 * -0.195090322f; ti = r31 * -0.195090322f + i31 * -0.980785280f;
    r31 = r15 - tr; i31 = i15 - ti; r15 += tr; i15 += ti;
    re[0] = r0; im[0] = i0;
    re[1] = r1; im[1] = i1;
    re[2] = r2; im[2] = i2;
    re[3] = r3; im[3] = i3;
    re[4] = r4; im[4] = i4;
    re[5] = r5; im[5] = i5;
    re[6] = r6; im[6] = i6;
    re[7] = r7; im[7] = i7;
    re[8] = r8; im[8] = i8;
    re[9] = r9; im[9] = i9;
    re[10] = r10; im[10] = i10;
    re[11] = r11; im[11] = i11;
    re[12] = r12; im[12] = i12;
    re[13] = r13; im[13] = i13;
    re[14] = r14; im[14] = i14;
    re[15] = r15; im[15] = i15;
    re[16] = r16; im[16] = i16;
    re[17] = r17; im[17] = i17;
    re[18] = r18; im[18] = i18;
    re[19] = r19; im[19] = i19;
    re[20] = r20; im[20] = i20;
    re[21] = r21; im[21] = i21;
    re[22] = r22; im[22] = i22;
    re[23] = r23; im[23] = i23;
    re[24] = r24; im[24] = i24;
    re[25] = r25; im[25] = i25;
    re[26] = r26; im[26] = i26;
    re[27] = r27; im[27] = i27;
    re[28] = r28; im[28] = i28;
    re[29] = r29; im[29] = i29;
    re[30] = r30; im[30] = i30;
    re[31] = r31; im[31] = i31;
}

void fft32Cpp(const float* inR, const float* inI, float* outR, float* outI) {
    for (int m = 0; m < 32; m++) {
        int r = g_rev32[m];
        outR[r] = inR[m];
        outI[r] = inI[m];
    }
    dcFft32(outR, outI);
}
volatile int g_fftMode = 1;
volatile uint32_t g_fftCmp[2];
volatile uint32_t g_fftDiff[2];
volatile float g_fftRel[2];

__attribute__((noinline)) float fftRel(const float* ar, const float* ai, const float* br, const float* bi) {
    float peak = 1e-30f;
    float err = 0.0f;
    for (int k = 0; k < 32; k++) {
        float m = fabsf(br[k]);
        if (m > peak) peak = m;
        m = fabsf(bi[k]);
        if (m > peak) peak = m;
        float d = fabsf(ar[k] - br[k]);
        if (!(d <= err)) err = d;
        d = fabsf(ai[k] - bi[k]);
        if (!(d <= err)) err = d;
    }
    return err / peak;
}

#ifdef __XTENSA__
__attribute__((noinline)) void fft32Shadow(const float* inR, const float* inI, float* outR, float* outI, bool useAsm) {
    float xr[32];
    float xi[32];
    float* ar = useAsm ? outR : xr;
    float* ai = useAsm ? outI : xi;
    float* cr = useAsm ? xr : outR;
    float* ci = useAsm ? xi : outI;
    fft32Asm(inR, inI, ar, ai);
    fft32Cpp(inR, inI, cr, ci);
    float rel = fftRel(ar, ai, cr, ci);
    int core = xPortGetCoreID();
    g_fftCmp[core] = g_fftCmp[core] + 1;
    if (!(rel <= 1e-5f)) g_fftDiff[core] = g_fftDiff[core] + 1;
    if (!(rel <= g_fftRel[core])) g_fftRel[core] = rel;
}
#endif

inline void fft32(const float* inR, const float* inI, float* outR, float* outI) {
#ifdef __XTENSA__
    int mode = g_fftMode;
    if (mode == 1) {
        fft32Asm(inR, inI, outR, outI);
        return;
    }
    if (mode > 1) {
        fft32Shadow(inR, inI, outR, outI, mode == 2);
        return;
    }
#endif
    fft32Cpp(inR, inI, outR, outI);
}


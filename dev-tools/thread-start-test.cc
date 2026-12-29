// SPDX-License-Identifier: GPL-3.0-or-later
// Run from the repository root on macOS:
//   cmake -S . -B build -DBUILD_SHARED_LIBS=OFF
//   cmake --build build --target de265
//   c++ -std=c++17 -I. -Ibuild dev-tools/thread-start-test.cc build/libde265/libde265.a -pthread -o build/thread-start-test
//   ./build/thread-start-test

#include "libde265/de265.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <pthread.h>

// Only the calling thread creates workers. Fail one creation without exhausting
// system resources or adding a test hook to the decoder.
static int attempts = 0;
static int fail_at = 0;

extern "C" int pthread_create(pthread_t* thread, const pthread_attr_t* attr,
                              void* (*entry)(void*), void* arg)
{
  static auto create = reinterpret_cast<decltype(&pthread_create)>(
      dlsym(RTLD_NEXT, "pthread_create"));
  if (!create) {
    std::abort();
  }
  if (++attempts == fail_at) {
    return EAGAIN;
  }
  return create(thread, attr, entry, arg);
}

static void check(bool ok, const char* operation)
{
  if (!ok) {
    std::fprintf(stderr, "%s failed (fail_at=%d, attempts=%d)\n", operation, fail_at, attempts);
    std::exit(1);
  }
}

int main()
{
  constexpr int workers = 4;
  for (int i = 1; i <= workers; ++i) {
    de265_decoder_context* ctx = de265_new_decoder();
    check(ctx != nullptr, "create decoder");

    attempts = 0;
    fail_at = i;
    check(de265_start_worker_threads(ctx, workers) == DE265_ERROR_CANNOT_START_THREADPOOL,
          "initial startup error");
    check(attempts == i, "stop at failed worker");

    // A failed startup must leave no joinable threads or active worker count.
    de265_reset(ctx);
    check(attempts == i, "reset after failed startup");
    check(de265_start_worker_threads(ctx, workers) == DE265_OK, "retry");
    check(attempts == i + workers, "retry worker count");

    attempts = 0;
    de265_reset(ctx);
    check(attempts == i, "restart during reset");
    check(de265_get_warning(ctx) == DE265_ERROR_CANNOT_START_THREADPOOL, "restart error");
    de265_reset(ctx);
    check(attempts == i, "single-threaded fallback");
    check(de265_free_decoder(ctx) == DE265_OK, "free decoder");
  }
  return 0;
}

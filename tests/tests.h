#ifndef RG_TESTS_H
#define RG_TESTS_H

/* Test cases are registered automatically. premake5.lua globs tests/test_*.c,
   reads every case each file defines (RG_TEST(name) or void test_name(void))
   and writes tests/generated/registry.c, which main.c walks. Adding a case file
   is the whole procedure -- there is no list to append a case to, here or in
   main.c, and adding one would be merged away.

   This header stays because test files include it by habit; it exists only to
   keep those includes valid. */

#include "harness.h"

#endif

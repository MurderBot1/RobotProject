#ifndef RG_TEST_HARNESS_H
#define RG_TEST_HARNESS_H

#include <stdio.h>
#include <string.h>

/* Dependency-free test harness: every check prints on failure, the run prints a
   machine-readable summary the CI job greps for, and main returns non-zero when
   anything failed. Console only — no test may open a window. */

typedef struct {
	int checks;
	int failures;
	const char *case_name;
	int case_failures;
} rg_test_state;

extern rg_test_state rg_tests;

#define RG_CHECK(condition)                                                                        \
	do {                                                                                       \
		rg_tests.checks++;                                                                 \
		if (!(condition)) {                                                                \
			rg_tests.failures++;                                                       \
			rg_tests.case_failures++;                                                  \
			printf("FAIL %s at %s:%d: %s\n", rg_tests.case_name, __FILE__, __LINE__,   \
			       #condition);                                                        \
		}                                                                                  \
	} while (0)

#define RG_CHECK_INT(actual, expected)                                                             \
	do {                                                                                       \
		long long actual_value = (long long)(actual);                                      \
		long long expected_value = (long long)(expected);                                  \
		rg_tests.checks++;                                                                 \
		if (actual_value != expected_value) {                                              \
			rg_tests.failures++;                                                       \
			rg_tests.case_failures++;                                                  \
			printf("FAIL %s at %s:%d: %s == %s: got %lld, want %lld\n",                \
			       rg_tests.case_name, __FILE__, __LINE__, #actual, #expected,         \
			       actual_value, expected_value);                                      \
		}                                                                                  \
	} while (0)

#define RG_CHECK_STR(actual, expected)                                                             \
	do {                                                                                       \
		const char *actual_value = (actual);                                               \
		const char *expected_value = (expected);                                           \
		rg_tests.checks++;                                                                 \
		if (!actual_value || strcmp(actual_value, expected_value) != 0) {                   \
			rg_tests.failures++;                                                       \
			rg_tests.case_failures++;                                                  \
			printf("FAIL %s at %s:%d: %s == \"%s\": got \"%s\"\n",                     \
			       rg_tests.case_name, __FILE__, __LINE__, #actual, expected_value,    \
			       actual_value ? actual_value : "(null)");                            \
		}                                                                                  \
	} while (0)

#define RG_TEST(name) void name(void)
#define RG_RUN(name)                                                                               \
	do {                                                                                       \
		rg_tests.case_name = #name;                                                        \
		rg_tests.case_failures = 0;                                                        \
		name();                                                                            \
		if (rg_tests.case_failures == 0) {                                                 \
			printf("ok   %s\n", #name);                                                \
		}                                                                                  \
	} while (0)

#endif

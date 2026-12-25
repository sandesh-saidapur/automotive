/* A tiny unit test harness (no dependencies): CHECK records failures, RUN runs a test. */
#ifndef MINITEST_H
#define MINITEST_H

#include <stdio.h>

static int mt_failures = 0;
static int mt_checks = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        mt_checks++;                                                             \
        if (!(cond)) {                                                           \
            mt_failures++;                                                       \
            (void)printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK((((a) - (b)) <= (tol)) && (((b) - (a)) <= (tol)))

#define RUN(test)                                                                \
    do {                                                                         \
        int before = mt_failures;                                                \
        test();                                                                  \
        (void)printf("%s %s\n", (mt_failures == before) ? "ok  " : "FAIL", #test); \
    } while (0)

#define REPORT()                                                                 \
    ((void)printf("%d checks, %d failures\n", mt_checks, mt_failures), (mt_failures == 0) ? 0 : 1)

#endif

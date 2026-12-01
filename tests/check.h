#ifndef CHECK_H
#define CHECK_H

#include <stdio.h>

/* Minimal host test harness (no external framework). Each test binary
 * includes this once, runs its checks and returns check_report(). */
static int check_count = 0;
static int check_failures = 0;

#define CHECK(cond) do { \
    check_count++; \
    if (!(cond)) { \
        check_failures++; \
        printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_NEAR(actual, expected, tol) do { \
    double check_a_ = (double)(actual); \
    double check_e_ = (double)(expected); \
    double check_d_ = check_a_ - check_e_; \
    check_count++; \
    if (check_d_ > (double)(tol) || check_d_ < -(double)(tol)) { \
        check_failures++; \
        printf("%s:%d: CHECK_NEAR failed: %s = %f, expected %f +/- %f\n", \
               __FILE__, __LINE__, #actual, check_a_, check_e_, (double)(tol)); \
    } \
} while (0)

static int check_report(const char *name) {
    printf("%s: %d checks, %d failed\n", name, check_count, check_failures);
    return (check_failures == 0) ? 0 : 1;
}

#endif // CHECK_H

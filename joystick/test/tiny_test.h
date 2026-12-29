/* minimal test harness: CHECK(expr), CHECK_NEAR(a, b, tol), RUN(test) */
#ifndef TINY_TEST_H
#define TINY_TEST_H
#include <math.h>
#include <stdio.h>
static int tt_fail, tt_checks;
#define CHECK(e) do { tt_checks++; if (!(e)) { tt_fail++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #e); } } while (0)
#define CHECK_NEAR(a, b, tol) do { tt_checks++; double _a = (a), _b = (b); \
    if (fabs(_a - _b) > (tol)) { tt_fail++; \
    printf("  FAIL %s:%d: %s = %g, want %g +- %g\n", __FILE__, __LINE__, #a, _a, _b, (double)(tol)); } } while (0)
#define RUN(t) do { int _f = tt_fail; t(); printf("%-44s %s\n", #t, tt_fail == _f ? "ok" : "FAILED"); } while (0)
#define TT_DONE() (printf("%d checks, %d failed\n", tt_checks, tt_fail), tt_fail ? 1 : 0)
#endif

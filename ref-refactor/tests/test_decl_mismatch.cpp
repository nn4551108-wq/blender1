#include "test_decl_mismatch.h"
void target(int *p) {
    *p = 1;
}
void caller(short *s) {
    target((int *)s);
}

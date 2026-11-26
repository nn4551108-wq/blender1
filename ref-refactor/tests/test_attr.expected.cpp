#include "test_attr.h"
static inline void target(int &p) {
    p = 1;
}
void caller(short *s) {
    target(*(int *)s);
}

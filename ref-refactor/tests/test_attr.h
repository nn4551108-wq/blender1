#define ATTR_NONNULL(x) __attribute__((nonnull(x)))
static inline void target(int *p) ATTR_NONNULL(1);

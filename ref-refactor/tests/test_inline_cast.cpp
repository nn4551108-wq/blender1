static inline void target(unsigned short *val) {
    *val = (*val >> 8) | (*val << 8);
}

void caller(short *val) {
    target((unsigned short *)val);
}

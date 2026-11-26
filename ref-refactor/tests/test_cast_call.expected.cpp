void target(int &val) {
    val = 1;
}

void caller(short *p) {
    target(*(int *)p);
}

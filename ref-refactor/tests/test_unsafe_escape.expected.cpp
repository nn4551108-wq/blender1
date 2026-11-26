int* get_ptr(int* p) { return p; }

void test_escape_check_call(int *p) {
    int *local = get_ptr(p);
    const int *other = local;
    if (other != nullptr) {
        *local = 1; 
    }
}

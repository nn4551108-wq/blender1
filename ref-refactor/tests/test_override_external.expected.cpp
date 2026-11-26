#include "test_override_external.h"

// Override of external base - should NOT add const (would break override)
struct MyDerived : ExternalBase {
    void process(int *data, int count) override {
        int x = data[0];
    }
    bool get_info(void *val) override {
        return true;
    }
};

// Non-virtual that only reads - SHOULD add const
void standalone_read(const int *data, int count) {
    int x = data[0];
}

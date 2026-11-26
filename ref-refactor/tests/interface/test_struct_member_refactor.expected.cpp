struct bContext {};
struct Handler {
    void (*func)(bContext &C);
};

void my_handler(const bContext &C) {}

void process(Handler h, bContext *C) {
    h.func(*C);
}

void setup() {
    Handler h;
    h.func = my_handler;
    bContext *C = nullptr;
    process(h, C);
}

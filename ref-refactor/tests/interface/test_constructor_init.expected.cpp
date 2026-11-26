struct bContext {};
void func(const bContext &C);
const bContext* func_ptr(const bContext *C);

struct Viewer {
  Viewer(const bContext &C) : context_ptr(func_ptr(&C)) {
    func(C);
  }
  const bContext *context_ptr;
};

struct bContext {};
void WM_event_add_notifier(bContext &C, int, void*);

struct Base {
  virtual void on_drop(bContext &C) const = 0;
};

struct Derived : public Base {
  void on_drop(bContext &C) const override {
    (void)C;
    WM_event_add_notifier(C, 0, nullptr);
  }
};
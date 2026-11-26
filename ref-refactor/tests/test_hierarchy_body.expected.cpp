struct Base {
  virtual void on_drop(const Base &C) const = 0;
};

struct Derived : public Base {
  void on_drop(const Base &C) const override {
    (void)C;
    const Base *other = &C;
    on_drop(C);
    C.on_drop(C);
  }
};

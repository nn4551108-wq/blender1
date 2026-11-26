struct Base {
  virtual void on_drop(Base &C) = 0;
};

struct Derived : public Base {
  void on_drop(Base &C) override {
    (void)C;
    const Base *other = &C;
    on_drop(C);
    C.on_drop(C);
  }
};

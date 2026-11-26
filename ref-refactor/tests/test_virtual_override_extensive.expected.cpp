struct bContext {};

void helper_func(const bContext &C);
#define CTX_macro(C) helper_func(C)

// Case 1: Deep Hierarchy
struct BaseDeep {
  virtual void deep_func(const bContext &C) const = 0;
};

struct ChildDeep : public BaseDeep {
  void deep_func(const bContext &C) const override {
    (void)C; // Dereference check
    helper_func(C);
  }
};

struct GrandChildDeep : public ChildDeep {
  void deep_func(const bContext &C) const override {
    (void)C;
    CTX_macro(C);
  }
};

// Case 2: Multiple Inheritance
struct Interface {
  virtual void interface_func(const bContext &C) const = 0;
};

struct Other {};

struct MultiImpl : public Other, public Interface {
  void interface_func(const bContext &C) const override {
    helper_func(C);
  }
};

// Case 3: Template Base
template <typename T>
struct TemplateBase {
  virtual void tbase_func(const bContext &C) const = 0;
};

struct TemplateImpl : public TemplateBase<int> {
  void tbase_func(const bContext &C) const override {
    helper_func(C);
  }
};

// Case 4: Template Derived
struct NonTemplateBase {
  virtual void tderived_func(const bContext &C) const = 0;
};

template <typename T>
struct TemplateDerived : public NonTemplateBase {
  void tderived_func(const bContext &C) const override {
    helper_func(C);
  }
};

void instantiate_template_derived() {
  TemplateDerived<int> t;
  bContext C;
  t.tderived_func(C);
}

// Case 5: Abstract middle class
struct AbstractBase {
  virtual void abstract_func(const bContext &C) const = 0;
};

struct AbstractMiddle : public AbstractBase {
  // Doesn't override abstract_func, stays abstract
  virtual void other_func() const {}
};

struct ConcreteImpl : public AbstractMiddle {
  void abstract_func(const bContext &C) const override {
    helper_func(C);
  }
};

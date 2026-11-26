struct Base {
  virtual void on_drop(int *p) = 0;
};

struct Derived : public Base {
  void on_drop(int *p) override
  {
    int val = *p;
    *p = 10;
  }
};

void call_site(Base *b, int *p)
{
  b->on_drop(p);
}

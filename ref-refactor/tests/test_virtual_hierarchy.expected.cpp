struct Base {
  virtual void on_drop(int &p) const = 0;
};

struct Derived : public Base {
  void on_drop(int &p) const override
  {
    int val = p;
    p = 10;
  }
};

void call_site(const Base &b, int &p)
{
  b.on_drop(p);
}

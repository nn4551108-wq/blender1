struct Base {
  int x;
};

struct Derived : Base {
  int y;
};

/* Casting to a non-const reference and writing through it. */
void write(Base &base)
{
  static_cast<Derived &>(base).y = 1;
}

/* Casting to a const reference only reads. */
int read(const Base &base)
{
  return static_cast<const Derived &>(base).y;
}

void caller()
{
  Derived d;
  write(d);
  read(d);
}

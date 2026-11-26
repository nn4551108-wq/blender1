struct Info {
  int value;
  int get() const
  {
    return value;
  }
};

/* operator-> must return a pointer. */
struct Iterator {
  Info info;
  Info *operator->()
  {
    return &info;
  }
};

int read(Iterator &it)
{
  return it->get();
}

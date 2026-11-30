/* Parentheses around expressions converted with a conversion operator. */
struct Buf {
  int slot;
};

struct BufWrapper {
  Buf buf;
  operator Buf *()
  {
    return &buf;
  }
};

static void bind(Buf &buf, int slot)
{
  buf.slot = slot;
}

struct View {
  BufWrapper data_;
  BufWrapper frozen_data_;
  bool frozen_ = false;

  void compute()
  {
    bind(*(frozen_ ? frozen_data_ : data_), 1);
    bind(*data_, 2);
  }
};

void test(View &view)
{
  view.compute();
}

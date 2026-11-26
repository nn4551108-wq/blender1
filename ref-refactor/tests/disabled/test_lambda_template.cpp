struct bContext {};

inline void func(bContext &C)
{
  (void)C;
}

template<typename T>
void template_func(bContext *C)
{
  (void)*C;
  auto l = [](bContext *C) {
    func(*C);
  };
  l(C);
}

void instantiator()
{
  bContext C;
  template_func<int>(&C);
}

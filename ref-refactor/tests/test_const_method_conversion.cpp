/* Methods returning mutable access to the object can't become const. */
template<typename T> struct MutableSpan {
  T *data;
  int size;
};

template<typename T> struct Span {
  const T *data;
  int size;
};

template<typename T> struct Array {
  T *data_ = nullptr;
  int size_ = 0;

  operator Span<T>() const
  {
    return {data_, size_};
  }
  operator MutableSpan<T>()
  {
    return {data_, size_};
  }

  Span<T> as_span() const
  {
    return *this;
  }
  /* Uses the non-const conversion operator. */
  MutableSpan<T> as_mutable_span()
  {
    return *this;
  }
};

struct GArray {
  void *data_ = nullptr;
  operator MutableSpan<char>()
  {
    return {static_cast<char *>(data_), 0};
  }
  MutableSpan<char> as_mutable_span()
  {
    return *this;
  }
};

int test(Array<int> &a, GArray &g)
{
  return a.as_mutable_span().size + g.as_mutable_span().size;
}
